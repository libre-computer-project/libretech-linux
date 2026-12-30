// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek CONSYS Bluetooth over the STP BT task -- MT6771 (and the MT8183
 * family) with the in-kernel connectivity subsystem driver.
 *
 * The Wi-Fi and Bluetooth functions of these chips are brought up by one WMT
 * channel on a polled UART-like window (BTIF), and HCI rides the connectivity
 * MCU's STP multiplexer as task 0 (BT_TASK_INDX, include/stp_exp.h:44) rather
 * than a serial port. mtk-consys owns that window, its power and the WMT side;
 * this driver is the Bluetooth consumer of it, added as an auxiliary device of
 * the consys device the way the Wi-Fi driver is (mtk_consys.wifi.0 binds to
 * drivers/net/wireless/mediatek/mt6771-wifi). So there is no tty here, no
 * serdev, and no firmware download in the Bluetooth path: the ROM patches went
 * over the same pipe during the consys driver's WMT run.
 *
 * The frame on the wire is the H4 frame -- the one-byte packet type in front of
 * the packet -- because STP routes on its header's task nibble and carries no
 * packet type of its own. That is what the F3 says on the wire: the answer to
 * the {01 03 0c 00} HCI_Reset put on task 0 was 04 0e 04 01 03 0c 00, an
 * HCI_Command_Complete with the type byte 0x04 in front.
 *
 * The byte is therefore payload to STP and the
 * framing byte to HCI, exactly as it is for the UART transport: btmtkuart.c
 * prepends it on TX (:751) and the h4 layer strips it on RX (:249-253).
 *
 * What does not carry over from btmtkuart is h4_recv_buf(): its state machine
 * reassembles packets that dribble in byte by byte over a serdev, and hands them
 * to the core through a struct hci_uart (drivers/bluetooth/hci_h4.c:156,
 * h4_recv_buf()'s first argument). Our pipe delivers whole STP frames, so the
 * framing here is one type byte and one hci_recv_frame(), and the receive
 * buffer is the STP frame the poller already read.
 *
 * Receive is a poll, not an interrupt: this DT gives btif@1100c000 to the
 * consys node as a register window and names no interrupt for it, and the
 * consys driver requests only the Wi-Fi HIF interrupt. The poll lives in
 * mtk-consys-wmt.c (stp_bt_work) and calls back into btmtkconsys_rx() with one
 * frame.
 */

#include <linux/auxiliary_bus.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/soc/mediatek/mtk-consys.h>
#include <linux/types.h>
#include <linux/usb.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>	/* __hci_cmd_sync_status(), via its own hci_sync.h */

/* btmtk.h is here for one prototype, btmtk_set_bdaddr(), and it names USB in
 * struct btmtk_hci -- struct usb_device *, struct usb_interface *,
 * struct usb_anchor members -- and in its own declarations, which take a
 * usb_complete_t. So <linux/usb.h> has to be included first: the two consumers
 * ahead of us do exactly that (drivers/bluetooth/btmtkuart.c includes it at
 * :25, and drivers/bluetooth/btmtksdio.c -- an SDIO driver that uses no USB
 * either -- at :23). Nothing here touches that USB surface.
 */
#include "btmtk.h"

/* What one run of the pipe is allowed to say about itself. The counters say how
 * many frames crossed; these lines say which ones, which is the difference
 * between "the scan produced no reports" and a name for the reason (run29).
 */
#define TRACE_MAX		40

struct btmtkconsys {
	struct mtk_consys *cs;
	struct hci_dev *hdev;
	unsigned int rx_drops;	/* frames dropped here, on top of the pipe's own counters */
	unsigned int trace;	/* frames still allowed to print, both directions */
};

/*
 * One STP task-0 frame. @pkt[0] is the H4 packet type; the core wants it in the
 * skb's control block and the packet without it, which is what h4_recv_buf()'s
 * per-packet receivers do for the UART transport (btmtkuart.c's h4_recv_pkt
 * table, :227-:253).
 */
static void btmtkconsys_rx(void *ctx, const u8 *pkt, size_t len)
{
	struct btmtkconsys *bdev = ctx;
	struct hci_dev *hdev = bdev->hdev;
	struct sk_buff *skb;
	u8 type;

	if (len < 3) {
		/* an HCI event is type, event code, plen: nothing shorter can be an H4 packet */
		if (bdev->rx_drops++ < 3)
			bt_dev_err(hdev, "short frame (%zu): %*ph", len, (int)len, pkt);
		return;
	}
	type = pkt[0];
	if (type != HCI_EVENT_PKT && type != HCI_ACLDATA_PKT && type != HCI_SCODATA_PKT) {
		if (bdev->rx_drops++ < 3)
			bt_dev_err(hdev, "bad packet type 0x%02x (%zu): %*ph", type, len,
				   min_t(int, len, 16), pkt);
		return;
	}
	if (type == HCI_EVENT_PKT && bdev->trace-- < TRACE_MAX)
		bt_dev_info(hdev, "rx evt 0x%02x plen %u in a frame of %zu%s",
			    len > 1 ? pkt[1] : 0, len > 2 ? pkt[2] : 0, len,
			    len > 3 ? "" : " (truncated)");
	skb = bt_skb_alloc(len - 1, GFP_KERNEL);
	if (!skb) {
		bdev->rx_drops++;
		return;
	}
	memcpy(skb_put(skb, len - 1), pkt + 1, len - 1);
	hci_skb_pkt_type(skb) = type;
	hci_recv_frame(hdev, skb);
}

static int btmtkconsys_open(struct hci_dev *hdev)
{
	struct btmtkconsys *bdev = hci_get_drvdata(hdev);

	/* Brings the BT function up (WMT FUNC_ON(BT), which the chip requires before
	 * it will enqueue a frame for a task at all) and starts the BTIF poll. The
	 * core sends HCI Reset itself from hci_dev_init_sync() right after this
	 * returns (net/bluetooth/hci_sync.c:4029, :3999), so nothing is sent here.
	 */
	return mtk_consys_bt_open(bdev->cs, btmtkconsys_rx, bdev);
}

static int btmtkconsys_close(struct hci_dev *hdev)
{
	struct btmtkconsys *bdev = hci_get_drvdata(hdev);

	mtk_consys_bt_close(bdev->cs);
	return 0;
}

/*
 * One HCI frame onto the BT task. The skb is consumed here on success; on the
 * error return the core frees it (hci_send_frame()).
 */
static int btmtkconsys_send_frame(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmtkconsys *bdev = hci_get_drvdata(hdev);
	u8 type = hci_skb_pkt_type(skb);
	int ret;

	switch (type) {
	case HCI_COMMAND_PKT:
		hdev->stat.cmd_tx++;
		break;
	case HCI_ACLDATA_PKT:
		hdev->stat.acl_tx++;
		break;
	case HCI_SCODATA_PKT:
		hdev->stat.sco_tx++;
		break;
	default:
		/* no ISO path: the STP task the vendor's BT core uses carries
		 * commands, events and ACL, and nothing here has been seen on it
		 */
		return -EOPNOTSUPP;
	}

	/* Prepend the H4 type byte, the way btmtkuart_send_frame() does (:751) */
	memcpy(skb_push(skb, 1), &type, 1);

	ret = mtk_consys_bt_tx(bdev->cs, skb->data, skb->len);
	if (!ret && type == HCI_COMMAND_PKT && bdev->trace-- < TRACE_MAX) {
		/* The two event-mask commands decide what the chip may send unsolicited
		 * (see btmtkconsys_post_init()), so their parameters are printed and not
		 * just the opcode: the legacy mask's byte 7 bit 0x20 is the LE Meta bit
		 * (net/bluetooth/hci_sync.c:4528-4529) and the LE mask's byte 0 bit 0x02
		 * is the LE Advertising Report bit (:4750-4753).
		 */
		u16 opcode = skb->len >= 3 ? get_unaligned_le16(skb->data + 1) : 0;
		size_t bytes = skb->len > 4 ? skb->len - 4 : 0;

		/* skb->data is the wire frame here: the H4 type byte was just prepended,
		 * so the command header is at +1 and its parameters at +4.
		 */
		if (opcode == HCI_OP_SET_EVENT_MASK || opcode == HCI_OP_LE_SET_EVENT_MASK)
			bt_dev_info(hdev, "tx cmd 0x%04x params %*phN", opcode,
				    min_t(int, bytes, 8), skb->data + 4);
		else
			bt_dev_info(hdev, "tx cmd 0x%04x plen %u (%u on the pipe)", opcode,
				    skb->len >= 4 ? skb->data[3] : 0, skb->len);
	}
	if (ret) {
		skb_pull(skb, 1);
		/* the counters above describe what the transport took */
		switch (type) {
		case HCI_COMMAND_PKT:
			hdev->stat.cmd_tx--;
			break;
		case HCI_ACLDATA_PKT:
			hdev->stat.acl_tx--;
			break;
		default:
			hdev->stat.sco_tx--;
			break;
		}
		return ret;
	}
	consume_skb(skb);
	return 0;
}

/*
 * Whether to read the chip's BT RAM-code image at open and print what its header
 * says. Off by default, so the run29 behaviour is what loads by default. Writable
 * so it can be turned on without a reload: on integ29 the run's second `modprobe
 * mtk-consys ... bt_fw_probe=1` was a no-op on the already-loaded module, nothing
 * printed, and the silence could not be told from a failed request.
 */
static bool bt_fw_probe;
module_param(bt_fw_probe, bool, 0644);
MODULE_PARM_DESC(bt_fw_probe,
		 "read the BT RAM-code image from the firmware loader and print its header, without downloading it");

/*
 * The two BT RAM-code images the F3's own stock vendor partition carries, in the
 * order the vendor's own header fields put the newer one first: 671 312 B each,
 * sha256 45da89aa... and 74ffd682...
 * Nothing on
 * this kernel ever asks for either: the WMT run loads WIFI_RAM_CODE_6759
 * (drivers/soc/mediatek/mtk-consys-main.c:258) and the MCU's ROM patches
 * (mtk-consys-wmt.c:84-88), and no module in the stock extract names the file --
 * not wmt_drv.ko, whose only patch download is the MCU's, and not bt_drv.ko,
 * which is the STP BT character device and holds no 'patch' string at all. The
 * first unknown is therefore whether the image is reachable by this kernel at
 * all, which is what this prints before any download is attempted.
 *
 * The header layout is read off the images themselves. The EMI-copy path described
 * in the audit belongs to the MCU, not to these: mtk_wcn_soc_rom_patch_dwn() in
 * wmt_drv.ko prints "[Rom Patch]Name=%s,EmiOffset=0x%x,Size=0x%x" and moves the
 * image with __ioremap()/osal_memcpy_toio() at the EMI address from
 * mtk_wcn_consys_soc_get_emi_phy_add(), under wmt_lib_mpu_lock_aquire() -- but that
 * is the MCU's own patch download, the two frames our WMT run already has acked
 * ("patch 1: 315 fragments", "patch 2: 230 fragments"). Measured on the F3's own
 * stock material, nothing names these two images at all: 0 hits for soc3_0 in the
 * stock kernel Image (boot_a, 30 MiB, 232 btif_ strings in it), 0 in each of the
 * nine vendor modules, and exactly 2 in the whole vendor_a ext4 -- both of them
 * directory entries of /firmware (block 32819, inode 891, ncheck). So there is no
 * stock download command to copy, and this probe stays a probe: it prints the
 * 16-byte build stamp, the ALPS magic at 0x10 and the four bytes at 0x18, which is
 * the field our own patch path puts on the wire (mtk-consys-wmt.c:513).
 */
static const char *const BT_FW_NAMES[] = {
	"soc3_0_ram_bt_1a_1_hdr.bin",
	"soc3_0_ram_bt_1_1_hdr.bin",
};

#define BT_FW_STAMP_LEN		16
#define BT_FW_MAGIC_OFF		0x10
#define BT_FW_ADDR_OFF		0x18
#define BT_FW_HDR_MIN		0x20

static void btmtkconsys_fw_probe(struct hci_dev *hdev)
{
	const struct firmware *fw;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(BT_FW_NAMES); i++) {
		ret = request_firmware_direct(&fw, BT_FW_NAMES[i], &hdev->dev);
		if (ret) {
			bt_dev_info(hdev, "BT RAM code %s: not loadable (%d)",
				    BT_FW_NAMES[i], ret);
			continue;
		}

		if (fw->size < BT_FW_HDR_MIN) {
			bt_dev_err(hdev, "BT RAM code %s: %zu B, expected at least %u for a header",
				   BT_FW_NAMES[i], fw->size, BT_FW_HDR_MIN);
			release_firmware(fw);
			return;
		}

		bt_dev_info(hdev, "BT RAM code %s: %zu B, stamp %.*s, magic %.*s at 0x%x, addr bytes 0x%x: %*phN",
			    BT_FW_NAMES[i], fw->size,
			    BT_FW_STAMP_LEN, fw->data,
			    4, fw->data + BT_FW_MAGIC_OFF, BT_FW_MAGIC_OFF,
			    BT_FW_ADDR_OFF, 4, fw->data + BT_FW_ADDR_OFF);
		release_firmware(fw);
		return;
	}
}

/*
 * Ask for the LE Advertising Report event even though the chip did not advertise the
 * command the core hangs that bit on. This is a device quirk, not an experiment: the
 * chip's Read Local Supported Commands reply has commands[26] = 0x00, and the core sets
 * the LE Advertising Report bit of the LE event mask only if commands[26] & 0x08 -- LE
 * Set Scan Enable -- is there (net/bluetooth/hci_sync.c:4706-4707), and LE Connection
 * Complete only on commands[26] & 0x10 (:4712-4713). On this chip, therefore, no report
 * was ever asked for, whatever the chip can do.
 *
 * integ31 measured both sides of it. Left alone, `hcitool lescan` printed nothing (run30
 * on integ26, run32 step 1 on integ31). Asked for directly, the chip accepted the command
 * -- status 0 -- and the scan printed 220 lines of real advertisers with tx 83 rx 302 on
 * the pipe (log f3-integ31-checks.txt, `=== bt run32 step 2`), and le_states
 * ffffffffff030000 says the same from the link layer: 0xff at [4] includes Central, the
 * scanner role (include/net/bluetooth/hci_core.h:914-916). So the commands reply
 * under-reports and the device does LE scanning; the quirk is the default.
 *
 * It is applied only when the reply is actually short of the bits, so a controller that
 * answers honestly keeps the core's own masks, and the core is only told the bits are on
 * once the chip has agreed (below) -- a core that believes reports are enabled on a chip
 * that refused is worse than one that never asked.
 */
/* events[0]: LE Connection Complete (0x01) + LE Advertising Report (0x02) */
static const u8 BT_LE_EVENTS_WANTED[8] = { 0x03 };
/* commands[26]: LE Set Scan Enable (0x08) + LE Create Connection (0x10) */
#define BT_LE_COMMANDS_WANTED	0x18

/*
 * What the core asked the chip to report, printed once per open.
 *
 * Both masks that govern LE Advertising Reports are built from the controller's
 * own answers. The LE Meta bit of the legacy event mask goes in only if
 * lmp_le_capable() (net/bluetooth/hci_sync.c:4528-4529), which is
 * features[0][4] & LMP_LE (include/net/bluetooth/hci_core.h:2009, hci.h:599);
 * the LE Advertising Report bit of the LE event mask only if the supported
 * commands say the chip has LE Set Scan Enable, commands[26] & 0x08
 * (hci_sync.c:4706-4707). A scan whose commands were answered and whose reports
 * never arrive is a different failure depending on which of these is zero, so
 * the inputs are printed rather than reasoned about afterwards. le_states is
 * printed beside them because it is the chip's own second word on the same
 * question: the link layer says which roles it can be in, and 0x08 of [4] is
 * Central, the scanner (include/net/bluetooth/hci_core.h:914-916).
 */
static int btmtkconsys_post_init(struct hci_dev *hdev)
{
	int status;

	bt_dev_info(hdev, "scan mask inputs: commands[26] 0x%02x (LE Set Scan Enable is bit 0x08), features[0][4] 0x%02x (LMP_LE is 0x40)",
		    hdev->commands[26], hdev->features[0][4]);
	if (bt_fw_probe)
		btmtkconsys_fw_probe(hdev);
	else
		bt_dev_info(hdev, "BT RAM code probe off (echo 1 > /sys/module/btmtkconsys/parameters/bt_fw_probe, then hciconfig hci0 up)\n");
	bt_dev_info(hdev, "commands %*phN", (int)sizeof(hdev->commands), hdev->commands);
	bt_dev_info(hdev, "features %*phN le_features[0..7] %*phN",
		    (int)sizeof(hdev->features[0]), hdev->features[0], 8, hdev->le_features);
	bt_dev_info(hdev, "le_states %*phN (0x08 of [4] is Central, the scanner role; 0x10 of [3] is simultaneous)",
		    (int)sizeof(hdev->le_states), hdev->le_states);

	if ((hdev->commands[26] & BT_LE_COMMANDS_WANTED) == BT_LE_COMMANDS_WANTED)
		return 0;

	/* The two bits the core would have set had the reply carried the commands
	 * they hang on, in the octet the command's own parameter starts at
	 * (hci_sync.c:4706-4713).
	 */
	status = __hci_cmd_sync_status(hdev, HCI_OP_LE_SET_EVENT_MASK,
				       sizeof(BT_LE_EVENTS_WANTED),
				       BT_LE_EVENTS_WANTED, HCI_CMD_TIMEOUT);
	bt_dev_info(hdev, "LE event mask forced to %*phN (events[0] 0x03 = Connection Complete + Advertising Report): status %d\n",
		    (int)sizeof(BT_LE_EVENTS_WANTED), BT_LE_EVENTS_WANTED, status);
	if (status)
		return 0;
	/* Let the core believe what the chip just agreed to, so its own next open
	 * sets the same bits and hci_le_set_event_mask_sync() agrees with the chip.
	 */
	hdev->commands[26] |= BT_LE_COMMANDS_WANTED;
	return 0;
}

/*
 * Program the address the board carries, on every open.
 *
 * The F3's BT core answered Read BD Address with its chip default (run29): the
 * core has a default and no address of its own. The Bluetooth core has a path for
 * exactly this -- it reads 'local-bd-address' and programs it with the driver's
 * set_bdaddr() (net/bluetooth/hci_sync.c:5513-5521, the read itself at
 * :3940-3955) -- but that path hangs off dev_fwnode(hdev->dev.parent), and our
 * parent is an auxiliary device (SET_HCIDEV_DEV below), which carries no fwnode:
 * the node is the consys device's, one level up. So the property is read here, off
 * the node the Wi-Fi side already reads its MAC from
 * (drivers/net/wireless/mediatek/mt6771-wifi/main.c:3581), and the write is the
 * vendor's own command, btmtk_set_bdaddr() (drivers/bluetooth/btmtk.c:451-467).
 * The bytes go in as they are written in the DT, which is what the core's version
 * does unless HCI_QUIRK_BDADDR_PROPERTY_BROKEN (hci_sync.c:3951-3955), and an
 * all-zero property is refused for the core's reason: a table entry the firmware
 * never filled in (hci_sync.c:3936-3938).
 *
 * Nothing is invented. With no property the chip keeps its default and no command
 * is sent, because a made-up public address is a worse device than an unprogrammed
 * one: where the address comes from on this phone is run30's question, and until
 * it is answered the board cannot be asked for one.
 */
static int btmtkconsys_setup(struct hci_dev *hdev)
{
	struct btmtkconsys *bdev = hci_get_drvdata(hdev);
	struct device_node *np = mtk_consys_of_node(bdev->cs);
	bdaddr_t ba;
	int ret;

	if (!np)
		return 0;
	if (of_property_read_u8_array(np, "local-bd-address", (u8 *)&ba, sizeof(ba)))
		return 0;
	if (!bacmp(&ba, BDADDR_ANY)) {
		bt_dev_warn(hdev, "local-bd-address on %pOF is all zero; leaving the chip's own address",
			    np);
		return 0;
	}

	/* The address is the unit's own, so the log names where it came from and
	 * not what it is: a dmesg is pasted into bug reports and audits, and
	 * whoever needs the value reads it from the controller (Read BD Address).
	 */
	ret = btmtk_set_bdaddr(hdev, &ba);
	if (ret)
		bt_dev_err(hdev, "local-bd-address from %pOF not accepted (%d)", np, ret);
	else
		bt_dev_info(hdev, "public address programmed from %pOF", np);

	return 0;
}

static int btmtkconsys_probe(struct auxiliary_device *adev,
			     const struct auxiliary_device_id *id)
{
	struct btmtkconsys *bdev;
	struct hci_dev *hdev;
	int ret;

	bdev = devm_kzalloc_obj(&adev->dev, *bdev);
	if (!bdev)
		return -ENOMEM;

	bdev->cs = mtk_consys_from_bt(adev);
	if (!bdev->cs)
		return -ENODEV;

	hdev = hci_alloc_dev();
	if (!hdev)
		return -ENOMEM;

	bdev->hdev = hdev;
	/* not a UART: an STP byte pipe into the connectivity MCU, polled on a work
	 * queue. HCI_IPC is the bus that means "to a processor on this SoC";
	 * HCI_UART would claim a tty that this DT does not describe.
	 */
	hdev->bus = HCI_IPC;
	hci_set_drvdata(hdev, bdev);

	hdev->open = btmtkconsys_open;
	hdev->close = btmtkconsys_close;
	hdev->send = btmtkconsys_send_frame;
	/* called by hci_dev_open_sync() once the init ladder has run
	 * (net/bluetooth/hci_sync.c:5588-5589), which is the first point at which
	 * the answers the masks were built from are in the struct
	 */
	hdev->post_init = btmtkconsys_post_init;
	/* The chip-side configuration of an open goes here, not in hdev->open:
	 * hci_dev_open_sync() calls hdev->open first (net/bluetooth/hci_sync.c:5677)
	 * and hci_dev_init_sync() after (:5687), which is where hdev->setup runs with
	 * the command credit held (:5565, :5500). NON_PERSISTENT_SETUP makes it run on
	 * every open and not only the first, which is what the vendor's own UART
	 * driver does for this chip family (drivers/bluetooth/btmtkuart.c:888, :895).
	 */
	hdev->setup = btmtkconsys_setup;
	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);
	/*
	 * mtk-consys removes this device in its PM_SUSPEND_PREPARE notifier and adds
	 * a new one after the resume, so the core's own suspend notifier has nothing
	 * to do here. It must not exist either: hci_unregister_dev() would unregister
	 * it from inside the PM notifier chain that is calling us, and wait for ever
	 * on the chain's own lock.
	 */
	hci_set_quirk(hdev, HCI_QUIRK_NO_SUSPEND_NOTIFIER);
	/* the same vendor command as the UART and SDIO drivers use, for a controller
	 * with no public address of its own (drivers/bluetooth/btmtk.c,
	 * btmtk_set_bdaddr())
	 */
	hdev->set_bdaddr = btmtk_set_bdaddr;
	SET_HCIDEV_DEV(hdev, &adev->dev);
	/* 70 is MediaTek's entry in the Bluetooth SIG's manufacturer list, as
	 * btmtkuart sets it (:897)
	 */
	hdev->manufacturer = 70;

	ret = hci_register_dev(hdev);
	if (ret < 0) {
		hci_free_dev(hdev);
		return dev_err_probe(&adev->dev, ret, "hci_register_dev\n");
	}
	auxiliary_set_drvdata(adev, bdev);

	dev_info(&adev->dev, "HCI on STP task 0; hciconfig hci0 up sends the first command\n");
	return 0;
}

static void btmtkconsys_remove(struct auxiliary_device *adev)
{
	struct btmtkconsys *bdev = auxiliary_get_drvdata(adev);

	/* unregister first: it closes the device, which stops the poll that calls
	 * btmtkconsys_rx() with this hdev
	 */
	hci_unregister_dev(bdev->hdev);
	hci_free_dev(bdev->hdev);
}

static const struct auxiliary_device_id btmtkconsys_ids[] = {
	{ .name = "mtk_consys.bt" },
	{}
};
MODULE_DEVICE_TABLE(auxiliary, btmtkconsys_ids);

static struct auxiliary_driver btmtkconsys_driver = {
	.probe = btmtkconsys_probe,
	.remove = btmtkconsys_remove,
	.id_table = btmtkconsys_ids,
};
module_auxiliary_driver(btmtkconsys_driver);

MODULE_AUTHOR("Gaema");
MODULE_DESCRIPTION("MediaTek CONSYS Bluetooth HCI over the STP BT task");
MODULE_LICENSE("GPL");
