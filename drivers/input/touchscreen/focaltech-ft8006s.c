// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT8006S SPI touchscreen.
 *
 * Firmware load is the stock 0x86/0x32 path: enter the boot ROM with 0x55,
 * check boot id 0x86 0x32, write the image from byte 0 in 0x7FF0-byte
 * 0xAD/0xAE packets, check a reflected CRC-16 (poly 0x8408, init 0, over
 * big-endian 16-bit words) through 0xCC/0xCE/0xCD, then start with 0x08.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#define FT8006S_FW_NAME		"focaltech/ft8006s.bin"
#define FT8006S_PACKET		0x7ff0
#define FT8006S_ECC_CHUNK	0x20000
#define FT8006S_FW_MIN		0x120
#define FT8006S_FRAME_MAX	(FT8006S_PACKET + 7)
#define FT8006S_REPORT_LEN	90
#define FT8006S_MAX_POINTS	10
#define FT8006S_BOOT_TRIES	30
#define FT8006S_LOAD_TRIES	3
#define FT8006S_BUS_TRIES	3
#define FT8006S_ECC_POLLS	100

struct ft8006s {
	struct spi_device		*spi;
	struct input_dev		*input;
	struct regulator		*vcc;
	struct gpio_desc		*reset;
	struct touchscreen_properties	prop;
	struct mutex			lock;
	u8				*tx;
	u8				*rx;
	u16				down;
	bool				irq_ready;
	struct delayed_work		resume_work;
	unsigned int			resume_tries;

	/* the panel-follower path: a "panel" link in the device tree */
	bool				follower_mode;
	struct drm_panel_follower	follower;
	struct work_struct		load_work;
	bool				irq_on;		/* follower mode: the IRQ is enabled */
	unsigned int			bootid_lines;	/* "boot id" lines printed so far */
};

/*
 * The FT8006S is the touch half of a TDDI panel: it loses its firmware whenever
 * the display half is powered off, and it answers in its boot ROM only once the
 * panel driver has powered the display half back up.
 *
 * With a "panel" link in its device tree node the driver follows that panel
 * (drm_panel_add_follower()): the firmware is loaded from a work item each time
 * the panel has been prepared, and the IRQ is quiet from just before the panel
 * is unprepared. System sleep then needs nothing of its own, because the panel
 * is unprepared and prepared around it.
 *
 * Without the link (an older tree) the old path stays: load at probe, and after
 * a resume retry from a work item every FT8006S_RESUME_DELAY_MS, up to
 * FT8006S_RESUME_TRIES times, until the panel is up.
 */
#define FT8006S_RESUME_DELAY_MS		100
#define FT8006S_RESUME_TRIES		20

/*
 * One "boot id" line per failed firmware load (its FT8006S_LOAD_TRIES x
 * FT8006S_BOOT_TRIES resets), and at most this many over the device's life,
 * then one line that says the rest are not printed.
 */
#define FT8006S_BOOTID_LINES		8

static void ft8006s_resume_work(struct work_struct *work);
static void ft8006s_cancel_resume(void *data);

static void ft8006s_reg_off(void *data)
{
	regulator_disable(data);
}

static void ft8006s_delay_12ms(void)
{
	int i;

	for (i = 0; i < 12; i++)
		udelay(1000);
}

static int ft8006s_spi_once(struct ft8006s *ts, unsigned int len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = len,
	};
	struct spi_message msg;

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	return spi_sync(ts->spi, &msg);
}

/* Address plus payload. A zero length sends the 4-byte header only. */
static int ft8006s_write(struct ft8006s *ts, u8 addr, const u8 *data, u16 len)
{
	unsigned int flen;
	int try;

	if (len > FT8006S_PACKET)
		return -EINVAL;

	ts->tx[0] = addr;
	if (!len) {
		ts->tx[1] = 0;
		ts->tx[2] = 0;
		ts->tx[3] = 0;
		flen = 4;
	} else {
		ts->tx[1] = 0x00;
		ts->tx[2] = len >> 8;
		ts->tx[3] = len & 0xff;
		ts->tx[4] = 0;
		ts->tx[5] = 0;
		ts->tx[6] = 0;
		memcpy(ts->tx + 7, data, len);
		flen = len + 7;
	}

	for (try = 0; try < FT8006S_BUS_TRIES; try++) {
		int ret = ft8006s_spi_once(ts, flen);

		udelay(150);
		if (!ret && !(ts->rx[3] & 0xa0))
			return 0;
	}

	return -EIO;
}

static u16 ft8006s_crc_bus(const u8 *data, unsigned int len)
{
	u16 crc = 0xffff;
	unsigned int i, bit;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (bit = 0; bit < 8; bit++)
			crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
	}

	return crc;
}

static int ft8006s_read(struct ft8006s *ts, u8 addr, u8 *dst, u16 len)
{
	unsigned int flen = len + 9;
	int try;

	if (!len || len > FT8006S_REPORT_LEN)
		return -EINVAL;

	for (try = 0; try < FT8006S_BUS_TRIES; try++) {
		u16 crc, got;
		int ret;

		memset(ts->tx, 0, flen);
		ts->tx[0] = addr;
		ts->tx[1] = 0xa0;
		ts->tx[2] = len >> 8;
		ts->tx[3] = len & 0xff;

		ret = ft8006s_spi_once(ts, flen);
		udelay(150);
		if (ret || (ts->rx[3] & 0xa0))
			continue;

		crc = ft8006s_crc_bus(ts->rx + 7, len);
		got = get_unaligned_le16(ts->rx + 7 + len);
		if (crc != got)
			continue;

		memcpy(dst, ts->rx + 7, len);
		return 0;
	}

	return -EIO;
}

static void ft8006s_reset(struct ft8006s *ts)
{
	gpiod_set_value_cansleep(ts->reset, 1);
	msleep(1);
	gpiod_set_value_cansleep(ts->reset, 0);
}

static int ft8006s_check_bootid(struct ft8006s *ts)
{
	u8 id[2];
	int ret;

	ret = ft8006s_read(ts, 0x90, id, 2);
	if (ret)
		return ret;
	if (id[0] != 0x86 || id[1] != 0x32) {
		dev_dbg(&ts->spi->dev, "boot id %02x %02x\n", id[0], id[1]);
		return -EIO;
	}

	return 0;
}

static int ft8006s_enter_rom(struct ft8006s *ts)
{
	int reset, write;

	for (reset = 0; reset < FT8006S_BOOT_TRIES; reset++) {
		ft8006s_reset(ts);
		ft8006s_delay_12ms();

		for (write = 0; write < 3; write++) {
			if (ft8006s_write(ts, 0x55, NULL, 0))
				continue;
			ft8006s_delay_12ms();
			if (!ft8006s_check_bootid(ts))
				return 0;
		}
	}

	/* reported once per load, by ft8006s_program() */
	return -EIO;
}

/* the one line a failed load prints, bounded over the device's life */
static void ft8006s_bootid_failed(struct ft8006s *ts)
{
	if (ts->bootid_lines < FT8006S_BOOTID_LINES)
		dev_err(&ts->spi->dev, "boot id was not 86 32 (%u x %u resets)\n",
			FT8006S_LOAD_TRIES, FT8006S_BOOT_TRIES);
	else if (ts->bootid_lines == FT8006S_BOOTID_LINES)
		dev_err(&ts->spi->dev, "boot id failures after %u are not printed\n",
			FT8006S_BOOTID_LINES);
	ts->bootid_lines++;
}

static u16 ft8006s_crc_ecc(const u8 *data, unsigned int len)
{
	u16 crc = 0;
	unsigned int i, bit;

	for (i = 0; i + 1 < len; i += 2) {
		crc ^= ((u16)data[i] << 8) | data[i + 1];
		for (bit = 0; bit < 16; bit++)
			crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
	}

	return crc;
}

static int ft8006s_dpram(struct ft8006s *ts, const u8 *fw, unsigned int len)
{
	unsigned int off;

	for (off = 0; off < len; ) {
		unsigned int n = min_t(unsigned int, len - off, FT8006S_PACKET);
		u8 hdr[3] = { off >> 16, off >> 8, off };
		int ret;

		ret = ft8006s_write(ts, 0xad, hdr, 3);
		if (ret)
			return ret;
		ret = ft8006s_write(ts, 0xae, fw + off, n);
		if (ret)
			return ret;
		off += n;
	}

	return 0;
}

static int ft8006s_ecc(struct ft8006s *ts, const u8 *fw, unsigned int len)
{
	unsigned int off;

	for (off = 0; off < len; ) {
		unsigned int n = min_t(unsigned int, len - off, FT8006S_ECC_CHUNK);
		u16 crc, got;
		u8 cmd[6], status, raw[2];
		int ret, poll;

		if (n & 1)
			return -EINVAL;

		crc = ft8006s_crc_ecc(fw + off, n);
		cmd[0] = off >> 16;
		cmd[1] = off >> 8;
		cmd[2] = off;
		cmd[3] = n >> 16;
		cmd[4] = n >> 8;
		cmd[5] = n;
		ret = ft8006s_write(ts, 0xcc, cmd, 6);
		if (ret)
			return ret;

		udelay(2000);
		for (poll = 0; poll < FT8006S_ECC_POLLS; poll++) {
			ret = ft8006s_read(ts, 0xce, &status, 1);
			if (ret)
				return ret;
			if (status == 0xa5)
				break;
			udelay(1000);
		}
		if (poll == FT8006S_ECC_POLLS)
			return -EIO;

		ret = ft8006s_read(ts, 0xcd, raw, 2);
		if (ret)
			return ret;
		got = get_unaligned_be16(raw);
		if (got != crc) {
			dev_err(&ts->spi->dev, "ecc %04x != %04x at %u\n",
				got, crc, off);
			return -EIO;
		}
		off += n;
	}

	return 0;
}

static int ft8006s_program(struct ft8006s *ts, const u8 *fw, size_t size)
{
	struct device *dev = &ts->spi->dev;
	unsigned int len;
	u16 comp;
	u8 ver;
	int ret = -EIO, attempt, rom_fails = 0;

	if (size < 260)
		return -EINVAL;
	len = get_unaligned_be16(fw + 256);
	comp = get_unaligned_be16(fw + 258);
	if ((u16)(len + comp) != 0xffff || len < FT8006S_FW_MIN || len > size)
		return -EINVAL;

	for (attempt = 1; attempt <= FT8006S_LOAD_TRIES; attempt++) {
		ret = ft8006s_enter_rom(ts);
		if (ret) {
			rom_fails++;
			continue;
		}
		ret = ft8006s_dpram(ts, fw, len);
		if (ret)
			continue;
		ret = ft8006s_ecc(ts, fw, len);
		if (ret)
			continue;
		ret = ft8006s_write(ts, 0x08, NULL, 0);
		if (!ret)
			break;
	}
	if (ret) {
		if (rom_fails == FT8006S_LOAD_TRIES)
			ft8006s_bootid_failed(ts);
		return ret;
	}

	msleep(50);
	ret = ft8006s_read(ts, 0xa3, &ver, 1);
	if (ret)
		return ret;

	dev_info(dev, "firmware 0x%02x, %u bytes\n", ver, len);
	return 0;
}

static int ft8006s_load(struct ft8006s *ts, bool from_irq)
{
	struct device *dev = &ts->spi->dev;
	const struct firmware *fw;
	const char *name = FT8006S_FW_NAME;
	int ret;

	device_property_read_string(dev, "firmware-name", &name);
	ret = request_firmware(&fw, name, dev);
	if (ret) {
		dev_err(dev, "firmware %s: %d\n", name, ret);
		return ret;
	}

	if (!from_irq && ts->irq_ready)
		disable_irq(ts->spi->irq);

	mutex_lock(&ts->lock);
	ret = ft8006s_program(ts, fw->data, fw->size);
	mutex_unlock(&ts->lock);
	release_firmware(fw);

	if (!from_irq && ts->irq_ready)
		enable_irq(ts->spi->irq);

	return ret;
}

static void ft8006s_release_all(struct ft8006s *ts)
{
	int id;

	for (id = 0; id < FT8006S_MAX_POINTS; id++) {
		input_mt_slot(ts->input, id);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}
	ts->down = 0;
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

/* True when the 0xEF report asks for a firmware reload. */
static bool ft8006s_report(struct ft8006s *ts, const u8 *d)
{
	u16 seen = 0, down = 0;
	unsigned int n, i;

	if (d[1] == 0xef && d[2] == 0xef && d[3] == 0xef)
		return true;

	if ((d[0] & 0xf0) != 0x90)
		return false;

	n = d[1] & 0x0f;
	if (d[1] == 0xff && d[2] == 0xff && d[3] == 0xff &&
	    d[4] == 0xff && d[5] == 0xff) {
		ft8006s_release_all(ts);
		return false;
	}
	if (!n || n > FT8006S_MAX_POINTS) {
		if (!n)
			ft8006s_release_all(ts);
		return false;
	}

	for (i = 0; i < n; i++) {
		const u8 *p = d + 2 + i * 6;
		unsigned int x, y;
		u8 event, id, pressure, major;

		if (p[2] > 0x9f)
			return false;

		event = p[0] >> 6;
		id = p[2] >> 4;
		x = ((p[0] & 0x0f) << 8) | p[1];
		y = ((p[2] & 0x0f) << 8) | p[3];
		pressure = p[4] ? p[4] : 0x3f;
		major = (p[5] >> 4) ? (p[5] >> 4) : 9;
		seen |= BIT(id);

		input_mt_slot(ts->input, id);
		if (event == 0 || event == 2) {
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
			touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
			input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, major);
			input_report_abs(ts->input, ABS_MT_PRESSURE, pressure);
			down |= BIT(id);
		} else {
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
		}
	}

	for (i = 0; i < FT8006S_MAX_POINTS; i++) {
		if (!(ts->down & ~seen & BIT(i)))
			continue;
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}

	ts->down = down;
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	return false;
}

static irqreturn_t ft8006s_irq(int irq, void *data)
{
	struct ft8006s *ts = data;
	u8 report[FT8006S_REPORT_LEN];
	bool reload = false;
	int ret;

	mutex_lock(&ts->lock);
	ret = ft8006s_read(ts, 0x01, report, FT8006S_REPORT_LEN);
	if (!ret)
		reload = ft8006s_report(ts, report);
	mutex_unlock(&ts->lock);

	if (ret)
		return IRQ_HANDLED;

	if (reload) {
		ft8006s_release_all(ts);
		ft8006s_load(ts, true);
	}

	return IRQ_HANDLED;
}

/*
 * The panel has been prepared: the TDDI's display half is powered and its boot ROM
 * answers. One load per prepare; a failure prints its one line and waits for the next.
 */
static void ft8006s_load_work(struct work_struct *work)
{
	struct ft8006s *ts = container_of(work, struct ft8006s, load_work);

	/* the IRQ is off here (IRQF_NO_AUTOEN, or panel_unpreparing): the nested
	 * disable/enable in ft8006s_load() leaves it off
	 */
	if (ft8006s_load(ts, false))
		return;
	if (!ts->irq_on) {
		ts->irq_on = true;
		enable_irq(ts->spi->irq);
	}
}

/* under the panel's follower lock, on the display's commit path: never load here */
static int ft8006s_panel_prepared(struct drm_panel_follower *follower)
{
	struct ft8006s *ts = container_of(follower, struct ft8006s, follower);

	schedule_work(&ts->load_work);
	return 0;
}

/* the panel is about to power the display half off, and the firmware with it */
static int ft8006s_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct ft8006s *ts = container_of(follower, struct ft8006s, follower);

	cancel_work_sync(&ts->load_work);
	if (ts->irq_on) {
		disable_irq(ts->spi->irq);
		ts->irq_on = false;
	}
	ft8006s_release_all(ts);
	return 0;
}

static const struct drm_panel_follower_funcs ft8006s_follower_funcs = {
	.panel_prepared = ft8006s_panel_prepared,
	.panel_unpreparing = ft8006s_panel_unpreparing,
};

static int ft8006s_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct ft8006s *ts;
	struct input_dev *input;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	mutex_init(&ts->lock);
	spi_set_drvdata(spi, ts);
	INIT_DELAYED_WORK(&ts->resume_work, ft8006s_resume_work);
	INIT_WORK(&ts->load_work, ft8006s_load_work);

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "spi setup\n");

	ts->vcc = devm_regulator_get(dev, "vcc");
	if (IS_ERR(ts->vcc))
		return dev_err_probe(dev, PTR_ERR(ts->vcc), "vcc\n");
	ret = regulator_enable(ts->vcc);
	if (ret)
		return dev_err_probe(dev, ret, "enable vcc\n");
	ret = devm_add_action_or_reset(dev, ft8006s_reg_off, ts->vcc);
	if (ret)
		return ret;

	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "reset\n");

	ts->tx = devm_kzalloc(dev, FT8006S_FRAME_MAX, GFP_KERNEL);
	ts->rx = devm_kzalloc(dev, FT8006S_FRAME_MAX, GFP_KERNEL);
	if (!ts->tx || !ts->rx)
		return -ENOMEM;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	ts->input = input;
	input->name = "FocalTech FT8006S Touchscreen";
	input->id.bustype = BUS_SPI;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, 719, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, 1649, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);

	ret = input_mt_init_slots(input, FT8006S_MAX_POINTS, INPUT_MT_DIRECT);
	if (ret)
		return ret;
	ret = input_register_device(input);
	if (ret)
		return dev_err_probe(dev, ret, "input register\n");

	ts->follower_mode = drm_is_panel_follower(dev);
	if (!ts->follower_mode) {
		dev_info(dev, "no panel link in the device tree: firmware at probe, and after a resume by timed retry\n");
		ret = ft8006s_load(ts, false);
		if (ret)
			return ret;
	}

	if (spi->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "irq\n");
	/* a follower's IRQ stays off until the firmware is in (ft8006s_load_work()) */
	ret = devm_request_threaded_irq(dev, spi->irq, NULL, ft8006s_irq,
					IRQF_ONESHOT | (ts->follower_mode ? IRQF_NO_AUTOEN : 0),
					"ft8006s", ts);
	if (ret)
		return dev_err_probe(dev, ret, "irq request\n");
	ts->irq_ready = true;

	/* after the IRQ, so an unbind cancels the work before freeing it */
	ret = devm_add_action_or_reset(dev, ft8006s_cancel_resume, ts);
	if (ret || !ts->follower_mode)
		return ret;

	/*
	 * Last, so that an unbind unfollows first: that runs panel_unpreparing if the panel is
	 * prepared, before the work is cancelled and the IRQ freed. A panel already prepared
	 * calls ft8006s_panel_prepared() from here.
	 */
	ts->follower.funcs = &ft8006s_follower_funcs;
	ret = devm_drm_panel_add_follower(dev, &ts->follower);
	if (ret)
		return dev_err_probe(dev, ret, "follow the panel\n");
	dev_info(dev, "following the panel: firmware loads each time it is prepared\n");
	return 0;
}

static void ft8006s_resume_work(struct work_struct *work)
{
	struct ft8006s *ts = container_of(to_delayed_work(work), struct ft8006s,
					  resume_work);

	if (!ft8006s_load(ts, false))
		return;
	if (++ts->resume_tries < FT8006S_RESUME_TRIES) {
		schedule_delayed_work(&ts->resume_work,
				      msecs_to_jiffies(FT8006S_RESUME_DELAY_MS));
		return;
	}
	dev_err(&ts->spi->dev, "no firmware after resume (%u tries)\n",
		ts->resume_tries);
}

static void ft8006s_cancel_resume(void *data)
{
	struct ft8006s *ts = data;

	cancel_delayed_work_sync(&ts->resume_work);
	cancel_work_sync(&ts->load_work);
}

/* a follower has nothing to do here: the panel is unprepared and prepared around sleep */
static int ft8006s_suspend(struct device *dev)
{
	struct ft8006s *ts = spi_get_drvdata(to_spi_device(dev));

	if (ts->follower_mode)
		return 0;
	cancel_delayed_work_sync(&ts->resume_work);
	if (ts->irq_ready)
		disable_irq(ts->spi->irq);
	ft8006s_release_all(ts);
	return 0;
}

static int ft8006s_resume(struct device *dev)
{
	struct ft8006s *ts = spi_get_drvdata(to_spi_device(dev));

	if (ts->follower_mode)
		return 0;
	if (ts->irq_ready)
		enable_irq(ts->spi->irq);
	ts->resume_tries = 0;
	schedule_delayed_work(&ts->resume_work,
			      msecs_to_jiffies(FT8006S_RESUME_DELAY_MS));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft8006s_pm, ft8006s_suspend, ft8006s_resume);

static const struct of_device_id ft8006s_of_match[] = {
	{ .compatible = "focaltech,ft8006s" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft8006s_of_match);

static const struct spi_device_id ft8006s_spi_id[] = {
	{ "ft8006s", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, ft8006s_spi_id);

static struct spi_driver ft8006s_driver = {
	.probe		= ft8006s_probe,
	.id_table	= ft8006s_spi_id,
	.driver = {
		.name		= "ft8006s",
		.of_match_table	= ft8006s_of_match,
		.pm		= pm_sleep_ptr(&ft8006s_pm),
	},
};
module_spi_driver(ft8006s_driver);

MODULE_DESCRIPTION("FocalTech FT8006S SPI touchscreen");
MODULE_LICENSE("GPL");
