// SPDX-License-Identifier: GPL-2.0-only
/*
 * PC9202 watchdog
 *
 * The PC9202 is an I2C authentication chip with a power-on reset and a watchdog
 * in it. Its datasheet names the watchdog and describes no register. The
 * register and its values are those of Firefly's GPL driver for the AIO-3588L.
 */

#include <linux/array_size.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/watchdog.h>

#define PC9202_WDT_CTRL		0x01
#define PC9202_WDT_OFF		0x00

struct pc9202_wdt {
	struct i2c_client *client;
	struct gpio_desc *enable;
	struct watchdog_device wdd;
};

/* Writing a period starts the timer, and starts it again when it runs. */
static const struct {
	unsigned int ms;
	u8 ctrl;
} pc9202_periods[] = {
	{ 640, 0xc8 },
	{ 2560, 0xd8 },
	{ 10240, 0xe8 },
	{ 40960, 0xf8 },
};

#define PC9202_MAX_MS		40960

static bool nowayout = WATCHDOG_NOWAYOUT;
module_param(nowayout, bool, 0);
MODULE_PARM_DESC(nowayout, "Watchdog cannot be stopped once started (default="
		 __MODULE_STRING(WATCHDOG_NOWAYOUT) ")");

static int pc9202_wdt_ping(struct watchdog_device *wdd)
{
	struct pc9202_wdt *wdt = watchdog_get_drvdata(wdd);
	unsigned int i;

	/* The shortest period that is no shorter than the timeout */
	for (i = 0; i < ARRAY_SIZE(pc9202_periods) - 1; i++)
		if (pc9202_periods[i].ms >= wdd->timeout * 1000)
			break;

	return i2c_smbus_write_byte_data(wdt->client, PC9202_WDT_CTRL,
					 pc9202_periods[i].ctrl);
}

static int pc9202_wdt_start(struct watchdog_device *wdd)
{
	struct pc9202_wdt *wdt = watchdog_get_drvdata(wdd);
	int ret;

	/* The period first: what an enabled chip does without one is not known */
	ret = pc9202_wdt_ping(wdd);
	if (ret)
		return ret;

	return gpiod_set_value_cansleep(wdt->enable, 1);
}

static int pc9202_wdt_stop(struct watchdog_device *wdd)
{
	struct pc9202_wdt *wdt = watchdog_get_drvdata(wdd);
	int ret, err;

	/* Either one alone stops it, so try both. */
	ret = i2c_smbus_write_byte_data(wdt->client, PC9202_WDT_CTRL, PC9202_WDT_OFF);
	err = gpiod_set_value_cansleep(wdt->enable, 0);

	return ret ?: err;
}

static int pc9202_wdt_set_timeout(struct watchdog_device *wdd, unsigned int timeout)
{
	wdd->timeout = timeout;

	/* The core pings after this, which writes the new period. */
	return 0;
}

static const struct watchdog_info pc9202_wdt_info = {
	.options = WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE,
	.identity = "PC9202 watchdog",
};

static const struct watchdog_ops pc9202_wdt_ops = {
	.owner = THIS_MODULE,
	.start = pc9202_wdt_start,
	.stop = pc9202_wdt_stop,
	.ping = pc9202_wdt_ping,
	.set_timeout = pc9202_wdt_set_timeout,
};

static int pc9202_wdt_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct pc9202_wdt *wdt;
	int ctrl, ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA))
		return -ENODEV;

	wdt = devm_kzalloc(dev, sizeof(*wdt), GFP_KERNEL);
	if (!wdt)
		return -ENOMEM;
	wdt->client = client;

	ctrl = i2c_smbus_read_byte_data(client, PC9202_WDT_CTRL);
	if (ctrl < 0)
		return dev_err_probe(dev, ctrl, "no answer\n");

	/* Left as it is: the bootloader may have started the watchdog. */
	wdt->enable = devm_gpiod_get_optional(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(wdt->enable))
		return dev_err_probe(dev, PTR_ERR(wdt->enable), "enable GPIO\n");

	wdt->wdd.parent = dev;
	wdt->wdd.info = &pc9202_wdt_info;
	wdt->wdd.ops = &pc9202_wdt_ops;
	wdt->wdd.timeout = 30;
	wdt->wdd.min_timeout = 1;
	wdt->wdd.max_hw_heartbeat_ms = PC9202_MAX_MS;
	watchdog_set_drvdata(&wdt->wdd, wdt);
	watchdog_set_nowayout(&wdt->wdd, nowayout);
	watchdog_init_timeout(&wdt->wdd, 0, dev);
	watchdog_stop_on_reboot(&wdt->wdd);
	watchdog_stop_on_unregister(&wdt->wdd);

	if (ctrl != PC9202_WDT_OFF &&
	    (!wdt->enable || gpiod_get_value_cansleep(wdt->enable) != 0)) {
		/* Its period may be a short one: take it over now. */
		ret = gpiod_direction_output(wdt->enable, 1);
		if (!ret)
			ret = pc9202_wdt_ping(&wdt->wdd);
		if (ret)
			return dev_err_probe(dev, ret, "cannot take over the running watchdog\n");
		set_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
	} else {
		ret = gpiod_direction_output(wdt->enable, 0);
		if (ret)
			return dev_err_probe(dev, ret, "enable GPIO\n");
	}

	return devm_watchdog_register_device(dev, &wdt->wdd);
}

static const struct of_device_id pc9202_wdt_of_match[] = {
	{ .compatible = "firefly,pc9202" },
	{ }
};
MODULE_DEVICE_TABLE(of, pc9202_wdt_of_match);

static const struct i2c_device_id pc9202_wdt_id[] = {
	{ "pc9202" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, pc9202_wdt_id);

static struct i2c_driver pc9202_wdt_driver = {
	.driver = {
		.name = "pc9202-wdt",
		.of_match_table = pc9202_wdt_of_match,
	},
	.probe = pc9202_wdt_probe,
	.id_table = pc9202_wdt_id,
};
module_i2c_driver(pc9202_wdt_driver);

MODULE_DESCRIPTION("PC9202 watchdog driver");
MODULE_LICENSE("GPL");
