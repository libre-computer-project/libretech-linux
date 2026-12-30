// SPDX-License-Identifier: GPL-2.0-only
/*
 * I2C controller driver for Amlogic A9 SoCs
 *
 * The controller sends the address, the data and the start and stop
 * conditions itself. Software fills or drains a FIFO in each direction.
 * It shares no registers with the token based controller of i2c-meson.c.
 *
 * The interrupt bits follow the vendor's Linux, U-Boot and AOCPU drivers. The
 * datasheet has the end of a transfer at bit 8 instead of bit 7.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#define A9_I2C_CFG			0x04
#define  CFG_RX_THRESH			GENMASK(23, 16)
#define  CFG_TX_THRESH			GENMASK(15, 8)

#define A9_I2C_START			0x08
#define  START_PENDING			BIT(31)
#define  START_LEN			GENMASK(23, 12)
#define  START_ADDR			GENMASK(10, 1)
#define  START_READ			BIT(0)

#define A9_I2C_BUS			0x0c
#define  BUS_NO_STOP			BIT(18)
#define  BUS_HW_TIMING			BIT(17)
#define  BUS_FILTER			GENMASK(15, 12)
#define  BUS_RATIO			GENMASK(11, 0)

#define A9_I2C_TX_RD_ADDR		0x10
#define A9_I2C_TX_WR_ADDR		0x14
#define A9_I2C_RX_RD_ADDR		0x18
#define A9_I2C_RX_WR_ADDR		0x1c

#define A9_I2C_TX			0x20
#define A9_I2C_RX			0x24
#define  RX_EMPTY			BIT(9)
#define  RX_DATA			GENMASK(7, 0)

/* Status bits are cleared by writing 1. The enable register matches them. */
#define A9_I2C_IRQ_STATUS		0x30
#define A9_I2C_IRQ_ENABLE		0x34
#define  IRQ_NACK			BIT(0)
#define  IRQ_RX_THRESH			BIT(5)
#define  IRQ_TX_THRESH			BIT(6)
#define  IRQ_DONE			BIT(7)
#define  IRQ_ALL			GENMASK(15, 0)

/*
 * The datasheet gives each FIFO 32 bytes. The vendor drivers use 16 of them,
 * and so does this one until more is known to work.
 */
#define A9_I2C_FIFO_DEPTH		16
#define A9_I2C_FIFO_HALF		(A9_I2C_FIFO_DEPTH / 2)

/* The bus clock is the input clock divided by this, which must be above 8. */
#define A9_I2C_MIN_RATIO		9
#define A9_I2C_MAX_RATIO		FIELD_MAX(BUS_RATIO)
#define A9_I2C_MAX_LEN			GENMASK(11, 0)	/* width of START_LEN */

#define A9_I2C_TIMEOUT_MS		500

/**
 * struct a9_i2c - controller state
 * @adap:	I2C adapter
 * @regs:	mapped registers
 * @bus_cfg:	value of the bus register with a stop after the message
 * @done:	completed when a message ends
 * @lock:	protects the fields below and the FIFOs
 * @msg:	message in progress, NULL when idle
 * @pos:	bytes of @msg moved to or from the FIFO
 * @error:	result of the last message
 */
struct a9_i2c {
	struct i2c_adapter	adap;
	void __iomem		*regs;
	u32			bus_cfg;
	struct completion	done;
	spinlock_t		lock;
	struct i2c_msg		*msg;
	unsigned int		pos;
	int			error;
};

static void a9_i2c_reset_fifos(struct a9_i2c *i2c)
{
	writel(0, i2c->regs + A9_I2C_TX_RD_ADDR);
	writel(0, i2c->regs + A9_I2C_TX_WR_ADDR);
	/*
	 * A write to the read pointer fetches a byte, so the write pointer
	 * has to be reset before it.
	 */
	writel(0, i2c->regs + A9_I2C_RX_WR_ADDR);
	writel(0, i2c->regs + A9_I2C_RX_RD_ADDR);
}

static void a9_i2c_fill(struct a9_i2c *i2c, unsigned int space)
{
	struct i2c_msg *msg = i2c->msg;

	for (; space && i2c->pos < msg->len; space--)
		writel(msg->buf[i2c->pos++], i2c->regs + A9_I2C_TX);
}

static void a9_i2c_drain(struct a9_i2c *i2c)
{
	struct i2c_msg *msg = i2c->msg;
	u32 val;

	while (i2c->pos < msg->len) {
		val = readl(i2c->regs + A9_I2C_RX);
		if (val & RX_EMPTY)
			break;
		msg->buf[i2c->pos++] = FIELD_GET(RX_DATA, val);
	}
}

/* Ends the message. The caller holds the lock. */
static void a9_i2c_finish(struct a9_i2c *i2c, int error)
{
	writel(0, i2c->regs + A9_I2C_IRQ_ENABLE);
	writel(IRQ_ALL, i2c->regs + A9_I2C_IRQ_STATUS);
	a9_i2c_reset_fifos(i2c);

	i2c->error = error;
	i2c->msg = NULL;
}

static irqreturn_t a9_i2c_irq(int irq, void *data)
{
	struct a9_i2c *i2c = data;
	u32 status, enable;
	int error = 0;

	guard(spinlock)(&i2c->lock);

	enable = readl(i2c->regs + A9_I2C_IRQ_ENABLE);
	status = readl(i2c->regs + A9_I2C_IRQ_STATUS) & enable;
	if (!status)
		return IRQ_NONE;

	if (!i2c->msg) {
		a9_i2c_finish(i2c, 0);
		return IRQ_HANDLED;
	}

	if (status & IRQ_NACK) {
		a9_i2c_finish(i2c, -ENXIO);
		complete(&i2c->done);
		return IRQ_HANDLED;
	}

	if (i2c->msg->flags & I2C_M_RD) {
		a9_i2c_drain(i2c);
	} else if (status & IRQ_TX_THRESH) {
		a9_i2c_fill(i2c, A9_I2C_FIFO_HALF);
		if (i2c->pos == i2c->msg->len)
			writel(enable & ~IRQ_TX_THRESH,
			       i2c->regs + A9_I2C_IRQ_ENABLE);
	}

	if (status & IRQ_DONE) {
		/* All bytes must have passed through the FIFO by now. */
		if (i2c->pos != i2c->msg->len)
			error = -EIO;
		a9_i2c_finish(i2c, error);
		complete(&i2c->done);
		return IRQ_HANDLED;
	}

	/* The level is gone only after the FIFO access above. */
	writel(status, i2c->regs + A9_I2C_IRQ_STATUS);

	return IRQ_HANDLED;
}

static void a9_i2c_start(struct a9_i2c *i2c, struct i2c_msg *msg, bool stop)
{
	u32 enable = IRQ_NACK | IRQ_DONE;
	u32 start;

	guard(spinlock_irqsave)(&i2c->lock);

	i2c->msg = msg;
	i2c->pos = 0;
	i2c->error = 0;
	reinit_completion(&i2c->done);

	writel(0, i2c->regs + A9_I2C_IRQ_ENABLE);
	writel(FIELD_PREP(CFG_RX_THRESH, A9_I2C_FIFO_HALF) |
	       FIELD_PREP(CFG_TX_THRESH, A9_I2C_FIFO_HALF),
	       i2c->regs + A9_I2C_CFG);
	writel(i2c->bus_cfg | (stop ? 0 : BUS_NO_STOP),
	       i2c->regs + A9_I2C_BUS);
	a9_i2c_reset_fifos(i2c);

	start = START_PENDING | FIELD_PREP(START_LEN, msg->len) |
		FIELD_PREP(START_ADDR, msg->addr);

	if (msg->flags & I2C_M_RD) {
		start |= START_READ;
		if (msg->len > A9_I2C_FIFO_HALF)
			enable |= IRQ_RX_THRESH;
	} else if (!msg->len) {
		/* An address-only write still needs a byte in the FIFO. */
		writel(0, i2c->regs + A9_I2C_TX);
	} else {
		a9_i2c_fill(i2c, A9_I2C_FIFO_DEPTH);
		if (i2c->pos < msg->len)
			enable |= IRQ_TX_THRESH;
	}

	writel(start, i2c->regs + A9_I2C_START);

	/*
	 * An old NACK can be cleared only after the start. The address takes
	 * far longer than this, so no new status is lost.
	 */
	writel(IRQ_ALL, i2c->regs + A9_I2C_IRQ_STATUS);
	writel(enable, i2c->regs + A9_I2C_IRQ_ENABLE);
}

static int a9_i2c_xfer_msg(struct a9_i2c *i2c, struct i2c_msg *msg, bool stop)
{
	a9_i2c_start(i2c, msg, stop);

	if (wait_for_completion_timeout(&i2c->done,
					msecs_to_jiffies(A9_I2C_TIMEOUT_MS)))
		return i2c->error;

	guard(spinlock_irqsave)(&i2c->lock);

	/* The interrupt may have won the race for the lock. */
	if (!i2c->msg)
		return i2c->error;

	dev_dbg(&i2c->adap.dev, "timeout, address %#x, %u of %u bytes, status %#x\n",
		msg->addr, i2c->pos, msg->len,
		readl(i2c->regs + A9_I2C_IRQ_STATUS));

	writel(0, i2c->regs + A9_I2C_START);
	a9_i2c_finish(i2c, -ETIMEDOUT);

	return -ETIMEDOUT;
}

static int a9_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct a9_i2c *i2c = i2c_get_adapdata(adap);
	int i, ret;

	for (i = 0; i < num; i++) {
		ret = a9_i2c_xfer_msg(i2c, &msgs[i], i == num - 1);
		if (ret)
			return ret;
	}

	return num;
}

static u32 a9_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm a9_i2c_algo = {
	.xfer = a9_i2c_xfer,
	.functionality = a9_i2c_func,
};

static const struct i2c_adapter_quirks a9_i2c_quirks = {
	.flags = I2C_AQ_NO_ZERO_LEN_READ,
	.max_read_len = A9_I2C_MAX_LEN,
	.max_write_len = A9_I2C_MAX_LEN,
};

static int a9_i2c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct i2c_timings timings;
	struct a9_i2c *i2c;
	unsigned long ratio;
	struct clk *clk;
	int irq, ret;

	i2c = devm_kzalloc_obj(dev, struct a9_i2c);
	if (!i2c)
		return -ENOMEM;

	spin_lock_init(&i2c->lock);
	init_completion(&i2c->done);

	i2c->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2c->regs))
		return PTR_ERR(i2c->regs);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get the clock\n");

	i2c_parse_fw_timings(dev, &timings, true);
	if (!timings.bus_freq_hz)
		return dev_err_probe(dev, -EINVAL, "bus frequency is 0\n");

	ratio = DIV_ROUND_UP(clk_get_rate(clk), timings.bus_freq_hz);
	if (ratio < A9_I2C_MIN_RATIO || ratio > A9_I2C_MAX_RATIO)
		return dev_err_probe(dev, -EINVAL,
				     "cannot make %u Hz from a %lu Hz clock\n",
				     timings.bus_freq_hz, clk_get_rate(clk));

	i2c->bus_cfg = BUS_HW_TIMING | FIELD_PREP(BUS_FILTER, 1) |
		       FIELD_PREP(BUS_RATIO, ratio);

	/* The bootloader may have left an interrupt enabled. */
	a9_i2c_finish(i2c, 0);

	ret = devm_request_irq(dev, irq, a9_i2c_irq, 0, dev_name(dev), i2c);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the interrupt\n");

	strscpy(i2c->adap.name, "Amlogic A9 I2C adapter", sizeof(i2c->adap.name));
	i2c->adap.owner = THIS_MODULE;
	i2c->adap.algo = &a9_i2c_algo;
	i2c->adap.quirks = &a9_i2c_quirks;
	i2c->adap.dev.parent = dev;
	i2c->adap.dev.of_node = dev->of_node;
	i2c_set_adapdata(&i2c->adap, i2c);

	return devm_i2c_add_adapter(dev, &i2c->adap);
}

static const struct of_device_id a9_i2c_of_match[] = {
	{ .compatible = "amlogic,a9-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, a9_i2c_of_match);

static struct platform_driver a9_i2c_driver = {
	.probe = a9_i2c_probe,
	.driver = {
		.name = "amlogic-a9-i2c",
		.of_match_table = a9_i2c_of_match,
	},
};
module_platform_driver(a9_i2c_driver);

MODULE_DESCRIPTION("Amlogic A9 I2C controller driver");
MODULE_LICENSE("GPL");
