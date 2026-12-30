// SPDX-License-Identifier: GPL-2.0-only
/*
 * BOE TV110XUM-LB0 in-cell panel behind an ITE IT6112 DSI-to-dual-DSI bridge, as fitted to the
 * CHUWI HiPad Plus (MT8788 / MT8183 die).
 *
 * The IT6112 takes the SoC's 4-lane DSI stream on its MIPI RX side (I2C 0x5e) and drives the panel
 * over an 8-lane dual link from its MIPI TX side (I2C 0x56). This i2c driver programs both halves
 * of the bridge and registers a DSI device on the SoC's DSI host, presenting the panel as a
 * drm_panel. The panel itself only needs exit-sleep and display-on, which the bridge forwards from
 * its TX register 0x73.
 *
 * Structure (i2c bridge + DSI device + drm_panel, the DCS packet push) follows the BOE TV110XUM-LB2
 * / IT6112 driver by Arseniy Velikanov <me@adomerle.pw> (2025, GPL-2.0) and its port for the Fplus
 * T1100. The power sequence, register program and mode below are this tablet's own: read from the
 * HiPad's stock LK and kernel, which agree register for register. Where the T1100 port differs (a
 * TX PLL / timing block, HOLD_TX released before the DCS, RX 0x11 bit 1, RX 0x8a = 2), the HiPad
 * firmware is followed.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>

#include <video/mipi_display.h>

#define IT6112_MIPI_RX_I2CADDR		0x5e

#define IT6112_REG_CHIPID		0x02
#define IT6112_REG_REVID		0x03
#define IT6112_PRODUCT_ID		0x6112

/* TX (0x56) registers */
/* bit0, bit5 (HOLD_TX) set by the TX init; 0xfe/0x00 pulse */
#define IT6112_TX_RST			0x05
#define IT6112_TX_RST_SW		BIT(0)
#define IT6112_TX_RST_HOLD		BIT(5)
#define IT6112_TX_PWR			0x06
#define IT6112_TX_PWR_PD		BIT(1)
#define IT6112_TX_MCLK			0x10
#define IT6112_TX_MCLK_INVERSE		BIT(1)
#define IT6112_TX_LANE			0x11
#define IT6112_TX_LANE_4LANE		BIT(3)	/* clear: 8-lane dual link */
#define IT6112_TX_LANE_OUT_EN		BIT(7)	/* set around the DCS commands */
#define IT6112_TX_V_LPS			0x24
#define IT6112_TX_3C			0x3c
/* 0x3d..0x3f: written by the DCS sender, values per HOLD_TX state */
#define IT6112_TX_3D			0x3d
#define IT6112_TX_3E			0x3e
#define IT6112_TX_3F			0x3f
#define IT6112_TX_44			0x44
#define IT6112_TX_44_PRE_1T		BIT(2)
#define IT6112_TX_LPX			0x45
#define IT6112_TX_HS_PREPARE		0x47
#define IT6112_TX_70			0x70
#define IT6112_TX_70_HELD_DCS		BIT(2)	/* set around a DCS sent while HOLD_TX */
#define IT6112_TX_DCS_FIFO		0x73
#define IT6112_TX_DCS_CTRL		0x74
#define IT6112_TX_DCS_TYPE		0x75
#define IT6112_TX_B0			0xb0

/* RX (0x5e) registers */
#define IT6112_RX_RST			0x05
#define IT6112_RX_INT0			0x09
#define IT6112_RX_INT1			0x0a
#define IT6112_RX_INT2			0x0b
#define IT6112_RX_0C			0x0c
#define IT6112_RX_11			0x11
#define IT6112_RX_11_CFG5		BIT(0)
#define IT6112_RX_18			0x18
#define IT6112_RX_19			0x19
#define IT6112_RX_20			0x20
#define IT6112_RX_21			0x21
#define IT6112_RX_21_AUTO_FMT		BIT(3)
#define IT6112_RX_27			0x27
#define IT6112_RX_44			0x44
#define IT6112_RX_72			0x72
#define IT6112_RX_80			0x80
#define IT6112_RX_8A			0x8a
#define IT6112_RX_A0			0xa0

/*
 * DSI short packets the bridge forwards: data type 05 (DCS short write, no parameter) and their ECC
 */
#define IT6112_ECC_EXIT_SLEEP		0x36
#define IT6112_ECC_DISPLAY_ON		0x1c
#define IT6112_ECC_DISPLAY_OFF		0x06
#define IT6112_ECC_ENTER_SLEEP		0x2c

#define IT6112_DSI_NAME			"boe-tv110xum-lb0"

struct tv110xum_lb0 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	/* the bridge's MIPI TX side, the i2c device this driver binds */
	struct i2c_client *tx;
	struct i2c_client *rx;		/* the MIPI RX side, a dummy client at 0x5e */
	struct regulator *dvdd;
	struct regulator_bulk_data bias[2];	/* vpos, vneg */
	struct gpio_desc *reset;		/* asserted = in reset */
	struct gpio_desc *stby;
	struct gpio_desc *ext_pwr;
	/*
	 * Optional. On the HiPad Plus the stock "avdd" line (GPIO56) is the backlight's
	 * enable, which the stock backlight path raises; its DT gives that line to the
	 * backlight, not here.
	 */
	struct gpio_desc *avdd;
	/* the in-cell touch controller's reset, sequenced with the panel's; asserted = in reset */
	struct gpio_desc *ts_reset;
	enum drm_panel_orientation orientation;
};

static struct tv110xum_lb0 *to_lb0(struct drm_panel *panel)
{
	return container_of(panel, struct tv110xum_lb0, panel);
}

static int it6112_read(struct i2c_client *c, u8 reg)
{
	int ret = i2c_smbus_read_byte_data(c, reg);

	if (ret < 0)
		dev_err(&c->dev, "read 0x%02x failed: %d\n", reg, ret);
	return ret;
}

static void it6112_write(struct i2c_client *c, u8 reg, u8 val)
{
	int ret = i2c_smbus_write_byte_data(c, reg, val);

	if (ret < 0)
		dev_err(&c->dev, "write 0x%02x = 0x%02x failed: %d\n", reg, val, ret);
}

/* new = (old & ~mask) | (val & mask), the vendor's set_bits */
static void it6112_update(struct i2c_client *c, u8 reg, u8 mask, u8 val)
{
	int old = it6112_read(c, reg);

	if (old < 0)
		return;
	it6112_write(c, reg, (old & ~mask) | (val & mask));
}

/*
 * Panel power-up, the stock order (lcm_init in the HiPad's LK and kernel): everything off, 30 ms,
 * EXT_PWR, a settle, DVDD, 10 ms, the +-5.8 V bias, 10 ms, STBY, then the panel / touch reset
 * interleave, and a 120 ms settle before the bridge is programmed. Where the two copies differ the
 * longer wait is used: the settle after EXT_PWR is 200 us in the kernel (lcm_util.udelay) and
 * 200 ms in the Fplus T1100's LK; the reset interleave's waits are the same in both (5, 5, 7, 7 ms)
 * except the last two, 10 ms and 120 ms in the LK against 5 ms and 60 ms in the kernel.
 */
static int tv110xum_lb0_power_up(struct tv110xum_lb0 *p)
{
	int ret;

	/*
	 * The lines are requested GPIOD_ASIS so a lit panel is not glitched at probe;
	 * gpiod_set_value() on a line that is not an output is refused (-EPERM), so the first write
	 * makes each one an output.
	 */
	gpiod_direction_output(p->reset, 1);
	gpiod_direction_output(p->stby, 0);
	gpiod_set_value_cansleep(p->avdd, 0);
	gpiod_direction_output(p->ext_pwr, 0);
	msleep(30);
	gpiod_set_value_cansleep(p->ext_pwr, 1);
	msleep(200);

	ret = regulator_enable(p->dvdd);
	if (ret)
		goto err_ext_pwr;
	usleep_range(10000, 11000);

	/* positive then negative, in order: regulator_bulk_enable() enables them in parallel */
	ret = regulator_enable(p->bias[0].consumer);
	if (ret)
		goto err_dvdd;
	ret = regulator_enable(p->bias[1].consumer);
	if (ret)
		goto err_vpos;
	usleep_range(10000, 11000);

	/*
	 * Both resets are active-low lines: 0 here is the stock "high" (released), 1 its "low"
	 * (in reset)
	 */
	gpiod_set_value_cansleep(p->stby, 1);
	gpiod_direction_output(p->ts_reset, 0);		/* its first stock write */
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(p->reset, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(p->ts_reset, 1);
	usleep_range(7000, 8000);
	gpiod_set_value_cansleep(p->reset, 1);
	usleep_range(7000, 8000);
	gpiod_set_value_cansleep(p->ts_reset, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(p->reset, 0);
	msleep(120);

	return 0;

err_vpos:
	regulator_disable(p->bias[0].consumer);
err_dvdd:
	regulator_disable(p->dvdd);
err_ext_pwr:
	gpiod_set_value_cansleep(p->ext_pwr, 0);
	return ret;
}

/*
 * Power-down, the stock lcm_suspend: bias off, 20 ms, STBY, reset and DVDD low, 5 ms, EXT_PWR,
 * 20 ms
 */
static void tv110xum_lb0_power_down(struct tv110xum_lb0 *p)
{
	regulator_disable(p->bias[1].consumer);
	regulator_disable(p->bias[0].consumer);
	msleep(20);
	gpiod_set_value_cansleep(p->stby, 0);
	gpiod_set_value_cansleep(p->reset, 1);
	regulator_disable(p->dvdd);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(p->ext_pwr, 0);
	msleep(20);
}

/*
 * The bridge program, as the HiPad's LK (0x5602f350 / 0x5602ee9c / 0x5602ef68) and kernel
 * (it6112_mipi_power_on / _rx_init / _tx_init) run it. The 9-byte vendor config those read is
 * 01 00 00 00 3e 01 00 04 03; the bits it sets are written out here.
 */
static void it6112_bridge_init(struct tv110xum_lb0 *p)
{
	/* power-on */
	it6112_update(p->tx, IT6112_TX_PWR, IT6112_TX_PWR_PD, 0);
	usleep_range(1000, 1500);
	it6112_update(p->rx, IT6112_RX_RST, 0x0f, 0);
	it6112_update(p->tx, IT6112_TX_RST, 0xcc, 0);
	usleep_range(1000, 1500);

	/* MIPI RX */
	it6112_write(p->rx, IT6112_RX_INT0, 0xff);
	it6112_write(p->rx, IT6112_RX_INT1, 0xff);
	it6112_write(p->rx, IT6112_RX_INT2, 0x3f);
	it6112_write(p->rx, IT6112_RX_RST, 0x03);
	it6112_write(p->rx, IT6112_RX_RST, 0x00);
	it6112_update(p->rx, IT6112_RX_0C, 0x0f, 0x03);
	/* config [5] = 1 */
	it6112_update(p->rx, IT6112_RX_11, IT6112_RX_11_CFG5, IT6112_RX_11_CFG5);
	it6112_update(p->rx, IT6112_RX_18, 0xff, 0x43);
	it6112_update(p->rx, IT6112_RX_19, 0xf3, 0x03);
	it6112_update(p->rx, IT6112_RX_20, 0xf7, 0x03);
	it6112_update(p->rx, IT6112_RX_21, IT6112_RX_21_AUTO_FMT, IT6112_RX_21_AUTO_FMT);
	it6112_update(p->rx, IT6112_RX_44, 0x22, 0x22);
	/* config [4] */
	it6112_write(p->rx, IT6112_RX_27, 0x3e);
	it6112_write(p->rx, IT6112_RX_72, 0x07);
	/* LK: 3; the stock kernel's re-init writes 2 */
	it6112_update(p->rx, IT6112_RX_8A, 0x07, 0x03);
	it6112_update(p->rx, IT6112_RX_A0, 0x01, 0x01);
	it6112_update(p->rx, IT6112_RX_80, 0x3f, 0x07);		/* config [3] = 0 */

	/* MIPI TX: 8-lane dual link, no PLL / timing block on this tablet */
	it6112_update(p->tx, IT6112_TX_RST, IT6112_TX_RST_SW, IT6112_TX_RST_SW);
	it6112_update(p->tx, IT6112_TX_RST, IT6112_TX_RST_HOLD, IT6112_TX_RST_HOLD);
	usleep_range(1000, 1500);
	/* config [6] = 0 */
	it6112_update(p->tx, IT6112_TX_MCLK, IT6112_TX_MCLK_INVERSE, 0);
	/* config [3] = 0 */
	it6112_update(p->tx, IT6112_TX_LANE, IT6112_TX_LANE_4LANE, 0);
	it6112_update(p->tx, IT6112_TX_V_LPS, 0x0f, 0x01);
	it6112_update(p->tx, IT6112_TX_3C, 0x20, 0x20);
	it6112_update(p->tx, IT6112_TX_44, IT6112_TX_44_PRE_1T, IT6112_TX_44_PRE_1T);
	it6112_update(p->tx, IT6112_TX_LPX, 0x0f, 0x03);
	it6112_update(p->tx, IT6112_TX_HS_PREPARE, 0xf0, 0x10);
	it6112_update(p->tx, IT6112_TX_B0, 0xff, 0x27);
	usleep_range(1000, 1500);
}

/*
 * One DSI short packet through the bridge, as the stock sender (LK 0x5602f230, writer 0x5602f1c0)
 * sends it. It reads HOLD_TX first and takes one of two paths: held (the TX init leaves it so),
 * it sets TX 0x70 bit 2 and writes 0x3d..0x3f = 00 00 30 around the packet; released, it writes
 * 00 10 90 and leaves 0x70 alone. The packet is the header bytes into the TX FIFO, then
 * length | 0x40, then the packet type; 10 ms after it, 20 ms after the whole send.
 */
static void it6112_dcs(struct tv110xum_lb0 *p, u8 cmd, u8 ecc)
{
	int rst = it6112_read(p->tx, IT6112_TX_RST);
	bool held;

	/* An unreadable HOLD_TX would pick the wrong path for a held bridge: send nothing */
	if (rst < 0) {
		dev_err(&p->tx->dev, "DCS 0x%02x not sent: TX 0x05 read failed (%d)\n", cmd, rst);
		return;
	}
	held = rst & IT6112_TX_RST_HOLD;

	if (held)
		it6112_update(p->tx, IT6112_TX_70, IT6112_TX_70_HELD_DCS, IT6112_TX_70_HELD_DCS);
	it6112_write(p->tx, IT6112_TX_3D, 0x00);
	it6112_write(p->tx, IT6112_TX_3E, held ? 0x00 : 0x10);
	it6112_write(p->tx, IT6112_TX_3F, held ? 0x30 : 0x90);

	it6112_write(p->tx, IT6112_TX_DCS_FIFO, 0x05);
	it6112_write(p->tx, IT6112_TX_DCS_FIFO, cmd);
	it6112_write(p->tx, IT6112_TX_DCS_FIFO, 0x00);
	it6112_write(p->tx, IT6112_TX_DCS_FIFO, ecc);
	it6112_write(p->tx, IT6112_TX_DCS_CTRL, 0x44);
	it6112_write(p->tx, IT6112_TX_DCS_TYPE, 0x87);
	usleep_range(10000, 11000);

	if (held)
		it6112_update(p->tx, IT6112_TX_70, IT6112_TX_70_HELD_DCS, 0);
	msleep(20);
}

static int it6112_product_id(struct tv110xum_lb0 *p);

static int tv110xum_lb0_prepare(struct drm_panel *panel)
{
	struct tv110xum_lb0 *p = to_lb0(panel);
	int ret, pid;

	ret = tv110xum_lb0_power_up(p);
	if (ret) {
		dev_err(&p->tx->dev, "power-up failed: %d\n", ret);
		return ret;
	}

	/* probe() tolerates a bridge that does not answer; after power-up it must */
	pid = it6112_product_id(p);
	if (pid != IT6112_PRODUCT_ID) {
		dev_err(&p->tx->dev, "bridge after power-up: product id %d (0x%04x), not 0x%04x\n",
			pid, pid < 0 ? 0 : pid, IT6112_PRODUCT_ID);
		tv110xum_lb0_power_down(p);
		return pid < 0 ? pid : -ENODEV;
	}
	it6112_bridge_init(p);

	return 0;
}

/*
 * ->enable() runs once the SoC's DSI stream is up. The stock set-output: output enable, 10 ms, exit
 * sleep, 100 ms, display on, then output enable off and the TX 0x05 0xfe -> 0x00 pulse that
 * releases the hold.
 */
static int tv110xum_lb0_enable(struct drm_panel *panel)
{
	struct tv110xum_lb0 *p = to_lb0(panel);

	it6112_update(p->tx, IT6112_TX_LANE, IT6112_TX_LANE_OUT_EN, IT6112_TX_LANE_OUT_EN);
	usleep_range(10000, 11000);
	it6112_dcs(p, MIPI_DCS_EXIT_SLEEP_MODE, IT6112_ECC_EXIT_SLEEP);
	msleep(100);
	it6112_dcs(p, MIPI_DCS_SET_DISPLAY_ON, IT6112_ECC_DISPLAY_ON);
	usleep_range(1000, 1500);
	it6112_update(p->tx, IT6112_TX_LANE, IT6112_TX_LANE_OUT_EN, 0);
	usleep_range(1000, 1500);
	it6112_write(p->tx, IT6112_TX_RST, 0xfe);
	it6112_write(p->tx, IT6112_TX_RST, 0x00);

	return 0;
}

/*
 * The stock power-off: display off, 100 ms, enter sleep, then TX / RX into reset and the TX
 * power-down bit
 */
static int tv110xum_lb0_disable(struct drm_panel *panel)
{
	struct tv110xum_lb0 *p = to_lb0(panel);

	it6112_dcs(p, MIPI_DCS_SET_DISPLAY_OFF, IT6112_ECC_DISPLAY_OFF);
	msleep(100);
	it6112_dcs(p, MIPI_DCS_ENTER_SLEEP_MODE, IT6112_ECC_ENTER_SLEEP);
	it6112_update(p->tx, IT6112_TX_RST, 0xfe, 0xfe);
	it6112_update(p->rx, IT6112_RX_RST, 0x03, 0x03);
	it6112_update(p->tx, IT6112_TX_PWR, IT6112_TX_PWR_PD, IT6112_TX_PWR_PD);

	return 0;
}

static int tv110xum_lb0_unprepare(struct drm_panel *panel)
{
	tv110xum_lb0_power_down(to_lb0(panel));

	return 0;
}

/*
 * The stock lcm_get_params, which the LK log's DISPCHECK dump repeats: 1600 x 2176, H sync / bp /
 * fp 14 / 25 / 25, V 8 / 73 / 250, 166 x 226 mm. The stock DSI PLL runs at 800 MHz, 1.6 Gbit/s a
 * lane, and so does this clock (x 24 / 4 lanes). That is not 60 Hz over 1664 x 2507 pixels (250.3
 * MHz): mtk_dsi on MT8183 drops to LP between lines, and its LP entry and exit at 1.6 Gbit/s
 * (79 cycles x 4 lanes + 14 = 330 bytes) do not fit in HFP + HBP (140 bytes), so every line
 * grows by them. 4992 + 330 bytes a line at 800 MB/s is 60.0 Hz; the 250.3 MHz clock (1.502
 * Gbit/s) would give 56.5 Hz (calculated from mtk_dsi_phy_timconfig and
 * mtk_dsi_config_vdo_timing_per_line_lp). DRM reports the nominal 63.9 Hz.
 */
static const struct drm_display_mode tv110xum_lb0_mode = {
	.clock = 266666,
	.hdisplay = 1600,
	.hsync_start = 1600 + 25,
	.hsync_end = 1600 + 25 + 14,
	.htotal = 1600 + 25 + 14 + 25,
	.vdisplay = 2176,
	.vsync_start = 2176 + 250,
	.vsync_end = 2176 + 250 + 8,
	.vtotal = 2176 + 250 + 8 + 73,
	.width_mm = 166,
	.height_mm = 226,
};

static int tv110xum_lb0_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &tv110xum_lb0_mode);
	if (!mode)
		return -ENOMEM;
	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	drm_mode_probed_add(connector, mode);

	return 1;
}

static enum drm_panel_orientation tv110xum_lb0_get_orientation(struct drm_panel *panel)
{
	return to_lb0(panel)->orientation;
}

static const struct drm_panel_funcs tv110xum_lb0_funcs = {
	.prepare = tv110xum_lb0_prepare,
	.enable = tv110xum_lb0_enable,
	.disable = tv110xum_lb0_disable,
	.unprepare = tv110xum_lb0_unprepare,
	.get_modes = tv110xum_lb0_get_modes,
	.get_orientation = tv110xum_lb0_get_orientation,
};

static int it6112_product_id(struct tv110xum_lb0 *p)
{
	int rev = it6112_read(p->tx, IT6112_REG_REVID);
	int chip = it6112_read(p->tx, IT6112_REG_CHIPID);

	if (rev < 0)
		return rev;
	if (chip < 0)
		return chip;
	return (rev << 8) | chip;
}

static int tv110xum_lb0_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct mipi_dsi_device_info info = { .type = IT6112_DSI_NAME, .channel = 0 };
	struct device_node *endpoint, *host_node;
	struct mipi_dsi_host *host;
	struct tv110xum_lb0 *p;
	int ret, pid;

	p = devm_drm_panel_alloc(dev, struct tv110xum_lb0, panel, &tv110xum_lb0_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(p))
		return PTR_ERR(p);
	p->tx = i2c;
	p->rx = devm_i2c_new_dummy_device(dev, i2c->adapter, IT6112_MIPI_RX_I2CADDR);
	if (IS_ERR(p->rx))
		return dev_err_probe(dev, PTR_ERR(p->rx), "MIPI RX client at 0x%02x\n",
				     IT6112_MIPI_RX_I2CADDR);
	i2c_set_clientdata(i2c, p);

	p->dvdd = devm_regulator_get(dev, "dvdd");
	if (IS_ERR(p->dvdd))
		return dev_err_probe(dev, PTR_ERR(p->dvdd), "dvdd supply\n");
	p->bias[0].supply = "vpos";
	p->bias[1].supply = "vneg";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(p->bias), p->bias);
	if (ret)
		return dev_err_probe(dev, ret, "vpos / vneg supplies\n");

	/* GPIOD_ASIS: the bootloader leaves the panel lit; prepare() owns the sequence */
	p->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(p->reset))
		return dev_err_probe(dev, PTR_ERR(p->reset), "reset gpio\n");
	p->stby = devm_gpiod_get_optional(dev, "stby", GPIOD_ASIS);
	if (IS_ERR(p->stby))
		return dev_err_probe(dev, PTR_ERR(p->stby), "stby gpio\n");
	p->ext_pwr = devm_gpiod_get_optional(dev, "ext-pwr", GPIOD_ASIS);
	if (IS_ERR(p->ext_pwr))
		return dev_err_probe(dev, PTR_ERR(p->ext_pwr), "ext-pwr gpio\n");
	p->avdd = devm_gpiod_get_optional(dev, "avdd", GPIOD_OUT_LOW);
	if (IS_ERR(p->avdd))
		return dev_err_probe(dev, PTR_ERR(p->avdd), "avdd gpio\n");
	p->ts_reset = devm_gpiod_get_optional(dev, "touch-reset", GPIOD_ASIS);
	if (IS_ERR(p->ts_reset))
		return dev_err_probe(dev, PTR_ERR(p->ts_reset), "touch-reset gpio\n");

	/*
	 * The bridge answers only while DVDD and EXT_PWR are up, which the bootloader leaves so. A
	 * bridge that does not answer here is not proof of absence -- prepare() powers it -- so
	 * only a wrong id refuses the bind.
	 */
	pid = it6112_product_id(p);
	if (pid >= 0 && pid != IT6112_PRODUCT_ID)
		return dev_err_probe(dev, -ENODEV, "unknown product id 0x%04x\n", pid);
	if (pid < 0)
		dev_warn(dev, "bridge does not answer before power-up (%d)\n", pid);

	/* The stock lcm_init programs the bridge with the SoC's DSI already up: DSI first */
	p->panel.prepare_prev_first = true;
	p->orientation = DRM_MODE_PANEL_ORIENTATION_UNKNOWN;
	drm_of_get_panel_orientation(dev->of_node, &p->orientation);
	ret = drm_panel_of_backlight(&p->panel);
	if (ret)
		return dev_err_probe(dev, ret, "backlight\n");

	endpoint = of_graph_get_endpoint_by_regs(dev->of_node, 0, -1);
	if (!endpoint)
		return dev_err_probe(dev, -ENODEV, "no DSI endpoint\n");
	host_node = of_graph_get_remote_port_parent(endpoint);
	of_node_put(endpoint);
	if (!host_node)
		return -ENODEV;
	host = of_find_mipi_dsi_host_by_node(host_node);
	of_node_put(host_node);
	if (!host)
		return -EPROBE_DEFER;

	/* No .node: the host finds this panel through its own port, never through the DSI device */
	drm_panel_add(&p->panel);
	p->dsi = mipi_dsi_device_register_full(host, &info);
	if (IS_ERR(p->dsi)) {
		drm_panel_remove(&p->panel);
		return dev_err_probe(dev, PTR_ERR(p->dsi), "DSI device registration\n");
	}

	if (pid < 0)
		dev_info(dev, "IT6112 (not yet powered), panel on DSI host %s\n",
			 dev_name(host->dev));
	else
		dev_info(dev, "IT6112 (product id 0x%04x), panel on DSI host %s\n", pid,
			 dev_name(host->dev));
	return 0;
}

static void tv110xum_lb0_remove(struct i2c_client *i2c)
{
	struct tv110xum_lb0 *p = i2c_get_clientdata(i2c);

	mipi_dsi_device_unregister(p->dsi);
	drm_panel_remove(&p->panel);
}

static int tv110xum_lb0_dsi_probe(struct mipi_dsi_device *dsi)
{
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->lanes = 4;

	return mipi_dsi_attach(dsi);
}

static void tv110xum_lb0_dsi_remove(struct mipi_dsi_device *dsi)
{
	mipi_dsi_detach(dsi);
}

/* mipi_dsi_device_match() falls back to the device name, so the driver name equals info.type */
static struct mipi_dsi_driver tv110xum_lb0_dsi_driver = {
	.driver.name = IT6112_DSI_NAME,
	.probe = tv110xum_lb0_dsi_probe,
	.remove = tv110xum_lb0_dsi_remove,
};

static const struct of_device_id tv110xum_lb0_of_ids[] = {
	{ .compatible = "boe,tv110xum-lb0-it6112" },
	{ }
};
MODULE_DEVICE_TABLE(of, tv110xum_lb0_of_ids);

static struct i2c_driver tv110xum_lb0_i2c_driver = {
	.driver = {
		.name = "panel-boe-tv110xum-lb0-it6112",
		.of_match_table = tv110xum_lb0_of_ids,
	},
	.probe = tv110xum_lb0_probe,
	.remove = tv110xum_lb0_remove,
};

static int __init tv110xum_lb0_init(void)
{
	int ret = mipi_dsi_driver_register(&tv110xum_lb0_dsi_driver);

	if (ret)
		return ret;
	ret = i2c_add_driver(&tv110xum_lb0_i2c_driver);
	if (ret)
		mipi_dsi_driver_unregister(&tv110xum_lb0_dsi_driver);
	return ret;
}
module_init(tv110xum_lb0_init);

static void __exit tv110xum_lb0_exit(void)
{
	i2c_del_driver(&tv110xum_lb0_i2c_driver);
	mipi_dsi_driver_unregister(&tv110xum_lb0_dsi_driver);
}
module_exit(tv110xum_lb0_exit);

MODULE_DESCRIPTION("BOE TV110XUM-LB0 panel behind an ITE IT6112 bridge (CHUWI HiPad Plus)");
MODULE_LICENSE("GPL");
