// SPDX-License-Identifier: GPL-2.0-only
/*
 * The two 720x1650 TDDI panels the UMIDIGI F3 ships with: a Novatek NT36525B and a FocalTech
 * FT8006S module. Which one a unit carries is not known from its firmware (the stock driver probes
 * both); each has its own compatible, and prepare() reads the panel's ID and refuses the init when
 * the other panel identifies itself.
 *
 * Init sequences, timings and the reset / sleep sequences are the stock ones, decoded from the
 * phone's Teksun hardware-description partition and confirmed against the stock kernel's
 * lcm_get_params. Never
 * run on hardware.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include <video/mipi_display.h>

struct f3_panel_desc {
	const char *name;
	const struct drm_display_mode *mode;
	void (*init)(struct mipi_dsi_multi_context *ctx);
	void (*reset)(struct gpio_desc *reset);		/* the power-on reset, before the ID read */
	void (*init_reset)(struct gpio_desc *reset);	/* a second reset the init starts with */
	void (*off_tail)(struct mipi_dsi_multi_context *ctx);
	u8 id_reg;		/* the DCS register the stock compare_id reads */
	u8 id_val;		/* what this panel answers there (first byte) */
};

struct f3_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	const struct f3_panel_desc *desc;
	struct regulator_bulk_data supplies[3];	/* vddp (bias enable), avdd (+), avee (-) */
	struct gpio_desc *reset;		/* asserted = in reset */
};

static struct f3_panel *to_f3(struct drm_panel *panel)
{
	return container_of(panel, struct f3_panel, panel);
}

/* Stock power-on / reset (id 24): release 10 ms, reset 10 ms, release, 50 ms */
static void nt36525b_reset(struct gpio_desc *reset)
{
	gpiod_set_value_cansleep(reset, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(reset, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(reset, 0);
	msleep(50);
}

/* Stock init (id 26) up to exit-sleep / display-on, which panel_prepare() sends */
static void nt36525b_init(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_msleep(ctx, 10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x03, 0x54);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x05, 0xa9);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x07, 0x69);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x08, 0xb7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0e, 0x87);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0f, 0x55);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x69, 0xa9);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x88, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x94, 0xc0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x95, 0x09);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x96, 0x09);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1f, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x23);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x12, 0xba);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x15, 0xe2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x16, 0x0b);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x24);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x06);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x01, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x02, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x03, 0x1d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x04, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x05, 0x05);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x06, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x07, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x08, 0x0c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x09, 0x0c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0a, 0x0d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0b, 0x0d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0c, 0x0e);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0d, 0x0e);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0e, 0x0f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0f, 0x0f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x10, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x11, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x12, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x13, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x14, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x15, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x16, 0x06);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x17, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x18, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x19, 0x1d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1a, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1b, 0x05);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1c, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1d, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1e, 0x0c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1f, 0x0c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x20, 0x0d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x21, 0x0d);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x22, 0x0e);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x23, 0x0e);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x24, 0x0f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x25, 0x0f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x26, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x27, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x28, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x29, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2a, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2b, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2f, 0x08);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x30, 0x06);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x31, 0x42);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x37, 0x44);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x38, 0x44);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x39, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3a, 0x76);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3b, 0x82);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3d, 0x93);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4d, 0x12);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4e, 0x34);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x55, 0x87);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x56, 0x44);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x58, 0x21);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x59, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5a, 0xa2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5b, 0x9b);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5c, 0x8c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5d, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5e, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x60, 0x30);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x61, 0x72);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x64, 0x21);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x82, 0x08);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x83, 0x09);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x84, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x86, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x8d, 0x80);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x8e, 0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x92, 0xae);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x93, 0x0a);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x94, 0x0a);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xab, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xad, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xaf, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x05);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb1, 0xab);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x25);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0a, 0x82);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0b, 0x16);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0c, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x17, 0x82);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x18, 0x06);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x19, 0x0f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x26);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0xa0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x27);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x13, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x15, 0xb4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x1f, 0x55);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x26, 0x0f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc0, 0x18);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc1, 0xf8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc2, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc3, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc4, 0xf8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc5, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xc6, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xaf, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x0b, 0x00, 0x22, 0x00, 0x44, 0x00, 0x5f,
				     0x00, 0x76, 0x00, 0x8b, 0x00, 0x9e, 0x00, 0xaf);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb1, 0x00, 0xbf, 0x00, 0xf4, 0x01, 0x1a, 0x01, 0x57,
				     0x01, 0x82, 0x01, 0xc8, 0x01, 0xfc, 0x01, 0xfe);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb2, 0x02, 0x32, 0x02, 0x6c, 0x02, 0x96, 0x02, 0xcb,
				     0x02, 0xf2, 0x03, 0x20, 0x03, 0x31, 0x03, 0x40);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb3, 0x03, 0x53, 0x03, 0x68, 0x03, 0x83, 0x03, 0xa3,
				     0x03, 0xc7, 0x03, 0xdb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb4, 0x00, 0x0b, 0x00, 0x22, 0x00, 0x44, 0x00, 0x5f,
				     0x00, 0x76, 0x00, 0x8b, 0x00, 0x9e, 0x00, 0xaf);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb5, 0x00, 0xbf, 0x00, 0xf4, 0x01, 0x1a, 0x01, 0x57,
				     0x01, 0x82, 0x01, 0xc8, 0x01, 0xfc, 0x01, 0xfe);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb6, 0x02, 0x32, 0x02, 0x6c, 0x02, 0x96, 0x02, 0xcb,
				     0x02, 0xf2, 0x03, 0x20, 0x03, 0x31, 0x03, 0x40);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb7, 0x03, 0x53, 0x03, 0x68, 0x03, 0x83, 0x03, 0xa3,
				     0x03, 0xc7, 0x03, 0xdb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb8, 0x00, 0x0b, 0x00, 0x22, 0x00, 0x44, 0x00, 0x5f,
				     0x00, 0x76, 0x00, 0x8b, 0x00, 0x9e, 0x00, 0xaf);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x00, 0xbf, 0x00, 0xf4, 0x01, 0x1a, 0x01, 0x57,
				     0x01, 0x82, 0x01, 0xc8, 0x01, 0xfc, 0x01, 0xfe);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x02, 0x32, 0x02, 0x6c, 0x02, 0x96, 0x02, 0xcb,
				     0x02, 0xf2, 0x03, 0x20, 0x03, 0x31, 0x03, 0x40);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbb, 0x03, 0x53, 0x03, 0x68, 0x03, 0x83, 0x03, 0xa3,
				     0x03, 0xc7, 0x03, 0xdb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x21);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x03, 0x00, 0x1a, 0x00, 0x3c, 0x00, 0x57,
				     0x00, 0x6e, 0x00, 0x83, 0x00, 0x96, 0x00, 0xa7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb1, 0x00, 0xb7, 0x00, 0xec, 0x01, 0x12, 0x01, 0x4f,
				     0x01, 0x7a, 0x01, 0xc0, 0x01, 0xf4, 0x01, 0xf6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb2, 0x02, 0x2a, 0x02, 0x64, 0x02, 0x8e, 0x02, 0xc3,
				     0x02, 0xea, 0x03, 0x18, 0x03, 0x29, 0x03, 0x38);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb3, 0x03, 0x4b, 0x03, 0x60, 0x03, 0x7b, 0x03, 0x9b,
				     0x03, 0xbf, 0x03, 0xd3);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb4, 0x00, 0x03, 0x00, 0x1a, 0x00, 0x3c, 0x00, 0x57,
				     0x00, 0x6e, 0x00, 0x83, 0x00, 0x96, 0x00, 0xa7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb5, 0x00, 0xb7, 0x00, 0xec, 0x01, 0x12, 0x01, 0x4f,
				     0x01, 0x7a, 0x01, 0xc0, 0x01, 0xf4, 0x01, 0xf6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb6, 0x02, 0x2a, 0x02, 0x64, 0x02, 0x8e, 0x02, 0xc3,
				     0x02, 0xea, 0x03, 0x18, 0x03, 0x29, 0x03, 0x38);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb7, 0x03, 0x4b, 0x03, 0x60, 0x03, 0x7b, 0x03, 0x9b,
				     0x03, 0xbf, 0x03, 0xd3);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb8, 0x00, 0x03, 0x00, 0x1a, 0x00, 0x3c, 0x00, 0x57,
				     0x00, 0x6e, 0x00, 0x83, 0x00, 0x96, 0x00, 0xa7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x00, 0xb7, 0x00, 0xec, 0x01, 0x12, 0x01, 0x4f,
				     0x01, 0x7a, 0x01, 0xc0, 0x01, 0xf4, 0x01, 0xf6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xba, 0x02, 0x2a, 0x02, 0x64, 0x02, 0x8e, 0x02, 0xc3,
				     0x02, 0xea, 0x03, 0x18, 0x03, 0x29, 0x03, 0x38);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbb, 0x03, 0x4b, 0x03, 0x60, 0x03, 0x7b, 0x03, 0x9b,
				     0x03, 0xbf, 0x03, 0xd3);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x51, 0xff);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0x2c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x55, 0x00);
}

/*
 * Active area, both panels: 720 x 1650 at the 94.5 um pitch of 720-wide HD+ LCDs, 68.04 x 155.93 mm,
 * whose diagonal (170.1 mm) is the phone's specified 6.7 in. Neither the stock LCM record nor a
 * datasheet gives it.
 */
#define F3_PANEL_WIDTH_MM	68
#define F3_PANEL_HEIGHT_MM	156

/*
 * NT36525B, stock timing: H sync / bp / fp 12 / 40 / 60, V 2 / 256 / 10; 60 Hz over 832 x 1918
 * (calculated)
 */
static const struct drm_display_mode nt36525b_mode = {
	.clock = 95746,
	.hdisplay = 720,
	.hsync_start = 720 + 60,
	.hsync_end = 720 + 60 + 12,
	.htotal = 720 + 60 + 12 + 40,
	.vdisplay = 1650,
	.vsync_start = 1650 + 10,
	.vsync_end = 1650 + 10 + 2,
	.vtotal = 1650 + 10 + 2 + 256,
	.width_mm = F3_PANEL_WIDTH_MM,
	.height_mm = F3_PANEL_HEIGHT_MM,
};

static const struct f3_panel_desc nt36525b_desc = {
	.name = "NT36525B",
	.mode = &nt36525b_mode,
	.init = nt36525b_init,
	.reset = nt36525b_reset,
	.id_reg = 0xda,
	.id_val = 0x2b,		/* the stock compare value is 0x2b2b */
};

/* Stock FT8006S power-on / reset (id 24): release 10 ms, reset 20 ms, release, 50 + 10 ms */
static void ft8006s_reset(struct gpio_desc *reset)
{
	gpiod_set_value_cansleep(reset, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(reset, 1);
	msleep(20);
	gpiod_set_value_cansleep(reset, 0);
	msleep(60);
}

/* Stock FT8006S init head (id 26), after the ID read: release 10 ms, reset 10 ms, release, 20 ms */
static void ft8006s_init_reset(struct gpio_desc *reset)
{
	gpiod_set_value_cansleep(reset, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(reset, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(reset, 0);
	msleep(20);
}

/* The FT8006S needs no register init: exit-sleep and display-on only */
static void ft8006s_init(struct mipi_dsi_multi_context *ctx)
{
}

/* Stock FT8006S suspend tail (id 27): after sleep-in, 0x17 / 0x18 = 0x5a, 10 ms */
static void ft8006s_off_tail(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_dcs_write_seq_multi(ctx, 0x17, 0x5a);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x18, 0x5a);
	mipi_dsi_msleep(ctx, 10);
}

/*
 * FT8006S, stock timing: H sync / bp / fp 16 / 50 / 50, V 10 / 110 / 135; 60 Hz over 836 x 1905
 * (calculated)
 */
static const struct drm_display_mode ft8006s_mode = {
	.clock = 95555,
	.hdisplay = 720,
	.hsync_start = 720 + 50,
	.hsync_end = 720 + 50 + 16,
	.htotal = 720 + 50 + 16 + 50,
	.vdisplay = 1650,
	.vsync_start = 1650 + 135,
	.vsync_end = 1650 + 135 + 10,
	.vtotal = 1650 + 135 + 10 + 110,
	.width_mm = F3_PANEL_WIDTH_MM,
	.height_mm = F3_PANEL_HEIGHT_MM,
};

static const struct f3_panel_desc ft8006s_desc = {
	.name = "FT8006S",
	.mode = &ft8006s_mode,
	.init = ft8006s_init,
	.reset = ft8006s_reset,
	.init_reset = ft8006s_init_reset,
	.off_tail = ft8006s_off_tail,
	.id_reg = 0x04,
	.id_val = 0xff,		/* the stock compare value is 0xff00 */
};

/*
 * Check the panel against the stock compare_id register. The expected values are read off the
 * stock records and their byte order is not certain, so a mismatch alone only warns. The init is
 * refused (-ENODEV) only when the other panel identifies itself at its own register: sending one
 * panel's init to the other is never right, and its mode was already given to DRM.
 */
static int f3_panel_check_id(struct f3_panel *p)
{
	bool is_nt = p->desc == &nt36525b_desc;
	const struct f3_panel_desc *other = is_nt ? &ft8006s_desc : &nt36525b_desc;
	struct device *dev = &p->dsi->dev;
	u8 id = 0;
	ssize_t n = mipi_dsi_dcs_read(p->dsi, p->desc->id_reg, &id, 1);

	if (n < 0) {
		dev_warn(dev, "%s: ID read of 0x%02x failed: %zd\n", p->desc->name,
			 p->desc->id_reg, n);
		return 0;
	}
	if (id == p->desc->id_val) {
		dev_info(dev, "%s: ID 0x%02x\n", p->desc->name, id);
		return 0;
	}

	dev_warn(dev, "%s: 0x%02x reads 0x%02x, expected 0x%02x\n", p->desc->name, p->desc->id_reg,
		 id, p->desc->id_val);
	id = 0;
	n = mipi_dsi_dcs_read(p->dsi, other->id_reg, &id, 1);
	if (n >= 0 && id == other->id_val) {
		dev_err(dev, "the %s answers at 0x%02x (0x%02x): this unit needs umidigi,f3-panel-%s\n",
			other->name, other->id_reg, id, is_nt ? "ft8006s" : "nt36525b");
		return -ENODEV;
	}

	return 0;
}

/* vddp, then the positive and negative bias, in order (regulator_bulk_enable() is parallel) */
static int f3_panel_supplies_on(struct f3_panel *p)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(p->supplies); i++) {
		ret = regulator_enable(p->supplies[i].consumer);
		if (ret) {
			while (--i >= 0)
				regulator_disable(p->supplies[i].consumer);
			return ret;
		}
	}

	return 0;
}

static void f3_panel_supplies_off(struct f3_panel *p)
{
	int i;

	for (i = ARRAY_SIZE(p->supplies) - 1; i >= 0; i--)
		regulator_disable(p->supplies[i].consumer);
}

static int f3_panel_prepare(struct drm_panel *panel)
{
	struct f3_panel *p = to_f3(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = p->dsi };
	int ret;

	ret = f3_panel_supplies_on(p);
	if (ret)
		return ret;
	usleep_range(5000, 6000);

	/*
	 * reset is requested GPIOD_ASIS; gpiod_set_value() on a line that is not an output is
	 * refused (-EPERM), so make it one at the level the stock sequence starts from (released).
	 */
	ret = gpiod_direction_output(p->reset, 0);
	if (ret)
		goto err_off;
	p->desc->reset(p->reset);
	ret = f3_panel_check_id(p);
	if (ret)
		goto err_off;

	if (p->desc->init_reset)
		p->desc->init_reset(p->reset);
	p->desc->init(&ctx);
	mipi_dsi_dcs_exit_sleep_mode_multi(&ctx);
	mipi_dsi_msleep(&ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&ctx);
	mipi_dsi_msleep(&ctx, 20);
	ret = ctx.accum_err;
	if (!ret)
		return 0;

err_off:
	gpiod_set_value_cansleep(p->reset, 1);
	f3_panel_supplies_off(p);
	return ret;
}

/* Stock suspend (id 27): display off, 20 ms, sleep in, 120 ms (+ the FT8006S tail), then reset */
static int f3_panel_unprepare(struct drm_panel *panel)
{
	struct f3_panel *p = to_f3(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = p->dsi };

	mipi_dsi_dcs_set_display_off_multi(&ctx);
	mipi_dsi_msleep(&ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&ctx);
	mipi_dsi_msleep(&ctx, 120);
	if (p->desc->off_tail)
		p->desc->off_tail(&ctx);

	gpiod_set_value_cansleep(p->reset, 1);
	f3_panel_supplies_off(p);

	return 0;
}

static int f3_panel_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct f3_panel *p = to_f3(panel);
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, p->desc->mode);
	if (!mode)
		return -ENOMEM;
	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(connector, mode);
	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;

	return 1;
}

static const struct drm_panel_funcs f3_panel_funcs = {
	.prepare = f3_panel_prepare,
	.unprepare = f3_panel_unprepare,
	.get_modes = f3_panel_get_modes,
};

static int f3_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct f3_panel *p;
	int ret;

	p = devm_drm_panel_alloc(dev, struct f3_panel, panel, &f3_panel_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(p))
		return PTR_ERR(p);
	p->dsi = dsi;
	p->desc = of_device_get_match_data(dev);

	p->supplies[0].supply = "vddp";
	p->supplies[1].supply = "avdd";
	p->supplies[2].supply = "avee";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(p->supplies), p->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "supplies\n");

	p->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(p->reset))
		return dev_err_probe(dev, PTR_ERR(p->reset), "reset gpio\n");

	/* stock LCM_DSI_PARAMS: 4 lanes, sync-pulse video, RGB888 */
	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE | MIPI_DSI_MODE_LPM;
	mipi_dsi_set_drvdata(dsi, p);

	p->panel.prepare_prev_first = true;
	ret = drm_panel_of_backlight(&p->panel);
	if (ret)
		return dev_err_probe(dev, ret, "backlight\n");
	drm_panel_add(&p->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&p->panel);
		return dev_err_probe(dev, ret, "DSI attach\n");
	}

	return 0;
}

static void f3_panel_remove(struct mipi_dsi_device *dsi)
{
	struct f3_panel *p = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&p->panel);
}

static const struct of_device_id f3_panel_of_match[] = {
	{ .compatible = "umidigi,f3-panel-nt36525b", .data = &nt36525b_desc },
	{ .compatible = "umidigi,f3-panel-ft8006s", .data = &ft8006s_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, f3_panel_of_match);

static struct mipi_dsi_driver f3_panel_driver = {
	.probe = f3_panel_probe,
	.remove = f3_panel_remove,
	.driver = {
		.name = "panel-umidigi-f3",
		.of_match_table = f3_panel_of_match,
	},
};
module_mipi_dsi_driver(f3_panel_driver);

MODULE_DESCRIPTION("UMIDIGI F3 TDDI panels (NT36525B / FT8006S, 720x1650)");
MODULE_LICENSE("GPL");
