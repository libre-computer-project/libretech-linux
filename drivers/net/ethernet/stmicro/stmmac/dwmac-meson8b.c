// SPDX-License-Identifier: GPL-2.0-only
/*
 * Amlogic Meson8b, Meson8m2 and GXBB DWMAC glue layer
 *
 * Copyright (C) 2016 Martin Blumenstingl <martin.blumenstingl@googlemail.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/ethtool.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_net.h>
#include <linux/mfd/syscon.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/stmmac.h>

#include "stmmac.h"
#include "dwmac_dma.h"
#include "stmmac_platform.h"

#define PRG_ETH0			0x0

#define PRG_ETH0_RGMII_MODE		BIT(0)

#define PRG_ETH0_EXT_PHY_MODE_MASK	GENMASK(2, 0)

/* mux to choose between fclk_div2 (bit unset) and mpll2 (bit set) */
#define PRG_ETH0_CLK_M250_SEL_MASK	GENMASK(4, 4)

/* TX clock delay in ns = "8ns / 4 * tx_dly_val" (where 8ns are exactly one
 * cycle of the 125MHz RGMII TX clock):
 * 0ns = 0x0, 2ns = 0x1, 4ns = 0x2, 6ns = 0x3
 */
#define PRG_ETH0_TXDLY_MASK		GENMASK(6, 5)

/* divider for the result of m250_sel, 2 to 7 */
#define PRG_ETH0_CLK_M250_DIV_MASK	GENMASK(9, 7)

#define PRG_ETH0_RGMII_TX_CLK_EN	BIT(10)

#define PRG_ETH0_INVERTED_RMII_CLK	BIT(11)
#define PRG_ETH0_TX_AND_PHY_REF_CLK	BIT(12)

/* Bypass (= 0, the signal from the GPIO input directly connects to the
 * internal sampling) or enable (= 1) the internal logic for RXEN and RXD[3:0]
 * timing tuning.
 */
#define PRG_ETH0_ADJ_ENABLE		BIT(13)
/* Controls whether the RXEN and RXD[3:0] signals should be aligned with the
 * input RX rising/falling edge and sent to the Ethernet internals. This sets
 * the automatically delay and skew automatically (internally).
 */
#define PRG_ETH0_ADJ_SETUP		BIT(14)
/* An internal counter based on the "timing-adjustment" clock. The counter is
 * cleared on both, the falling and rising edge of the RX_CLK. This selects the
 * delay (= the counter value) when to start sampling RXEN and RXD[3:0].
 */
#define PRG_ETH0_ADJ_DELAY		GENMASK(19, 15)
/* Adjusts the skew between each bit of RXEN and RXD[3:0]. If a signal has a
 * large input delay, the bit for that signal (RXEN = bit 0, RXD[3] = bit 1,
 * ...) can be configured to be 1 to compensate for a delay of about 1ns.
 */
#define PRG_ETH0_ADJ_SKEW		GENMASK(24, 20)

#define PRG_ETH1			0x4

/* Defined for adding a delay to the input RX_CLK for better timing.
 * Each step is 200ps. These bits are used with external RGMII PHYs
 * because RGMII RX only has the small window. cfg_rxclk_dly can
 * adjust the window between RX_CLK and RX_DATA and improve the stability
 * of "rx data valid".
 */
#define PRG_ETH1_CFG_RXCLK_DLY		GENMASK(19, 16)

struct meson8b_dwmac;

struct meson8b_dwmac_data {
	int (*set_phy_mode)(struct meson8b_dwmac *dwmac);
	bool has_prg_eth1_rgmii_rx_delay;
};

struct meson8b_dwmac {
	struct device			*dev;
	void __iomem			*regs;

	const struct meson8b_dwmac_data	*data;
	phy_interface_t			phy_mode;
	u32				tx_clk_div;
	u32				tx_delay_ns;
	u32				rx_delay_ps;
	struct clk			*timing_adj_clk;
	bool				timing_adj_on;
	struct phy			*serdes_phy;
};

static void meson8b_dwmac_mask_bits(struct meson8b_dwmac *dwmac, u32 reg,
				    u32 mask, u32 value)
{
	u32 old, data;

	old = readl(dwmac->regs + reg);
	data = (old & ~mask) | (value & mask);

	if (data != old)
		writel(data, dwmac->regs + reg);
}

static int meson8b_set_phy_mode(struct meson8b_dwmac *dwmac)
{
	switch (dwmac->phy_mode) {
	case PHY_INTERFACE_MODE_RGMII:
	case PHY_INTERFACE_MODE_RGMII_RXID:
	case PHY_INTERFACE_MODE_RGMII_ID:
	case PHY_INTERFACE_MODE_RGMII_TXID:
		/* enable RGMII mode */
		meson8b_dwmac_mask_bits(dwmac, PRG_ETH0,
					PRG_ETH0_RGMII_MODE,
					PRG_ETH0_RGMII_MODE);
		break;
	case PHY_INTERFACE_MODE_RMII:
		/* disable RGMII mode -> enables RMII mode */
		meson8b_dwmac_mask_bits(dwmac, PRG_ETH0,
					PRG_ETH0_RGMII_MODE, 0);
		break;
	default:
		dev_err(dwmac->dev, "fail to set phy-mode %s\n",
			phy_modes(dwmac->phy_mode));
		return -EINVAL;
	}

	return 0;
}

static bool meson8b_dwmac_mode_is_serdes(phy_interface_t interface)
{
	return interface == PHY_INTERFACE_MODE_SGMII ||
	       interface == PHY_INTERFACE_MODE_2500BASEX;
}

/* The A9 datasheet gives the same clock settings for the SerDes modes. */
static bool meson8b_dwmac_needs_tx_clk(struct meson8b_dwmac *dwmac)
{
	return phy_interface_mode_is_rgmii(dwmac->phy_mode) ||
	       meson8b_dwmac_mode_is_serdes(dwmac->phy_mode);
}

static int meson_axg_set_phy_mode(struct meson8b_dwmac *dwmac)
{
	int phy_intf_sel;

	if (meson8b_dwmac_mode_is_serdes(dwmac->phy_mode))
		phy_intf_sel = PHY_INTF_SEL_SGMII;
	else
		phy_intf_sel = stmmac_get_phy_intf_sel(dwmac->phy_mode);

	if (phy_intf_sel != PHY_INTF_SEL_RGMII &&
	    phy_intf_sel != PHY_INTF_SEL_SGMII &&
	    phy_intf_sel != PHY_INTF_SEL_RMII) {
		dev_err(dwmac->dev, "fail to set phy-mode %s\n",
			phy_modes(dwmac->phy_mode));
		return phy_intf_sel < 0 ? phy_intf_sel : -EINVAL;
	}

	meson8b_dwmac_mask_bits(dwmac, PRG_ETH0, PRG_ETH0_EXT_PHY_MODE_MASK,
				FIELD_PREP(PRG_ETH0_EXT_PHY_MODE_MASK,
					   phy_intf_sel));

	return 0;
}

static void meson8b_clk_disable_unprepare(void *data)
{
	clk_disable_unprepare(data);
}

static int meson8b_devm_clk_prepare_enable(struct meson8b_dwmac *dwmac,
					   struct clk *clk)
{
	int ret;

	ret = clk_prepare_enable(clk);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dwmac->dev,
					meson8b_clk_disable_unprepare, clk);
}

/*
 * The mux, divider and gate of the transmit clock are in PRG_ETH0. They are not
 * registered as clocks: the register can be in a power domain that is off while
 * the interface is down. The clock core would then read it, which is an abort
 * on the A9, and would not write it again after the domain lost its contents.
 *
 * So pick the parent rate and the divider once, and let meson8b_init_prg_eth()
 * write them. A fixed divider by 2 follows, hence 250MHz for a clock of 125MHz.
 */
static int meson8b_init_rgmii_tx_clk(struct meson8b_dwmac *dwmac)
{
	const unsigned long rate = 250 * 1000 * 1000;
	unsigned long parent_rate, diff, best_diff = ULONG_MAX, best_rate = 0;
	struct clk *clk;
	long rounded;
	u32 div;
	int ret;

	if (!meson8b_dwmac_needs_tx_clk(dwmac))
		return 0;

	clk = devm_clk_get(dwmac->dev, "clkin0");
	if (IS_ERR(clk))
		return dev_err_probe(dwmac->dev, PTR_ERR(clk),
				     "failed to get the RGMII TX parent clock\n");

	parent_rate = clk_get_rate(clk);

	for (div = 2; div <= 7; div++) {
		/* no need to touch a parent that fits */
		if (parent_rate == rate * div) {
			dwmac->tx_clk_div = div;
			best_rate = parent_rate;
			break;
		}

		rounded = clk_round_rate(clk, rate * div);
		if (rounded <= 0)
			continue;

		diff = abs_diff(DIV_ROUND_UP((unsigned long)rounded, div), rate);
		if (diff < best_diff) {
			best_diff = diff;
			best_rate = rounded;
			dwmac->tx_clk_div = div;
		}
	}

	if (!best_rate) {
		dev_err(dwmac->dev, "no rate for the RGMII TX clock\n");
		return -EINVAL;
	}

	if (best_rate != parent_rate) {
		ret = clk_set_rate(clk, best_rate);
		if (ret) {
			dev_err(dwmac->dev, "failed to set RGMII TX clock\n");
			return ret;
		}
	}

	ret = meson8b_devm_clk_prepare_enable(dwmac, clk);
	if (ret)
		dev_err(dwmac->dev, "failed to enable the RGMII TX clock\n");

	return ret;
}

static int meson8b_init_rgmii_delays(struct meson8b_dwmac *dwmac)
{
	u32 tx_dly_config, rx_adj_config, cfg_rxclk_dly, delay_config;

	rx_adj_config = 0;
	cfg_rxclk_dly = 0;
	tx_dly_config = FIELD_PREP(PRG_ETH0_TXDLY_MASK,
				   dwmac->tx_delay_ns >> 1);

	if (dwmac->data->has_prg_eth1_rgmii_rx_delay)
		cfg_rxclk_dly = FIELD_PREP(PRG_ETH1_CFG_RXCLK_DLY,
					   dwmac->rx_delay_ps / 200);
	else if (dwmac->rx_delay_ps == 2000)
		rx_adj_config = PRG_ETH0_ADJ_ENABLE | PRG_ETH0_ADJ_SETUP;

	switch (dwmac->phy_mode) {
	case PHY_INTERFACE_MODE_RGMII:
		delay_config = tx_dly_config | rx_adj_config;
		break;
	case PHY_INTERFACE_MODE_RGMII_RXID:
		delay_config = tx_dly_config;
		cfg_rxclk_dly = 0;
		break;
	case PHY_INTERFACE_MODE_RGMII_TXID:
		delay_config = rx_adj_config;
		break;
	case PHY_INTERFACE_MODE_RGMII_ID:
	case PHY_INTERFACE_MODE_RMII:
	case PHY_INTERFACE_MODE_SGMII:
	case PHY_INTERFACE_MODE_2500BASEX:
		delay_config = 0;
		cfg_rxclk_dly = 0;
		break;
	default:
		dev_err(dwmac->dev, "unsupported phy-mode %s\n",
			phy_modes(dwmac->phy_mode));
		return -EINVAL;
	}

	if (delay_config & PRG_ETH0_ADJ_ENABLE && !dwmac->timing_adj_on) {
		int ret;

		if (!dwmac->timing_adj_clk) {
			dev_err(dwmac->dev,
				"The timing-adjustment clock is mandatory for the RX delay re-timing\n");
			return -EINVAL;
		}

		/* The timing adjustment logic is driven by a separate clock */
		ret = meson8b_devm_clk_prepare_enable(dwmac,
						      dwmac->timing_adj_clk);
		if (ret) {
			dev_err(dwmac->dev,
				"Failed to enable the timing-adjustment clock\n");
			return ret;
		}
		dwmac->timing_adj_on = true;
	}

	meson8b_dwmac_mask_bits(dwmac, PRG_ETH0, PRG_ETH0_TXDLY_MASK |
				PRG_ETH0_ADJ_ENABLE | PRG_ETH0_ADJ_SETUP |
				PRG_ETH0_ADJ_DELAY | PRG_ETH0_ADJ_SKEW,
				delay_config);

	meson8b_dwmac_mask_bits(dwmac, PRG_ETH1, PRG_ETH1_CFG_RXCLK_DLY,
				cfg_rxclk_dly);

	return 0;
}

static void meson8b_init_prg_eth(struct meson8b_dwmac *dwmac)
{
	if (meson8b_dwmac_needs_tx_clk(dwmac)) {
		/* The inversion is only relevant for RMII mode -> disable.
		 *
		 * Configure the 125MHz RGMII TX clock, the IP block changes
		 * the output automatically (= without us having to configure
		 * a register) based on the line-speed (125MHz for Gbit speeds,
		 * 25MHz for 100Mbit/s and 2.5MHz for 10Mbit/s).
		 */
		meson8b_dwmac_mask_bits(dwmac, PRG_ETH0,
					PRG_ETH0_INVERTED_RMII_CLK |
					PRG_ETH0_CLK_M250_SEL_MASK |
					PRG_ETH0_CLK_M250_DIV_MASK,
					FIELD_PREP(PRG_ETH0_CLK_M250_DIV_MASK,
						   dwmac->tx_clk_div));
		meson8b_dwmac_mask_bits(dwmac, PRG_ETH0,
					PRG_ETH0_RGMII_TX_CLK_EN,
					PRG_ETH0_RGMII_TX_CLK_EN);
	} else {
		/* invert internal clk_rmii_i to generate 25/2.5 tx_rx_clk */
		meson8b_dwmac_mask_bits(dwmac, PRG_ETH0,
					PRG_ETH0_INVERTED_RMII_CLK,
					PRG_ETH0_INVERTED_RMII_CLK);
	}

	/* enable TX_CLK and PHY_REF_CLK generator */
	meson8b_dwmac_mask_bits(dwmac, PRG_ETH0, PRG_ETH0_TX_AND_PHY_REF_CLK,
				PRG_ETH0_TX_AND_PHY_REF_CLK);
}

/* Write all that this driver sets in the glue registers */
static int meson8b_dwmac_init_glue(struct meson8b_dwmac *dwmac)
{
	int ret;

	ret = meson8b_init_rgmii_delays(dwmac);
	if (ret)
		return ret;

	ret = dwmac->data->set_phy_mode(dwmac);
	if (ret)
		return ret;

	meson8b_init_prg_eth(dwmac);

	return 0;
}

/*
 * Called at each runtime resume, with the power domain and the bus clocks on.
 * The glue registers have lost their contents if the domain was off.
 */
static int meson8b_dwmac_clks_config(void *priv, bool enabled)
{
	return enabled ? meson8b_dwmac_init_glue(priv) : 0;
}

/*
 * meson8b_dwmac_fix_reset - DMA reset with PRG_ETH0 re-initialization
 *
 * U-Boot may leave the MAC DMA and PRG_ETH0 glue registers in a dirty state
 * (pending TX descriptors, wrong clock/PHY mode bits). The standard DMA soft
 * reset only clears the MAC/DMA core but not the Amlogic-specific PRG_ETH0
 * register, which controls PHY mode, TX clock, and reference clock enables.
 *
 * Without this, a corrupted PRG_ETH0 persists through every reset for TX timeout
 * recovery, which does not suspend the device, causing an infinite TX timeout
 * loop.
 *
 * This callback is invoked by stmmac_reset() on every DMA init -- both the
 * initial dev_open and any subsequent TX timeout reset. It re-writes the
 * meson-specific glue registers to a known-good state before issuing the
 * standard DMA soft reset.
 */
static int meson8b_dwmac_fix_reset(struct stmmac_priv *priv)
{
	struct meson8b_dwmac *dwmac = priv->plat->bsp_priv;
	void __iomem *ioaddr = priv->ioaddr;
	u32 value;
	int ret;

	/* Re-initialize the Amlogic-specific PHY mode and clock registers */
	ret = meson8b_dwmac_init_glue(dwmac);
	if (ret)
		return ret;

	/* Standard DMA soft reset */
	value = readl(ioaddr + DMA_BUS_MODE);
	value |= DMA_BUS_MODE_SFT_RESET;
	writel(value, ioaddr + DMA_BUS_MODE);

	return readl_poll_timeout(ioaddr + DMA_BUS_MODE, value,
				  !(value & DMA_BUS_MODE_SFT_RESET),
				  10000, 200000);
}

static int meson8b_dwmac_serdes_powerup(struct net_device *ndev, void *bsp_priv)
{
	struct meson8b_dwmac *dwmac = bsp_priv;
	int ret;

	ret = phy_init(dwmac->serdes_phy);
	if (ret)
		return ret;

	ret = phy_power_on(dwmac->serdes_phy);
	if (ret)
		phy_exit(dwmac->serdes_phy);

	return ret;
}

static void meson8b_dwmac_serdes_powerdown(struct net_device *ndev,
					   void *bsp_priv)
{
	struct meson8b_dwmac *dwmac = bsp_priv;

	phy_power_off(dwmac->serdes_phy);
	phy_exit(dwmac->serdes_phy);
}

static void meson8b_dwmac_serdes_interfaces(struct stmmac_priv *priv,
					    void *bsp_priv,
					    unsigned long *interfaces)
{
	__set_bit(PHY_INTERFACE_MODE_SGMII, interfaces);
	__set_bit(PHY_INTERFACE_MODE_2500BASEX, interfaces);
}

static void meson8b_dwmac_serdes_fix_mac_speed(void *bsp_priv,
					       phy_interface_t interface,
					       int speed, unsigned int mode)
{
	struct meson8b_dwmac *dwmac = bsp_priv;
	struct stmmac_priv *priv = netdev_priv(dev_get_drvdata(dwmac->dev));

	/*
	 * Without in-band signalling the PCS has to take the speed from the
	 * MAC configuration register instead of from its negotiation.
	 */
	if (!phylink_autoneg_inband(mode))
		stmmac_pcs_ctrl_ane(priv, false, true);
}

/*
 * The SerDes makes the transmit clock of the MAC and reads the speed from the
 * MAC configuration register. stmmac calls this after it wrote that register
 * and before it enables the MAC, which is when the SerDes has to lock again.
 */
static int meson8b_dwmac_serdes_set_clk_tx_rate(void *bsp_priv,
						struct clk *clk_tx_i,
						phy_interface_t interface,
						int speed)
{
	struct meson8b_dwmac *dwmac = bsp_priv;
	int ret;

	ret = phy_set_mode_ext(dwmac->serdes_phy, PHY_MODE_ETHERNET, interface);
	if (ret)
		return ret;

	return phy_set_speed(dwmac->serdes_phy, speed);
}

static int meson8b_dwmac_serdes_setup(struct meson8b_dwmac *dwmac,
				      struct plat_stmmacenet_data *plat_dat)
{
	if (!meson8b_dwmac_mode_is_serdes(dwmac->phy_mode))
		return 0;

	dwmac->serdes_phy = devm_phy_get(dwmac->dev, "serdes");
	if (IS_ERR(dwmac->serdes_phy))
		return dev_err_probe(dwmac->dev, PTR_ERR(dwmac->serdes_phy),
				     "%s needs a SerDes\n",
				     phy_modes(dwmac->phy_mode));

	plat_dat->flags |= STMMAC_FLAG_SERDES_SUPPORTS_2500M;
	plat_dat->get_interfaces = meson8b_dwmac_serdes_interfaces;
	plat_dat->serdes_powerup = meson8b_dwmac_serdes_powerup;
	plat_dat->serdes_powerdown = meson8b_dwmac_serdes_powerdown;
	plat_dat->fix_mac_speed = meson8b_dwmac_serdes_fix_mac_speed;
	plat_dat->set_clk_tx_rate = meson8b_dwmac_serdes_set_clk_tx_rate;

	return 0;
}

static int meson8b_dwmac_probe(struct platform_device *pdev)
{
	struct plat_stmmacenet_data *plat_dat;
	struct stmmac_resources stmmac_res;
	struct meson8b_dwmac *dwmac;
	int ret;

	ret = stmmac_get_platform_resources(pdev, &stmmac_res);
	if (ret)
		return ret;

	plat_dat = devm_stmmac_probe_config_dt(pdev, stmmac_res.mac);
	if (IS_ERR(plat_dat))
		return PTR_ERR(plat_dat);

	/*
	 * Which WoL engine a board uses is a board fact: the MAC PMT block
	 * and the PHY's magic-packet detector are independent engines with
	 * independent wake IRQs (GIC SPI 8 vs GPIOZ_14 on gpio_intc), so the
	 * choice is a DT property, not a compiled-in pin. Mirrors
	 * dwmac-mediatek.c's "mediatek,mac-wol" shape: "amlogic,mac-wol" on
	 * the eth node selects the MAC engine; absent = today's behaviour
	 * byte for byte (PHY WoL, no board changes unless it opts in).
	 */
	if (of_property_read_bool(pdev->dev.of_node, "amlogic,mac-wol"))
		plat_dat->flags &= ~STMMAC_FLAG_USE_PHY_WOL;
	else
		plat_dat->flags |= STMMAC_FLAG_USE_PHY_WOL;

	dwmac = devm_kzalloc_obj(&pdev->dev, *dwmac);
	if (!dwmac)
		return -ENOMEM;

	dwmac->data = (const struct meson8b_dwmac_data *)
		of_device_get_match_data(&pdev->dev);
	if (!dwmac->data)
		return -EINVAL;
	dwmac->regs = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(dwmac->regs))
		return PTR_ERR(dwmac->regs);

	dwmac->dev = &pdev->dev;
	dwmac->phy_mode = plat_dat->phy_interface;

	ret = meson8b_dwmac_serdes_setup(dwmac, plat_dat);
	if (ret)
		return ret;

	/* use 2ns as fallback since this value was previously hardcoded */
	if (of_property_read_u32(pdev->dev.of_node, "amlogic,tx-delay-ns",
				 &dwmac->tx_delay_ns))
		dwmac->tx_delay_ns = 2;

	/* RX delay defaults to 0ps since this is what many boards use */
	if (of_property_read_u32(pdev->dev.of_node, "rx-internal-delay-ps",
				 &dwmac->rx_delay_ps)) {
		if (!of_property_read_u32(pdev->dev.of_node,
					  "amlogic,rx-delay-ns",
					  &dwmac->rx_delay_ps))
			/* convert ns to ps */
			dwmac->rx_delay_ps *= 1000;
	}

	if (dwmac->data->has_prg_eth1_rgmii_rx_delay) {
		if (dwmac->rx_delay_ps > 3000 || dwmac->rx_delay_ps % 200) {
			dev_err(dwmac->dev,
				"The RGMII RX delay range is 0..3000ps in 200ps steps");
			return -EINVAL;
		}
	} else {
		if (dwmac->rx_delay_ps != 0 && dwmac->rx_delay_ps != 2000) {
			dev_err(dwmac->dev,
				"The only allowed RGMII RX delays values are: 0ps, 2000ps");
			return -EINVAL;
		}
	}

	dwmac->timing_adj_clk = devm_clk_get_optional(dwmac->dev,
						      "timing-adjustment");
	if (IS_ERR(dwmac->timing_adj_clk))
		return PTR_ERR(dwmac->timing_adj_clk);

	ret = meson8b_init_rgmii_tx_clk(dwmac);
	if (ret)
		return ret;

	ret = meson8b_dwmac_init_glue(dwmac);
	if (ret)
		return ret;

	plat_dat->bsp_priv = dwmac;
	plat_dat->clks_config = meson8b_dwmac_clks_config;
	plat_dat->fix_soc_reset = meson8b_dwmac_fix_reset;

	/*
	 * SM1 (S905D3): interrupt 50 us after a received packet instead of
	 * the core's 246, and hold the interrupt off for 100 us while packets
	 * keep coming.  Measured on the S905D3 at 1 Gbit/s: round trip 459 to
	 * 237 us, receive CPU at line rate 23.6% to 19.3%, about 3 points more
	 * at 100 and 400 Mbit/s.  G12B (A311D) the same, measured twice at
	 * 1 Gbit/s: round trip 1520 to 1269 us, receive CPU at line rate
	 * 15.8% to 11.4%, 1 to 2.5 points more at 100 and 400 Mbit/s.  GXL
	 * S905X the same, measured twice at 100 Mbit/s: round trip 1616 to
	 * about 1398 us, receive CPU at line rate 23.6% to 13.6%, about 6.5
	 * points more at 50 Mbit/s and up to 1.2 at 10.  GXL S805X the same,
	 * measured twice at 100 Mbit/s: round trip about 700 to 506 us,
	 * receive CPU at line rate 21.4% to about 17%, about 1.3 points more
	 * at 10 Mbit/s and no more at 50.  The other SoCs on this glue (S905D
	 * included) keep the defaults until they are measured.  ethtool -C
	 * and the sysfs napi_defer_hard_irqs / gro_flush_timeout still
	 * override.
	 */
	if (of_machine_is_compatible("amlogic,sm1") ||
	    of_machine_is_compatible("amlogic,g12b") ||
	    of_machine_is_compatible("amlogic,s905x") ||
	    of_machine_is_compatible("amlogic,s805x")) {
		plat_dat->rx_riwt_usec = 50;
		plat_dat->sw_irq_defer = 1;
		plat_dat->sw_irq_flush_ns = 100 * NSEC_PER_USEC;
	}

	/*
	 * G12B (A311D): DMA bursts of 32 beats (x8) each way instead of the
	 * core's 8.  At 8 the transmit DMA loses the bus to receive, and the
	 * A311D sends about 840 Mbit/s both ways at once at 1 Gbit/s against
	 * two different peers; at 32 it sends 896 and receives 937, one way
	 * at a time and the round trip unchanged.  A longer receive burst does
	 * most of it; a burst of 4 starves receive.
	 *
	 * SM1 (S905D3): bursts of 16.  Both ways at once the median send rose
	 * from 729 and 759 Mbit/s to 774 and 805 in two runs, and receive from
	 * about 904 to 917, with nothing measured worse in both; 32 beat the
	 * default's best round in one run only.
	 *
	 * The other SoCs on this glue keep the default until they are
	 * measured, and a device tree's snps,pbl / snps,txpbl / snps,rxpbl
	 * still wins.
	 */
	if (!of_property_present(pdev->dev.of_node, "snps,pbl") &&
	    !plat_dat->dma_cfg->txpbl && !plat_dat->dma_cfg->rxpbl) {
		if (of_machine_is_compatible("amlogic,g12b"))
			plat_dat->dma_cfg->pbl = 32;
		else if (of_machine_is_compatible("amlogic,sm1"))
			plat_dat->dma_cfg->pbl = 16;
	}

	return stmmac_dvr_probe(&pdev->dev, plat_dat, &stmmac_res);
}

static const struct meson8b_dwmac_data meson8b_dwmac_data = {
	.set_phy_mode = meson8b_set_phy_mode,
	.has_prg_eth1_rgmii_rx_delay = false,
};

static const struct meson8b_dwmac_data meson_axg_dwmac_data = {
	.set_phy_mode = meson_axg_set_phy_mode,
	.has_prg_eth1_rgmii_rx_delay = false,
};

static const struct meson8b_dwmac_data meson_g12a_dwmac_data = {
	.set_phy_mode = meson_axg_set_phy_mode,
	.has_prg_eth1_rgmii_rx_delay = true,
};

static const struct of_device_id meson8b_dwmac_match[] = {
	{
		.compatible = "amlogic,meson8b-dwmac",
		.data = &meson8b_dwmac_data,
	},
	{
		.compatible = "amlogic,meson8m2-dwmac",
		.data = &meson8b_dwmac_data,
	},
	{
		.compatible = "amlogic,meson-gxbb-dwmac",
		.data = &meson8b_dwmac_data,
	},
	{
		.compatible = "amlogic,meson-axg-dwmac",
		.data = &meson_axg_dwmac_data,
	},
	{
		.compatible = "amlogic,meson-g12a-dwmac",
		.data = &meson_g12a_dwmac_data,
	},
	{ }
};
MODULE_DEVICE_TABLE(of, meson8b_dwmac_match);

static struct platform_driver meson8b_dwmac_driver = {
	.probe  = meson8b_dwmac_probe,
	.remove = stmmac_pltfr_remove,
	.driver = {
		.name           = "meson8b-dwmac",
		.pm		= &stmmac_pltfr_pm_ops,
		.of_match_table = meson8b_dwmac_match,
	},
};
module_platform_driver(meson8b_dwmac_driver);

MODULE_AUTHOR("Martin Blumenstingl <martin.blumenstingl@googlemail.com>");
MODULE_DESCRIPTION("Amlogic Meson8b, Meson8m2 and GXBB DWMAC glue layer");
MODULE_LICENSE("GPL v2");
