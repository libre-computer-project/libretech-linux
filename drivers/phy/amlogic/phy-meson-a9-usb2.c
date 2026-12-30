// SPDX-License-Identifier: GPL-2.0
/*
 * Amlogic A9 USB 2.0 PHY
 *
 * Register use follows the vendor driver's 480 Mbit/s path. Its private
 * 960 Mbit/s mode is not supported.
 *
 * The ID pin of an OTG port ends in this PHY. If the port is linked to its
 * controller in the device tree, the driver passes the role on to it.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of_graph.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>

/* "ctrl" region */
#define CTRL_R0				0x00
#define  CTRL_R0_HOST			BIT(0)
#define  CTRL_R0_POR			BIT(3)
#define  CTRL_R0_ID_PULLUP		BIT(4)
#define CTRL_R1				0x04
#define  CTRL_R1_PHY_READY		BIT(0)
#define CTRL_R2				0x08
#define  CTRL_R2_ID_EN			GENMASK(5, 4)
#define  CTRL_R2_ID_CURR		BIT(6)
#define  CTRL_R2_ID_IRQ			BIT(7)
#define  CTRL_R2_ID_THRESHOLD		GENMASK(15, 8)
#define CTRL_R34			0x88
#define  CTRL_R34_BVALID		BIT(25)
#define CTRL_R36			0x90
#define  CTRL_R36_PIPE_CLK_MUX		BIT(2)
#define  CTRL_R36_BYPASS_PIPE3		BIT(3)

/* "phy" region */
#define PHY_R3				0x0c
#define  PHY_R3_SQUELCH_TRIM		GENMASK(3, 0)
#define  PHY_R3_DISC_TRIM		GENMASK(6, 4)
#define PHY_R4				0x10
#define  PHY_R4_TERM_TRIM		GENMASK(11, 0)
#define PHY_PLL0			0x40
#define  PHY_PLL0_LOCK_EN		BIT(24)
#define  PHY_PLL0_RSTN			BIT(25)
#define  PHY_PLL0_BIAS_EN		BIT(26)
#define  PHY_PLL0_EN			BIT(27)
#define  PHY_PLL0_LOCKED		BIT(31)
#define PHY_PLL1			0x44
#define  PHY_PLL1_REF_1V8		BIT(22)
#define PHY_R20				0x50
#define  PHY_R20_EDGEDRV_EN		BIT(13)
#define  PHY_R20_EDGEDRV_TRIM		GENMASK(15, 14)
#define PHY_R21				0x54
#define  PHY_R21_ACA_EN			BIT(2)
#define PHY_R24				0x60
#define  PHY_R24_HS_TERM_SEL_EN		BIT(0)
#define  PHY_R24_CHIRPK_EN		BIT(1)

/* "trim" region, one fused word */
#define TRIM_TERM			GENMASK(11, 8)
#define TRIM_VALID			BIT(12)
#define TRIM_TERM_MAX			12
#define TRIM_TERM_DEFAULT		7

/* The ID state reads 0, host, until the detector has settled. */
#define ID_SETTLE_MS		1000

struct meson_a9_usb2_phy {
	struct device *dev;
	void __iomem *ctrl;
	void __iomem *phy;
	void __iomem *trim;
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *rst_phy;
	struct reset_control *rst_comb;
	struct reset_control *rst_apb;
	struct regulator *vbus;
	struct delayed_work id_work;
	int id_irq;
	enum phy_mode mode;
	bool substitute_pipe_clk;
	bool vbus_on;
	bool shutdown;
};

static void meson_a9_usb2_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

static void meson_a9_usb2_apply_mode(struct meson_a9_usb2_phy *priv)
{
	bool host = priv->mode == PHY_MODE_USB_HOST;

	meson_a9_usb2_update(priv->ctrl + CTRL_R34, CTRL_R34_BVALID,
			     host ? 0 : CTRL_R34_BVALID);
	usleep_range(20, 50);
	meson_a9_usb2_update(priv->ctrl + CTRL_R0, CTRL_R0_HOST | CTRL_R0_POR,
			     host ? CTRL_R0_HOST : 0);
}

/* Called with the PHY's mutex held. Without a "vbus" supply it does nothing. */
static int meson_a9_usb2_set_vbus(struct meson_a9_usb2_phy *priv, bool on)
{
	int ret;

	if (priv->shutdown)
		on = false;
	if (!priv->vbus || on == priv->vbus_on)
		return 0;

	ret = on ? regulator_enable(priv->vbus) : regulator_disable(priv->vbus);
	if (ret) {
		dev_err(priv->dev, "cannot switch VBUS %s: %d\n",
			on ? "on" : "off", ret);
		return ret;
	}
	priv->vbus_on = on;

	return 0;
}

static void meson_a9_usb2_id_work(struct work_struct *work)
{
	struct meson_a9_usb2_phy *priv =
		container_of(work, struct meson_a9_usb2_phy, id_work.work);
	enum usb_role role = USB_ROLE_HOST;
	struct usb_role_switch *sw;
	int ret;

	/* The controller registers its role switch after it has set up the PHY. */
	sw = usb_role_switch_get(priv->dev);
	if (IS_ERR_OR_NULL(sw)) {
		if (PTR_ERR(sw) == -EPROBE_DEFER)
			schedule_delayed_work(&priv->id_work,
					      msecs_to_jiffies(ID_SETTLE_MS));
		else
			dev_err(priv->dev, "no role switch: %ld\n", PTR_ERR(sw));
		return;
	}

	if (readl(priv->ctrl + CTRL_R2) & CTRL_R2_ID_CURR)
		role = USB_ROLE_DEVICE;

	ret = usb_role_switch_set_role(sw, role);
	if (ret)
		dev_err(priv->dev, "cannot set role %s: %d\n",
			usb_role_string(role), ret);
	usb_role_switch_put(sw);
}

static irqreturn_t meson_a9_usb2_id_irq(int irq, void *data)
{
	struct meson_a9_usb2_phy *priv = data;

	meson_a9_usb2_update(priv->ctrl + CTRL_R2, CTRL_R2_ID_IRQ, 0);
	schedule_delayed_work(&priv->id_work, 0);

	return IRQ_HANDLED;
}

static void meson_a9_usb2_id_enable(struct meson_a9_usb2_phy *priv)
{
	meson_a9_usb2_update(priv->ctrl + CTRL_R2, CTRL_R2_ID_IRQ,
			     CTRL_R2_ID_EN | CTRL_R2_ID_THRESHOLD);
	meson_a9_usb2_update(priv->ctrl + CTRL_R0, 0, CTRL_R0_ID_PULLUP);
	meson_a9_usb2_update(priv->phy + PHY_R21, PHY_R21_ACA_EN, 0);

	enable_irq(priv->id_irq);
	schedule_delayed_work(&priv->id_work, msecs_to_jiffies(ID_SETTLE_MS));
}

static void meson_a9_usb2_calibrate(struct meson_a9_usb2_phy *priv)
{
	u32 fuse = readl(priv->trim);
	u32 term = TRIM_TERM_DEFAULT;

	if (fuse & TRIM_VALID)
		term = min_t(u32, FIELD_GET(TRIM_TERM, fuse), TRIM_TERM_MAX);

	/* The termination trim is a thermometer code. */
	meson_a9_usb2_update(priv->phy + PHY_R4, PHY_R4_TERM_TRIM,
			     BIT(term) - 1);
	meson_a9_usb2_update(priv->phy + PHY_R3,
			     PHY_R3_DISC_TRIM | PHY_R3_SQUELCH_TRIM,
			     FIELD_PREP(PHY_R3_DISC_TRIM, 6) |
			     FIELD_PREP(PHY_R3_SQUELCH_TRIM, 6));
	meson_a9_usb2_update(priv->phy + PHY_R24, 0,
			     PHY_R24_HS_TERM_SEL_EN | PHY_R24_CHIRPK_EN);
	meson_a9_usb2_update(priv->phy + PHY_R20, PHY_R20_EDGEDRV_TRIM,
			     FIELD_PREP(PHY_R20_EDGEDRV_TRIM, 1) |
			     PHY_R20_EDGEDRV_EN);
}

static int meson_a9_usb2_pll_enable(struct meson_a9_usb2_phy *priv)
{
	static const u32 steps[] = {
		PHY_PLL0_EN, PHY_PLL0_BIAS_EN, PHY_PLL0_RSTN, PHY_PLL0_LOCK_EN,
	};
	void __iomem *pll = priv->phy + PHY_PLL0;
	unsigned int i;
	u32 val;

	/* Reference from the 1.8 V supply: less jitter than the core supply. */
	meson_a9_usb2_update(priv->phy + PHY_PLL1, 0, PHY_PLL1_REF_1V8);

	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		meson_a9_usb2_update(pll, 0, steps[i]);
		usleep_range(20, 50);
	}

	return readl_poll_timeout(pll, val, val & PHY_PLL0_LOCKED, 20, 10000);
}

static int meson_a9_usb2_init(struct phy *phy)
{
	struct meson_a9_usb2_phy *priv = phy_get_drvdata(phy);
	u32 val;
	int ret;

	ret = clk_bulk_prepare_enable(priv->num_clks, priv->clks);
	if (ret)
		return ret;

	ret = reset_control_assert(priv->rst_phy);
	if (ret)
		goto err_clk;
	usleep_range(50, 100);

	ret = reset_control_assert(priv->rst_apb);
	if (ret)
		goto err_clk;
	usleep_range(50, 100);
	ret = reset_control_deassert(priv->rst_apb);
	if (ret)
		goto err_clk;
	usleep_range(50, 100);

	/* This clears the "ctrl" registers, so the mode is written after it. */
	ret = reset_control_assert(priv->rst_comb);
	if (ret)
		goto err_clk;
	usleep_range(50, 100);
	ret = reset_control_deassert(priv->rst_comb);
	if (ret)
		goto err_clk;

	meson_a9_usb2_apply_mode(priv);
	meson_a9_usb2_calibrate(priv);

	ret = reset_control_deassert(priv->rst_phy);
	if (ret)
		goto err_clk;
	usleep_range(50, 100);

	/* A USB 3.0 controller needs a PIPE clock even at USB 2.0 speed. */
	if (priv->substitute_pipe_clk) {
		meson_a9_usb2_update(priv->ctrl + CTRL_R36, 0,
				     CTRL_R36_PIPE_CLK_MUX |
				     CTRL_R36_BYPASS_PIPE3);
		usleep_range(50, 100);
	}

	ret = readl_poll_timeout(priv->ctrl + CTRL_R1, val,
				 val & CTRL_R1_PHY_READY, 5, 5000);
	if (ret) {
		dev_err(priv->dev, "PHY not ready, r1 %#010x\n", val);
		goto err_reset;
	}

	ret = meson_a9_usb2_pll_enable(priv);
	if (ret) {
		dev_err(priv->dev, "PLL not locked, cntl0 %#010x\n",
			readl(priv->phy + PHY_PLL0));
		goto err_reset;
	}

	/* On resume the port can still be a host. */
	ret = meson_a9_usb2_set_vbus(priv, priv->mode == PHY_MODE_USB_HOST);
	if (ret)
		goto err_reset;

	if (priv->id_irq)
		meson_a9_usb2_id_enable(priv);

	return 0;

err_reset:
	reset_control_assert(priv->rst_phy);
err_clk:
	clk_bulk_disable_unprepare(priv->num_clks, priv->clks);
	return ret;
}

static int meson_a9_usb2_exit(struct phy *phy)
{
	struct meson_a9_usb2_phy *priv = phy_get_drvdata(phy);

	/* The work does not take the PHY's mutex, so waiting for it is safe. */
	if (priv->id_irq) {
		disable_irq(priv->id_irq);
		cancel_delayed_work_sync(&priv->id_work);
	}
	meson_a9_usb2_set_vbus(priv, false);

	reset_control_assert(priv->rst_phy);
	reset_control_assert(priv->rst_apb);
	clk_bulk_disable_unprepare(priv->num_clks, priv->clks);

	return 0;
}

static int meson_a9_usb2_set_mode(struct phy *phy, enum phy_mode mode,
				  int submode)
{
	struct meson_a9_usb2_phy *priv = phy_get_drvdata(phy);

	if (mode != PHY_MODE_USB_HOST && mode != PHY_MODE_USB_DEVICE)
		return -EINVAL;

	priv->mode = mode;
	/* Before init the clocks are off; init applies the stored mode. */
	if (!phy->init_count)
		return 0;

	if (mode == PHY_MODE_USB_DEVICE)
		meson_a9_usb2_set_vbus(priv, false);
	meson_a9_usb2_apply_mode(priv);

	return meson_a9_usb2_set_vbus(priv, mode == PHY_MODE_USB_HOST);
}

static const struct phy_ops meson_a9_usb2_ops = {
	.init		= meson_a9_usb2_init,
	.exit		= meson_a9_usb2_exit,
	.set_mode	= meson_a9_usb2_set_mode,
	.owner		= THIS_MODULE,
};

static int meson_a9_usb2_id_probe(struct platform_device *pdev,
				  struct meson_a9_usb2_phy *priv)
{
	struct device *dev = &pdev->dev;
	int irq, ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_delayed_work_autocancel(dev, &priv->id_work,
					   meson_a9_usb2_id_work);
	if (ret)
		return ret;

	/* The registers are only clocked between init and exit. */
	ret = devm_request_irq(dev, irq, meson_a9_usb2_id_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), priv);
	if (ret)
		return dev_err_probe(dev, ret, "no ID interrupt\n");

	/* A device until the ID pin says otherwise, so that VBUS stays off. */
	priv->mode = PHY_MODE_USB_DEVICE;
	priv->id_irq = irq;

	return 0;
}

static int meson_a9_usb2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct meson_a9_usb2_phy *priv;
	struct phy_provider *provider;
	struct resource *res;
	struct phy *phy;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->mode = PHY_MODE_USB_HOST;

	priv->ctrl = devm_platform_ioremap_resource_byname(pdev, "ctrl");
	if (IS_ERR(priv->ctrl))
		return PTR_ERR(priv->ctrl);

	priv->phy = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(priv->phy))
		return PTR_ERR(priv->phy);

	/* Several PHYs read this word, so it is mapped but not claimed. */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "trim");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no trim region\n");
	priv->trim = devm_ioremap(dev, res->start, resource_size(res));
	if (!priv->trim)
		return -ENOMEM;

	priv->num_clks = devm_clk_bulk_get_all(dev, &priv->clks);
	if (priv->num_clks < 0)
		return dev_err_probe(dev, priv->num_clks, "no clocks\n");
	priv->substitute_pipe_clk =
		device_property_match_string(dev, "clock-names", "usb_250m") >= 0;

	priv->rst_phy = devm_reset_control_get_exclusive(dev, "phy");
	if (IS_ERR(priv->rst_phy))
		return dev_err_probe(dev, PTR_ERR(priv->rst_phy), "no phy reset\n");

	priv->rst_comb = devm_reset_control_get_exclusive(dev, "comb");
	if (IS_ERR(priv->rst_comb))
		return dev_err_probe(dev, PTR_ERR(priv->rst_comb), "no comb reset\n");

	priv->rst_apb = devm_reset_control_get_exclusive(dev, "apb");
	if (IS_ERR(priv->rst_apb))
		return dev_err_probe(dev, PTR_ERR(priv->rst_apb), "no apb reset\n");

	priv->vbus = devm_regulator_get_optional(dev, "vbus");
	if (IS_ERR(priv->vbus)) {
		if (PTR_ERR(priv->vbus) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(priv->vbus),
					     "no vbus supply\n");
		priv->vbus = NULL;
	}

	if (of_graph_is_present(dev->of_node)) {
		ret = meson_a9_usb2_id_probe(pdev, priv);
		if (ret)
			return ret;
	}

	phy = devm_phy_create(dev, NULL, &meson_a9_usb2_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "no PHY\n");

	phy_set_drvdata(phy, priv);
	platform_set_drvdata(pdev, phy);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

/* The boot ROM may use this port as a device: do not leave VBUS on for it. */
static void meson_a9_usb2_shutdown(struct platform_device *pdev)
{
	struct phy *phy = platform_get_drvdata(pdev);
	struct meson_a9_usb2_phy *priv = phy_get_drvdata(phy);

	mutex_lock(&phy->mutex);
	priv->shutdown = true;
	meson_a9_usb2_set_vbus(priv, false);
	mutex_unlock(&phy->mutex);
}

static const struct of_device_id meson_a9_usb2_of_match[] = {
	{ .compatible = "amlogic,a9-usb2-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, meson_a9_usb2_of_match);

static struct platform_driver meson_a9_usb2_driver = {
	.probe = meson_a9_usb2_probe,
	.shutdown = meson_a9_usb2_shutdown,
	.driver = {
		.name = "phy-meson-a9-usb2",
		.of_match_table = meson_a9_usb2_of_match,
	},
};
module_platform_driver(meson_a9_usb2_driver);

MODULE_DESCRIPTION("Amlogic A9 USB 2.0 PHY driver");
MODULE_LICENSE("GPL");
