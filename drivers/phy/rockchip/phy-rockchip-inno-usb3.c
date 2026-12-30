// SPDX-License-Identifier: GPL-2.0-only
/*
 * Rockchip USB 3.0 PHY with Innosilicon IP block driver
 *
 * Copyright (C) 2016 Fuzhou Rockchip Electronics Co., Ltd
 * Ported from Rockchip BSP 5.10 to mainline generic PHY for RK3328.
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/uaccess.h>

#define U3PHY_PORT_NUM		2
#define U3PHY_MAX_CLKS		4
#define BIT_WRITEABLE_SHIFT	16
#define SCHEDULE_DELAY		(60 * HZ)

#define U3PHY_APB_RST		BIT(0)
#define U3PHY_POR_RST		BIT(1)
#define U3PHY_MAC_RST		BIT(2)

struct rockchip_u3phy;
struct rockchip_u3phy_port;

enum rockchip_u3phy_type {
	U3PHY_TYPE_PIPE,
	U3PHY_TYPE_UTMI,
};

enum rockchip_u3phy_pipe_pwr {
	PIPE_PWR_P0	= 0,
	PIPE_PWR_P1	= 1,
	PIPE_PWR_P2	= 2,
	PIPE_PWR_P3	= 3,
	PIPE_PWR_MAX	= 4,
};

enum rockchip_u3phy_rst_req {
	U3_POR_RSTN	= 0,
	U2_POR_RSTN	= 1,
	PIPE_MAC_RSTN	= 2,
	UTMI_MAC_RSTN	= 3,
	PIPE_APB_RSTN	= 4,
	UTMI_APB_RSTN	= 5,
	U3PHY_RESET_MAX	= 6,
};

enum rockchip_u3phy_utmi_state {
	PHY_UTMI_HS_ONLINE	= 0,
	PHY_UTMI_DISCONNECT	= 1,
	PHY_UTMI_CONNECT	= 2,
	PHY_UTMI_FS_LS_ONLINE	= 4,
};

struct u3phy_reg {
	unsigned int	offset;
	unsigned int	bitend;
	unsigned int	bitstart;
	unsigned int	rvalue;
	unsigned int	dvalue;
};

struct rockchip_u3phy_grfcfg {
	struct u3phy_reg	um_suspend;
	struct u3phy_reg	ls_det_en;
	struct u3phy_reg	ls_det_st;
	struct u3phy_reg	um_ls;
	struct u3phy_reg	um_hstdct;
	struct u3phy_reg	u2_only_ctrl;
	struct u3phy_reg	u3_disable;
	struct u3phy_reg	pp_pwr_st;
	struct u3phy_reg	pp_pwr_en[PIPE_PWR_MAX];
};

struct rockchip_u3phy_apbcfg {
	unsigned int	u2_pre_emp;
	unsigned int	u2_pre_emp_sth;
	unsigned int	u2_odt_tuning;
};

struct rockchip_u3phy_cfg {
	unsigned int reg;
	const struct rockchip_u3phy_grfcfg grfcfg;

	int (*phy_pipe_power)(struct rockchip_u3phy *u3phy,
			      struct rockchip_u3phy_port *u3phy_port,
			      bool on);
	int (*phy_tuning)(struct rockchip_u3phy *u3phy,
			  struct rockchip_u3phy_port *u3phy_port,
			  struct device_node *child_np);
};

struct rockchip_u3phy_port {
	struct phy		*phy;
	void __iomem		*base;
	unsigned int		index;
	unsigned char		type;
	bool			suspended;
	bool			refclk_25m_quirk;
	struct mutex		mutex;
	struct delayed_work	um_sm_work;
};

struct rockchip_u3phy {
	struct device *dev;
	struct regmap *u3phy_grf;
	struct regmap *grf;
	int um_ls_irq;
	struct clk *clks[U3PHY_MAX_CLKS];
	struct regulator *vbus;
	struct reset_control *rsts[U3PHY_RESET_MAX];
	struct rockchip_u3phy_apbcfg apbcfg;
	const struct rockchip_u3phy_cfg *cfgs;
	struct rockchip_u3phy_port ports[U3PHY_PORT_NUM];
	struct mutex lock;
	unsigned int active_ports;
	bool vbus_enabled;
};

static inline int param_write(struct regmap *base,
			      const struct u3phy_reg *reg, bool desired)
{
	unsigned int val, mask;
	unsigned int tmp = desired ? reg->dvalue : reg->rvalue;

	mask = GENMASK(reg->bitend, reg->bitstart);
	val = (tmp << reg->bitstart) | (mask << BIT_WRITEABLE_SHIFT);
	return regmap_write(base, reg->offset, val);
}

static inline bool param_exped(struct regmap *base,
			       const struct u3phy_reg *reg,
			       unsigned int value)
{
	unsigned int tmp, orig;
	unsigned int mask = GENMASK(reg->bitend, reg->bitstart);

	if (regmap_read(base, reg->offset, &orig))
		return false;

	tmp = (orig & mask) >> reg->bitstart;
	return tmp == value;
}

static int rockchip_set_vbus_power(struct rockchip_u3phy *u3phy, bool en)
{
	int ret = 0;

	mutex_lock(&u3phy->lock);
	if (en) {
		u3phy->active_ports++;
		if (u3phy->vbus && !u3phy->vbus_enabled) {
			ret = regulator_enable(u3phy->vbus);
			if (ret)
				dev_err(u3phy->dev,
					"Failed to enable VBUS supply\n");
			else
				u3phy->vbus_enabled = true;
		}
	} else {
		if (u3phy->active_ports)
			u3phy->active_ports--;
		if (u3phy->vbus && u3phy->vbus_enabled &&
		    !u3phy->active_ports) {
			ret = regulator_disable(u3phy->vbus);
			if (!ret)
				u3phy->vbus_enabled = false;
		}
	}
	mutex_unlock(&u3phy->lock);

	return ret;
}

static const char *get_rst_name(enum rockchip_u3phy_rst_req rst)
{
	switch (rst) {
	case U2_POR_RSTN:
		return "u3phy-u2-por";
	case U3_POR_RSTN:
		return "u3phy-u3-por";
	case PIPE_MAC_RSTN:
		return "u3phy-pipe-mac";
	case UTMI_MAC_RSTN:
		return "u3phy-utmi-mac";
	case UTMI_APB_RSTN:
		return "u3phy-utmi-apb";
	case PIPE_APB_RSTN:
		return "u3phy-pipe-apb";
	default:
		return "invalid";
	}
}

static void rockchip_u3phy_rst_deassert(struct rockchip_u3phy *u3phy,
					unsigned int flag)
{
	int rst;

	if (flag & U3PHY_APB_RST) {
		for (rst = PIPE_APB_RSTN; rst <= UTMI_APB_RSTN; rst++)
			if (u3phy->rsts[rst])
				reset_control_deassert(u3phy->rsts[rst]);
	}

	if (flag & U3PHY_POR_RST) {
		usleep_range(12, 15);
		for (rst = U3_POR_RSTN; rst <= U2_POR_RSTN; rst++)
			if (u3phy->rsts[rst])
				reset_control_deassert(u3phy->rsts[rst]);
	}

	if (flag & U3PHY_MAC_RST) {
		usleep_range(1200, 1500);
		for (rst = PIPE_MAC_RSTN; rst <= UTMI_MAC_RSTN; rst++)
			if (u3phy->rsts[rst])
				reset_control_deassert(u3phy->rsts[rst]);
	}
}

static void rockchip_u3phy_rst_assert(struct rockchip_u3phy *u3phy)
{
	int rst;

	for (rst = 0; rst < U3PHY_RESET_MAX; rst++)
		if (u3phy->rsts[rst])
			reset_control_assert(u3phy->rsts[rst]);
}

static int rockchip_u3phy_clk_enable(struct rockchip_u3phy *u3phy)
{
	int ret, clk;

	for (clk = 0; clk < U3PHY_MAX_CLKS && u3phy->clks[clk]; clk++) {
		ret = clk_prepare_enable(u3phy->clks[clk]);
		if (ret)
			goto err_disable_clks;
	}
	return 0;

err_disable_clks:
	while (--clk >= 0)
		clk_disable_unprepare(u3phy->clks[clk]);
	return ret;
}

static void rockchip_u3phy_clk_disable(struct rockchip_u3phy *u3phy)
{
	int clk;

	for (clk = U3PHY_MAX_CLKS - 1; clk >= 0; clk--)
		if (u3phy->clks[clk])
			clk_disable_unprepare(u3phy->clks[clk]);
}

static int rockchip_u3phy_power_on_locked(struct rockchip_u3phy *u3phy,
					  struct rockchip_u3phy_port *u3phy_port)
{
	int ret;

	if (!u3phy_port->suspended)
		return 0;

	ret = rockchip_u3phy_clk_enable(u3phy);
	if (ret)
		return ret;

	if (u3phy_port->type == U3PHY_TYPE_UTMI) {
		param_write(u3phy->u3phy_grf,
			    &u3phy->cfgs->grfcfg.um_suspend, false);
	} else {
		if (param_exped(u3phy->u3phy_grf,
				&u3phy->cfgs->grfcfg.pp_pwr_st, PIPE_PWR_P2))
			goto done;

		if (u3phy->cfgs->phy_pipe_power)
			u3phy->cfgs->phy_pipe_power(u3phy, u3phy_port, true);

		param_write(u3phy->u3phy_grf,
			    &u3phy->cfgs->grfcfg.pp_pwr_en[PIPE_PWR_P0], true);
		usleep_range(90, 100);

		param_write(u3phy->u3phy_grf,
			    &u3phy->cfgs->grfcfg.pp_pwr_en[PIPE_PWR_P2], false);
		udelay(3);
	}

done:
	rockchip_set_vbus_power(u3phy, true);
	u3phy_port->suspended = false;
	return 0;
}

static int rockchip_u3phy_power_off_locked(struct rockchip_u3phy *u3phy,
					   struct rockchip_u3phy_port *u3phy_port)
{
	if (u3phy_port->suspended)
		return 0;

	if (u3phy_port->type == U3PHY_TYPE_UTMI) {
		param_write(u3phy->u3phy_grf,
			    &u3phy->cfgs->grfcfg.um_suspend, true);
	} else {
		if (param_exped(u3phy->u3phy_grf,
				&u3phy->cfgs->grfcfg.pp_pwr_st, PIPE_PWR_P3))
			goto done;

		param_write(u3phy->u3phy_grf,
			    &u3phy->cfgs->grfcfg.pp_pwr_en[PIPE_PWR_P0], true);
		udelay(2);

		param_write(u3phy->u3phy_grf,
			    &u3phy->cfgs->grfcfg.pp_pwr_en[PIPE_PWR_P3], true);
		udelay(6);

		if (u3phy->cfgs->phy_pipe_power)
			u3phy->cfgs->phy_pipe_power(u3phy, u3phy_port, false);
	}

done:
	rockchip_u3phy_clk_disable(u3phy);
	u3phy_port->suspended = true;
	rockchip_set_vbus_power(u3phy, false);
	return 0;
}

static int rockchip_u3phy_power_on(struct phy *phy)
{
	struct rockchip_u3phy_port *u3phy_port = phy_get_drvdata(phy);
	struct rockchip_u3phy *u3phy = dev_get_drvdata(phy->dev.parent);
	int ret;

	mutex_lock(&u3phy_port->mutex);
	ret = rockchip_u3phy_power_on_locked(u3phy, u3phy_port);
	mutex_unlock(&u3phy_port->mutex);
	return ret;
}

static int rockchip_u3phy_power_off(struct phy *phy)
{
	struct rockchip_u3phy_port *u3phy_port = phy_get_drvdata(phy);
	struct rockchip_u3phy *u3phy = dev_get_drvdata(phy->dev.parent);
	int ret;

	mutex_lock(&u3phy_port->mutex);
	ret = rockchip_u3phy_power_off_locked(u3phy, u3phy_port);
	mutex_unlock(&u3phy_port->mutex);
	return ret;
}

static const struct phy_ops rockchip_u3phy_ops = {
	.power_on	= rockchip_u3phy_power_on,
	.power_off	= rockchip_u3phy_power_off,
	.owner		= THIS_MODULE,
};

static void rockchip_u3phy_um_sm_work(struct work_struct *work)
{
	struct rockchip_u3phy_port *u3phy_port =
		container_of(work, struct rockchip_u3phy_port, um_sm_work.work);
	struct rockchip_u3phy *u3phy =
		dev_get_drvdata(u3phy_port->phy->dev.parent);
	unsigned int sh = u3phy->cfgs->grfcfg.um_hstdct.bitend -
			  u3phy->cfgs->grfcfg.um_hstdct.bitstart + 1;
	unsigned int ul, uhd, state;
	unsigned int ul_mask, uhd_mask;

	mutex_lock(&u3phy_port->mutex);

	if (regmap_read(u3phy->u3phy_grf,
			u3phy->cfgs->grfcfg.um_ls.offset, &ul) < 0)
		goto next_schedule;

	if (regmap_read(u3phy->u3phy_grf,
			u3phy->cfgs->grfcfg.um_hstdct.offset, &uhd) < 0)
		goto next_schedule;

	uhd_mask = GENMASK(u3phy->cfgs->grfcfg.um_hstdct.bitend,
			   u3phy->cfgs->grfcfg.um_hstdct.bitstart);
	ul_mask = GENMASK(u3phy->cfgs->grfcfg.um_ls.bitend,
			  u3phy->cfgs->grfcfg.um_ls.bitstart);

	state = ((uhd & uhd_mask) >> u3phy->cfgs->grfcfg.um_hstdct.bitstart) |
		(((ul & ul_mask) >> u3phy->cfgs->grfcfg.um_ls.bitstart) << sh);

	switch (state) {
	case PHY_UTMI_HS_ONLINE:
		break;
	case PHY_UTMI_FS_LS_ONLINE:
		if (!u3phy_port->suspended)
			break;
		fallthrough;
	case PHY_UTMI_CONNECT:
		if (u3phy_port->suspended)
			rockchip_u3phy_power_on_locked(u3phy, u3phy_port);
		break;
	case PHY_UTMI_DISCONNECT:
		if (!u3phy_port->suspended)
			rockchip_u3phy_power_off_locked(u3phy, u3phy_port);
		param_write(u3phy->u3phy_grf,
			    &u3phy->cfgs->grfcfg.ls_det_st, true);
		param_write(u3phy->u3phy_grf,
			    &u3phy->cfgs->grfcfg.ls_det_en, true);
		mutex_unlock(&u3phy_port->mutex);
		return;
	default:
		break;
	}

next_schedule:
	mutex_unlock(&u3phy_port->mutex);
	schedule_delayed_work(&u3phy_port->um_sm_work, SCHEDULE_DELAY);
}

static irqreturn_t rockchip_u3phy_um_ls_irq(int irq, void *data)
{
	struct rockchip_u3phy_port *u3phy_port = data;
	struct rockchip_u3phy *u3phy =
		dev_get_drvdata(u3phy_port->phy->dev.parent);
	bool suspended;

	if (!param_exped(u3phy->u3phy_grf,
			 &u3phy->cfgs->grfcfg.ls_det_st,
			 u3phy->cfgs->grfcfg.ls_det_st.dvalue))
		return IRQ_NONE;

	mutex_lock(&u3phy_port->mutex);
	param_write(u3phy->u3phy_grf, &u3phy->cfgs->grfcfg.ls_det_en, false);
	param_write(u3phy->u3phy_grf, &u3phy->cfgs->grfcfg.ls_det_st, true);
	suspended = u3phy_port->suspended;
	mutex_unlock(&u3phy_port->mutex);

	if (suspended)
		mod_delayed_work(system_wq, &u3phy_port->um_sm_work, 0);

	return IRQ_HANDLED;
}

static void rockchip_u3phy_clk_put(void *data)
{
	struct rockchip_u3phy *u3phy = data;
	int clk;

	for (clk = U3PHY_MAX_CLKS - 1; clk >= 0; clk--) {
		if (u3phy->clks[clk]) {
			clk_put(u3phy->clks[clk]);
			u3phy->clks[clk] = NULL;
		}
	}
}

static int rockchip_u3phy_parse_dt(struct rockchip_u3phy *u3phy,
				   struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	int ret, i, clk;

	u3phy->um_ls_irq = platform_get_irq_byname(pdev, "linestate");
	if (u3phy->um_ls_irq < 0)
		return u3phy->um_ls_irq;

	u3phy->vbus = devm_regulator_get_optional(dev, "vbus");
	if (IS_ERR(u3phy->vbus)) {
		ret = PTR_ERR(u3phy->vbus);
		if (ret == -EPROBE_DEFER)
			return ret;
		u3phy->vbus = NULL;
	}

	for (clk = 0; clk < U3PHY_MAX_CLKS; clk++) {
		u3phy->clks[clk] = of_clk_get(np, clk);
		if (IS_ERR(u3phy->clks[clk])) {
			ret = PTR_ERR(u3phy->clks[clk]);
			u3phy->clks[clk] = NULL;
			if (ret == -EPROBE_DEFER) {
				rockchip_u3phy_clk_put(u3phy);
				return ret;
			}
			break;
		}
	}

	ret = devm_add_action_or_reset(dev, rockchip_u3phy_clk_put, u3phy);
	if (ret)
		return ret;

	for (i = 0; i < U3PHY_RESET_MAX; i++) {
		u3phy->rsts[i] = devm_reset_control_get_optional_exclusive(dev,
									   get_rst_name(i));
		if (IS_ERR(u3phy->rsts[i]))
			return PTR_ERR(u3phy->rsts[i]);
	}

	return 0;
}

static int rockchip_u3phy_port_init(struct rockchip_u3phy *u3phy,
				    struct rockchip_u3phy_port *u3phy_port,
				    struct device_node *child_np)
{
	struct resource res;
	struct phy *phy;
	int ret;

	mutex_init(&u3phy_port->mutex);
	u3phy_port->suspended = true;

	phy = devm_phy_create(u3phy->dev, child_np, &rockchip_u3phy_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	u3phy_port->phy = phy;
	phy_set_drvdata(u3phy_port->phy, u3phy_port);

	ret = of_address_to_resource(child_np, 0, &res);
	if (ret)
		return ret;

	u3phy_port->base = devm_ioremap_resource(&u3phy_port->phy->dev, &res);
	if (IS_ERR(u3phy_port->base))
		return PTR_ERR(u3phy_port->base);

	if (!of_node_cmp(child_np->name, "pipe")) {
		u3phy_port->type = U3PHY_TYPE_PIPE;
		u3phy_port->refclk_25m_quirk =
			of_property_read_bool(child_np,
					      "rockchip,refclk-25m-quirk");
	} else {
		u3phy_port->type = U3PHY_TYPE_UTMI;
		ret = devm_delayed_work_autocancel(u3phy->dev,
						   &u3phy_port->um_sm_work,
						   rockchip_u3phy_um_sm_work);
		if (ret)
			return ret;

		ret = devm_request_threaded_irq(u3phy->dev, u3phy->um_ls_irq,
						NULL, rockchip_u3phy_um_ls_irq,
						IRQF_ONESHOT, "rockchip_u3phy",
						u3phy_port);
		if (ret)
			return ret;
	}

	if (u3phy->cfgs->phy_tuning) {
		ret = u3phy->cfgs->phy_tuning(u3phy, u3phy_port, child_np);
		if (ret)
			return ret;
	}

	return 0;
}

static int rockchip_u3phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct device_node *child_np;
	struct phy_provider *provider;
	struct rockchip_u3phy *u3phy;
	const struct rockchip_u3phy_cfg *phy_cfgs;
	unsigned int reg[2];
	int index, ret;

	phy_cfgs = of_device_get_match_data(dev);
	if (!phy_cfgs)
		return -EINVAL;

	u3phy = devm_kzalloc(dev, sizeof(*u3phy), GFP_KERNEL);
	if (!u3phy)
		return -ENOMEM;

	u3phy->u3phy_grf =
		syscon_regmap_lookup_by_phandle(np, "rockchip,u3phygrf");
	if (IS_ERR(u3phy->u3phy_grf))
		return PTR_ERR(u3phy->u3phy_grf);

	u3phy->grf = syscon_regmap_lookup_by_phandle(np, "rockchip,grf");
	if (IS_ERR(u3phy->grf))
		return PTR_ERR(u3phy->grf);

	if (of_property_read_u32_array(np, "reg", reg, 2))
		return -EINVAL;

	u3phy->dev = dev;
	mutex_init(&u3phy->lock);
	platform_set_drvdata(pdev, u3phy);

	for (index = 0; phy_cfgs[index].reg; index++) {
		if (phy_cfgs[index].reg == reg[1]) {
			u3phy->cfgs = &phy_cfgs[index];
			break;
		}
	}
	if (!u3phy->cfgs)
		return -EINVAL;

	ret = rockchip_u3phy_parse_dt(u3phy, pdev);
	if (ret)
		return ret;

	ret = rockchip_u3phy_clk_enable(u3phy);
	if (ret)
		return ret;

	rockchip_u3phy_rst_assert(u3phy);
	rockchip_u3phy_rst_deassert(u3phy, U3PHY_APB_RST | U3PHY_POR_RST);

	index = 0;
	for_each_available_child_of_node(np, child_np) {
		struct rockchip_u3phy_port *u3phy_port = &u3phy->ports[index];

		u3phy_port->index = index;
		ret = rockchip_u3phy_port_init(u3phy, u3phy_port, child_np);
		if (ret) {
			of_node_put(child_np);
			rockchip_u3phy_clk_disable(u3phy);
			return ret;
		}

		if (++index >= U3PHY_PORT_NUM) {
			of_node_put(child_np);
			break;
		}
	}

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	if (IS_ERR(provider)) {
		rockchip_u3phy_clk_disable(u3phy);
		return PTR_ERR(provider);
	}

	rockchip_u3phy_rst_deassert(u3phy, U3PHY_MAC_RST);
	rockchip_u3phy_clk_disable(u3phy);

	dev_info(dev, "Rockchip RK3328 USB3 PHY initialized\n");
	return 0;
}

static int rk3328_u3phy_pipe_power(struct rockchip_u3phy *u3phy,
				   struct rockchip_u3phy_port *u3phy_port,
				   bool on)
{
	unsigned int reg;

	if (on) {
		reg = readl(u3phy_port->base + 0x1a8);
		reg &= ~BIT(4); /* ldo power up */
		writel(reg, u3phy_port->base + 0x1a8);

		reg = readl(u3phy_port->base + 0x044);
		reg &= ~BIT(4); /* bg power on */
		writel(reg, u3phy_port->base + 0x044);

		reg = readl(u3phy_port->base + 0x150);
		reg |= BIT(6); /* tx bias enable */
		writel(reg, u3phy_port->base + 0x150);

		reg = readl(u3phy_port->base + 0x080);
		reg &= ~BIT(2); /* tx cm power up */
		writel(reg, u3phy_port->base + 0x080);

		reg = readl(u3phy_port->base + 0x0c0);
		reg |= BIT(3) | BIT(4); /* tx obs & rx cm enable */
		writel(reg, u3phy_port->base + 0x0c0);

		udelay(1);
	} else {
		reg = readl(u3phy_port->base + 0x1a8);
		reg |= BIT(4); /* ldo power down */
		writel(reg, u3phy_port->base + 0x1a8);

		reg = readl(u3phy_port->base + 0x044);
		reg |= BIT(4); /* bg power down */
		writel(reg, u3phy_port->base + 0x044);

		reg = readl(u3phy_port->base + 0x150);
		reg &= ~BIT(6); /* tx bias disable */
		writel(reg, u3phy_port->base + 0x150);

		reg = readl(u3phy_port->base + 0x080);
		reg |= BIT(2); /* tx cm power down */
		writel(reg, u3phy_port->base + 0x080);

		reg = readl(u3phy_port->base + 0x0c0);
		reg &= ~(BIT(3) | BIT(4)); /* tx obs & rx cm disable */
		writel(reg, u3phy_port->base + 0x0c0);
	}

	return 0;
}

static int rk3328_u3phy_tuning(struct rockchip_u3phy *u3phy,
			       struct rockchip_u3phy_port *u3phy_port,
			       struct device_node *child_np)
{
	if (u3phy_port->type == U3PHY_TYPE_UTMI) {
		if (child_np) {
			u3phy->apbcfg.u2_pre_emp = 0x0f;
			u3phy->apbcfg.u2_pre_emp_sth = 0x41;
			u3phy->apbcfg.u2_odt_tuning = 0xb5;
			of_property_read_u32(child_np, "rockchip,odt-val-tuning",
					     &u3phy->apbcfg.u2_odt_tuning);
		}

		writel(u3phy->apbcfg.u2_pre_emp, u3phy_port->base + 0x030);
		writel(u3phy->apbcfg.u2_pre_emp_sth, u3phy_port->base + 0x040);
		writel(u3phy->apbcfg.u2_odt_tuning, u3phy_port->base + 0x11c);
	} else if (u3phy_port->type == U3PHY_TYPE_PIPE) {
		if (u3phy_port->refclk_25m_quirk) {
			writel(0x64, u3phy_port->base + 0x11c);
			writel(0x64, u3phy_port->base + 0x028);
			writel(0x01, u3phy_port->base + 0x020);
			writel(0x21, u3phy_port->base + 0x030);
			writel(0x06, u3phy_port->base + 0x108);
			writel(0x00, u3phy_port->base + 0x118);
		} else {
			writel(0x80, u3phy_port->base + 0x10c);
			writel(0x01, u3phy_port->base + 0x118);
			writel(0x38, u3phy_port->base + 0x11c);
			writel(0x83, u3phy_port->base + 0x020);
			writel(0x02, u3phy_port->base + 0x108);
		}

		/* Enable SSC */
		udelay(3);
		writel(0x08, u3phy_port->base + 0x000);
		writel(0x0c, u3phy_port->base + 0x120);

		/* Tuning Rx for compliance */
		writel(0x70, u3phy_port->base + 0x150);
		writel(0x12, u3phy_port->base + 0x0c8);
		writel(0x05, u3phy_port->base + 0x148);
		writel(0x08, u3phy_port->base + 0x068);
		writel(0xf0, u3phy_port->base + 0x1c4);
		writel(0xff, u3phy_port->base + 0x070);
		writel(0x0f, u3phy_port->base + 0x06c);
		writel(0xe0, u3phy_port->base + 0x060);

		/* Tuning Tx bias current */
		writel(0x08, u3phy_port->base + 0x180);
	} else {
		return -EINVAL;
	}

	return 0;
}

static const struct rockchip_u3phy_cfg rk3328_u3phy_cfgs[] = {
	{
		.reg		= 0xff470000,
		.grfcfg		= {
			.um_suspend	= { 0x0004, 15, 0, 0x1452, 0x15d1 },
			.u2_only_ctrl	= { 0x0020, 15, 15, 0, 1 },
			.um_ls		= { 0x0030, 5, 4, 0, 1 },
			.um_hstdct	= { 0x0030, 7, 7, 0, 1 },
			.ls_det_en	= { 0x0040, 0, 0, 0, 1 },
			.ls_det_st	= { 0x0044, 0, 0, 0, 1 },
			.pp_pwr_st	= { 0x0034, 14, 13, 0, 0 },
			.pp_pwr_en	= { { 0x0020, 14, 0, 0x0014, 0x0005 },
					    { 0x0020, 14, 0, 0x0014, 0x000d },
					    { 0x0020, 14, 0, 0x0014, 0x0015 },
					    { 0x0020, 14, 0, 0x0014, 0x001d } },
			.u3_disable	= { 0x04c4, 15, 0, 0x1100, 0x0101 },
		},
		.phy_pipe_power	= rk3328_u3phy_pipe_power,
		.phy_tuning	= rk3328_u3phy_tuning,
	},
	{ /* sentinel */ }
};

static const struct of_device_id rockchip_u3phy_dt_match[] = {
	{ .compatible = "rockchip,rk3328-u3phy", .data = rk3328_u3phy_cfgs },
	{ }
};
MODULE_DEVICE_TABLE(of, rockchip_u3phy_dt_match);

static int rockchip_u3phy_suspend(struct device *dev)
{
	struct rockchip_u3phy *u3phy = dev_get_drvdata(dev);
	int i;

	disable_irq(u3phy->um_ls_irq);
	param_write(u3phy->u3phy_grf, &u3phy->cfgs->grfcfg.ls_det_en, false);
	for (i = 0; i < U3PHY_PORT_NUM; i++) {
		if (u3phy->ports[i].phy &&
		    u3phy->ports[i].type == U3PHY_TYPE_UTMI)
			cancel_delayed_work_sync(&u3phy->ports[i].um_sm_work);
	}

	return 0;
}

static int rockchip_u3phy_resume(struct device *dev)
{
	struct rockchip_u3phy *u3phy = dev_get_drvdata(dev);
	int ret = 0, i;

	if (u3phy->cfgs->phy_tuning) {
		ret = rockchip_u3phy_clk_enable(u3phy);
		if (!ret) {
			for (i = 0; i < U3PHY_PORT_NUM; i++) {
				if (u3phy->ports[i].phy)
					u3phy->cfgs->phy_tuning(u3phy,
								&u3phy->ports[i],
								NULL);
			}
			rockchip_u3phy_clk_disable(u3phy);
		}
	}

	enable_irq(u3phy->um_ls_irq);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(rockchip_u3phy_pm_ops,
				rockchip_u3phy_suspend,
				rockchip_u3phy_resume);

static struct platform_driver rockchip_u3phy_driver = {
	.probe		= rockchip_u3phy_probe,
	.driver		= {
		.name	= "rockchip-u3phy",
		.of_match_table = rockchip_u3phy_dt_match,
		.pm	= pm_sleep_ptr(&rockchip_u3phy_pm_ops),
	},
};
module_platform_driver(rockchip_u3phy_driver);

MODULE_AUTHOR("Frank Wang <frank.wang@rock-chips.com>");
MODULE_AUTHOR("William Wu <william.wu@rock-chips.com>");
MODULE_DESCRIPTION("Rockchip RK3328 Innosilicon USB 3.0 PHY driver");
MODULE_LICENSE("GPL");
