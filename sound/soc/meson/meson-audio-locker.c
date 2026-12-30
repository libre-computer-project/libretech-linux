// SPDX-License-Identifier: GPL-2.0
/*
 * Amlogic G12A/G12B/SM1 Audio Clock Locker driver
 *
 * Measures the clock ratio between an incoming reference clock (IMCLK) and
 * an output audio clock (OMCLK) using hardware cycle counters at 0xFF64A000,
 * and nudges the reference PLL rate on counter latch interrupts so pass-through
 * paths stay drift-free without software resampling.
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>

/* Audio Locker register map (byte offsets from 0xFF64A000) */
#define AUD_LOCK_EN			0x00
#define AUD_LOCK_SW_RESET		0x04
#define AUD_LOCK_SW_LATCH		0x08
#define AUD_LOCK_HW_LATCH		0x0c
#define AUD_LOCK_REFCLK_SRC		0x10
#define AUD_LOCK_REFCLK_LAT_INT		0x14
#define AUD_LOCK_IMCLK_LAT_INT		0x18
#define AUD_LOCK_OMCLK_LAT_INT		0x1c
#define AUD_LOCK_REFCLK_DS_INT		0x20
#define AUD_LOCK_IMCLK_DS_INT		0x24
#define AUD_LOCK_OMCLK_DS_INT		0x28
#define AUD_LOCK_INT_CLR		0x2c
#define AUD_LOCK_GCLK_CTRL		0x30
#define AUD_LOCK_INT_CTRL		0x34
#define RO_REF2IMCLK_CNT_L		0x40
#define RO_REF2IMCLK_CNT_H		0x44
#define RO_REF2OMCLK_CNT_L		0x48
#define RO_REF2OMCLK_CNT_H		0x4c
#define RO_AUD_LOCK_INT_STATUS		0x6c

#define AUD_LOCK_DEFAULT_LAT_INT	0x04000000
#define AUD_LOCK_PLL_STEP_HZ		600

struct meson_audio_locker {
	struct device *dev;
	struct regmap *map;
	struct clk *pclk;
	struct clk *in_ref;
	struct clk *out_calc;
	struct dentry *debugfs_dir;
	int irq;
	bool enabled;
	unsigned long inc_count;
	unsigned long dec_count;
};

static const struct regmap_config meson_audio_locker_regmap_cfg = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = RO_AUD_LOCK_INT_STATUS,
};

static void meson_audio_locker_hw_reset(struct meson_audio_locker *locker)
{
	regmap_write(locker->map, AUD_LOCK_SW_RESET, 0x1);
	regmap_write(locker->map, AUD_LOCK_EN, 0x1);
}

static void meson_audio_locker_hw_disable(struct meson_audio_locker *locker)
{
	regmap_write(locker->map, AUD_LOCK_INT_CTRL, 0x0);
	regmap_write(locker->map, AUD_LOCK_SW_RESET, 0x0);
	regmap_write(locker->map, AUD_LOCK_EN, 0x0);
	locker->enabled = false;
}

static void meson_audio_locker_hw_enable(struct meson_audio_locker *locker)
{
	regmap_write(locker->map, AUD_LOCK_REFCLK_DS_INT, 0);
	regmap_write(locker->map, AUD_LOCK_IMCLK_DS_INT, 0);
	regmap_write(locker->map, AUD_LOCK_OMCLK_DS_INT, 0);
	regmap_write(locker->map, AUD_LOCK_REFCLK_LAT_INT,
		     AUD_LOCK_DEFAULT_LAT_INT);
	regmap_write(locker->map, AUD_LOCK_SW_LATCH, 0xf);
	regmap_write(locker->map, AUD_LOCK_HW_LATCH, 0xf);
	regmap_write(locker->map, AUD_LOCK_INT_CTRL, 0xe);
	meson_audio_locker_hw_reset(locker);
	locker->enabled = true;
}

static irqreturn_t meson_audio_locker_isr(int irq, void *data)
{
	struct meson_audio_locker *locker = data;
	u32 in_cnt = 0, out_cnt = 0;

	regmap_read(locker->map, RO_REF2IMCLK_CNT_L, &in_cnt);
	regmap_read(locker->map, RO_REF2OMCLK_CNT_L, &out_cnt);

	if (locker->in_ref && in_cnt != out_cnt) {
		unsigned long rate = clk_get_rate(locker->in_ref);

		if (in_cnt < out_cnt) {
			locker->inc_count++;
			clk_set_rate(locker->in_ref,
				     rate + AUD_LOCK_PLL_STEP_HZ);
		} else {
			locker->dec_count++;
			if (rate > AUD_LOCK_PLL_STEP_HZ)
				clk_set_rate(locker->in_ref,
					     rate - AUD_LOCK_PLL_STEP_HZ);
		}
		meson_audio_locker_hw_reset(locker);
	}

	regmap_write(locker->map, AUD_LOCK_INT_CLR, 0x3);
	return IRQ_HANDLED;
}

static int meson_audio_locker_status_show(struct seq_file *s, void *unused)
{
	struct meson_audio_locker *locker = s->private;
	u32 en = 0, int_ctrl = 0, int_sts = 0;
	u32 im_l = 0, im_h = 0, om_l = 0, om_h = 0;

	regmap_read(locker->map, AUD_LOCK_EN, &en);
	regmap_read(locker->map, AUD_LOCK_INT_CTRL, &int_ctrl);
	regmap_read(locker->map, RO_AUD_LOCK_INT_STATUS, &int_sts);
	regmap_read(locker->map, RO_REF2IMCLK_CNT_L, &im_l);
	regmap_read(locker->map, RO_REF2IMCLK_CNT_H, &im_h);
	regmap_read(locker->map, RO_REF2OMCLK_CNT_L, &om_l);
	regmap_read(locker->map, RO_REF2OMCLK_CNT_H, &om_h);

	seq_printf(s, "enabled:    %u (hw=0x%x)\n", locker->enabled, en);
	seq_printf(s, "int_ctrl:   0x%08x\n", int_ctrl);
	seq_printf(s, "int_status: 0x%08x\n", int_sts);
	seq_printf(s, "imclk_cnt:  0x%08x_%08x\n", im_h, im_l);
	seq_printf(s, "omclk_cnt:  0x%08x_%08x\n", om_h, om_l);
	seq_printf(s, "adjust_inc: %lu\n", locker->inc_count);
	seq_printf(s, "adjust_dec: %lu\n", locker->dec_count);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(meson_audio_locker_status);

static int meson_audio_locker_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct meson_audio_locker *locker;
	void __iomem *regs;
	int ret;

	locker = devm_kzalloc(dev, sizeof(*locker), GFP_KERNEL);
	if (!locker)
		return -ENOMEM;

	locker->dev = dev;
	platform_set_drvdata(pdev, locker);

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	locker->pclk = devm_clk_get_enabled(dev, "pclk");
	if (IS_ERR(locker->pclk))
		return dev_err_probe(dev, PTR_ERR(locker->pclk),
				     "failed to get pclk\n");

	locker->in_ref = devm_clk_get_optional(dev, "in_ref");
	if (IS_ERR(locker->in_ref))
		return PTR_ERR(locker->in_ref);

	locker->out_calc = devm_clk_get_optional(dev, "out_calc");
	if (IS_ERR(locker->out_calc))
		return PTR_ERR(locker->out_calc);

	locker->map = devm_regmap_init_mmio(dev, regs,
					    &meson_audio_locker_regmap_cfg);
	if (IS_ERR(locker->map))
		return PTR_ERR(locker->map);

	meson_audio_locker_hw_disable(locker);

	locker->irq = platform_get_irq_optional(pdev, 0);
	if (locker->irq > 0) {
		ret = devm_request_threaded_irq(dev, locker->irq, NULL,
						meson_audio_locker_isr,
						IRQF_ONESHOT,
						dev_name(dev), locker);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request irq\n");
	}

	if (of_property_read_bool(dev->of_node, "amlogic,enable-on-probe"))
		meson_audio_locker_hw_enable(locker);

	locker->debugfs_dir = debugfs_create_dir("meson-audio-locker", NULL);
	debugfs_create_file("status", 0444, locker->debugfs_dir, locker,
			    &meson_audio_locker_status_fops);

	return 0;
}

static void meson_audio_locker_remove(struct platform_device *pdev)
{
	struct meson_audio_locker *locker = platform_get_drvdata(pdev);

	debugfs_remove_recursive(locker->debugfs_dir);
	meson_audio_locker_hw_disable(locker);
}

static const struct of_device_id meson_audio_locker_of_match[] = {
	{ .compatible = "amlogic,g12a-audio-locker" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, meson_audio_locker_of_match);

static struct platform_driver meson_audio_locker_driver = {
	.probe = meson_audio_locker_probe,
	.remove = meson_audio_locker_remove,
	.driver = {
		.name = "meson-audio-locker",
		.of_match_table = meson_audio_locker_of_match,
	},
};
module_platform_driver(meson_audio_locker_driver);

MODULE_DESCRIPTION("Amlogic G12A/G12B/SM1 Audio Clock Locker driver");
MODULE_LICENSE("GPL");
