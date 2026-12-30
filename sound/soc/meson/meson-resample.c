// SPDX-License-Identifier: GPL-2.0
/*
 * Amlogic G12A/SM1 audio resampler (RESAMPLE).
 *
 * The resampler sits on the input of a capture FIFO (TODDR) and converts
 * its source to the FIFO's rate. Two generations exist: G12A/G12B carry one
 * instance of ten words inside the audio bus, SM1 carries two separate
 * blocks (A and B) with a phase-step converter, a sinc filter in RAM and a
 * rate-tracking loop.
 *
 * A read with the block's bus clock gated stalls the bus, so both clocks
 * are taken at probe and held until unbind: no access can find the block
 * unclocked.
 *
 * A capture FIFO names the block with "amlogic,resample" and drives it
 * through meson-resample.h: start with the source and FIFO rates when the
 * two differ, stop when the stream ends.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "meson-resample.h"
#include "meson-resample-sinc.h"

/* SM1 block, one per instance */
#define RSAMP_CTRL0		0x00
#define RSAMP_CTRL1		0x04
#define RSAMP_CTRL2		0x08
#define RSAMP_PHSINIT		0x0c
#define RSAMP_PHSSTEP		0x10
#define RSAMP_SHIFT		0x14
#define RSAMP_ADJ_CTRL0		0x18
#define RSAMP_ADJ_CTRL1		0x1c
#define RSAMP_ADJ_SFT		0x20
#define RSAMP_ADJ_IDET_LEN	0x24
#define RSAMP_ADJ_FORCE		0x28
#define RSAMP_ADJ_KI_FORCE	0x2c
#define RSAMP_WATCHDOG_THRD	0x30
#define RSAMP_RO_STATUS		0x40
#define RSAMP_RO_OUT_CNT	0x5c
#define RSAMP_POST_COEF0	0x80
#define RSAMP_POST_COEF4	0x90
#define RSAMP_AA_COEF_ADDR	0xc0
#define RSAMP_AA_COEF_DATA	0xc4
#define RSAMP_SINC_COEF_ADDR	0x100
#define RSAMP_SINC_COEF_DATA	0x104

#define CTRL0_RESET		GENMASK(2, 0)
#define CTRL0_ADJ_RESET		BIT(2)
#define CTRL1_SRC		GENMASK(3, 0)
#define CTRL1_AA_EN		BIT(10)
#define CTRL1_CFG_EN		BIT(11)
#define CTRL1_BIT12		BIT(12)
#define CTRL1_MSB		GENMASK(17, 13)
#define CTRL1_CLK_FREE		GENMASK(23, 18)
#define CTRL1_BYPASS		BIT(24)
#define CTRL1_LSB		GENMASK(31, 27)
#define CTRL2_SINC_TAPS		GENMASK(7, 0)
#define CTRL2_AA_TAPS		GENMASK(15, 8)
#define CTRL2_AA_MODE		GENMASK(17, 16)
#define CTRL2_CHANNELS		GENMASK(29, 24)
#define ADJ_CTRL1_MCLK_RATIO	GENMASK(31, 16)
#define ADJ_CTRL1_LOW		GENMASK(15, 0)
#define RO_STATUS_STATE		GENMASK(13, 11)

/* the phase step is input / output in 4.28 fixed point */
#define SM1_RSAMP_PHS_SHIFT	28
/* above 8:1 the block needs its anti-alias filter, not loaded here */
#define SM1_RSAMP_MAX_DOWN	8
#define SM1_RSAMP_MAX_CH	8
#define RSAMP_MCLK_FS		256

/* G12A instance: EE_AUDIO_RESAMPLEA_CTRL0 .. STATUS1 */
#define G12A_RSAMP_CTRL0	0x00
#define G12A_RSAMP_CTRL1	0x04
#define G12A_RSAMP_CTRL2	0x08
#define G12A_RSAMP_CTRL3	0x0c
#define G12A_RSAMP_COEF0	0x10
#define G12A_RSAMP_STATUS1	0x24

#define G12A_CTRL0_RESET	BIT(31)
#define G12A_CTRL0_SRC		GENMASK(30, 29)
#define G12A_CTRL0_EN		BIT(28)
#define G12A_CTRL0_METHOD	GENMASK(27, 26)
#define G12A_CTRL0_CNT_CTRL	GENMASK(25, 16)
#define G12A_CTRL0_AVG_CNT	GENMASK(15, 0)
#define G12A_CTRL2_FILTER	(GENMASK(27, 26) | BIT(25))
#define G12A_CTRL2_PAUSE_EN	BIT(24)
#define G12A_CTRL2_PAUSE_THD	GENMASK(23, 11)
#define G12A_CTRL3_CHANNELS	GENMASK(15, 8)
#define G12A_CTRL3_MSB		GENMASK(4, 0)

/*
 * The block measures its input's period in clk81 cycles (x4); the count
 * starts from clk81 * 4 / input rate, and its loop filter is one of these
 * 5-word sets, chosen by the input rate. From the vendor kernel's
 * sound/soc/amlogic/auge/resample_hw.c (GPL-2.0).
 */
static const struct {
	unsigned int rate;
	u32 coef[5];
} g12a_rsamp_coef[] = {
	{ 32000, { 0x0146cd61, 0x0081f5a5, 0x038eadfd, 0x0081f5a5, 0x00557b5f } },
	{ 44100, { 0x0106f9aa, 0x00b84366, 0x03cdcb2d, 0x00b84366, 0x0054c4d7 } },
	{ 48000, { 0x00ea25ae, 0x00afe01d, 0x03e0efb0, 0x00afe01d, 0x004b155e } },
	{ 88200, { 0x009dc098, 0x000972c7, 0x000e7582, 0x00277b49, 0x000e2d97 } },
	{ 96000, { 0x0098178d, 0x008b0d0d, 0x00087862, 0x008b0d0d, 0x00208fef } },
};

struct meson_resample;

struct meson_resample_data {
	int (*start)(struct meson_resample *rs, unsigned int src,
		     unsigned int in_rate, unsigned int out_rate,
		     unsigned int channels);
	void (*stop)(struct meson_resample *rs);
	unsigned int max_register;
	bool (*readable_reg)(struct device *dev, unsigned int reg);
	bool (*volatile_reg)(struct device *dev, unsigned int reg);
	bool (*precious_reg)(struct device *dev, unsigned int reg);
	/* registers logged at probe, the block's reset state */
	const unsigned int *dump;
	unsigned int ndump;
};

struct meson_resample {
	struct device *dev;
	const struct meson_resample_data *data;
	struct regmap *map;
	struct clk *pclk;
	struct clk *clk;
	/* serialises start and stop; the block converts one source */
	struct mutex lock;
	bool running;
	unsigned int src;
};

static bool sm1_rsamp_readable(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case RSAMP_CTRL0 ... RSAMP_WATCHDOG_THRD:
	case RSAMP_RO_STATUS ... RSAMP_RO_OUT_CNT:
	case RSAMP_POST_COEF0 ... RSAMP_POST_COEF4:
		return true;
	default:
		return false;
	}
}

static bool sm1_rsamp_volatile(struct device *dev, unsigned int reg)
{
	return reg >= RSAMP_RO_STATUS && reg <= RSAMP_RO_OUT_CNT;
}

/*
 * The coefficient RAM ports (address and data, AA and sinc) are write-only
 * on SM1: a read of RSAMP_AA_COEF_ADDR stalls the bus, and the vendor driver
 * reads coefficients back only on TM2 rev B. They are left out of the
 * readable set above. The data ports also advance on every access.
 */
static bool sm1_rsamp_precious(struct device *dev, unsigned int reg)
{
	return reg == RSAMP_AA_COEF_DATA || reg == RSAMP_SINC_COEF_DATA;
}

static bool g12a_rsamp_readable(struct device *dev, unsigned int reg)
{
	return reg <= G12A_RSAMP_STATUS1;
}

static bool g12a_rsamp_volatile(struct device *dev, unsigned int reg)
{
	return reg == G12A_RSAMP_STATUS1;
}

static const unsigned int sm1_rsamp_dump[] = {
	RSAMP_CTRL0, RSAMP_CTRL1, RSAMP_CTRL2, RSAMP_PHSSTEP,
	RSAMP_ADJ_CTRL1, RSAMP_WATCHDOG_THRD, RSAMP_RO_STATUS,
};

static const unsigned int g12a_rsamp_dump[] = {
	0x00, 0x04, 0x08, 0x0c, 0x10, 0x24,
};

/*
 * A setting the block latches is changed inside a configuration window: with
 * CTRL1_CFG_EN low the block finishes its sample and reports state 1. An idle
 * block never reports it, so the wait is bounded and its end is not an error
 * (the vendor waits the same 20 us and goes on).
 */
static void sm1_rsamp_cfg_begin(struct meson_resample *rs)
{
	unsigned int val;

	regmap_update_bits(rs->map, RSAMP_CTRL1, CTRL1_CFG_EN, 0);
	if (regmap_read_poll_timeout(rs->map, RSAMP_RO_STATUS, val,
				     FIELD_GET(RO_STATUS_STATE, val) == 1,
				     1, 20))
		dev_dbg(rs->dev, "config window: block idle\n");
}

static void sm1_rsamp_cfg_end(struct meson_resample *rs)
{
	regmap_update_bits(rs->map, RSAMP_CTRL1, CTRL1_CFG_EN, CTRL1_CFG_EN);
}

static int sm1_rsamp_start(struct meson_resample *rs, unsigned int src,
			   unsigned int in_rate, unsigned int out_rate,
			   unsigned int channels)
{
	unsigned int i;
	u64 step;
	int ret;

	if (!in_rate || !out_rate || in_rate / out_rate > SM1_RSAMP_MAX_DOWN ||
	    !channels || channels > SM1_RSAMP_MAX_CH ||
	    src > FIELD_MAX(CTRL1_SRC))
		return -EINVAL;

	ret = clk_set_rate(rs->clk, out_rate * RSAMP_MCLK_FS);
	if (ret)
		return ret;

	/* Reset, filter taps, free-running clock */
	regmap_write(rs->map, RSAMP_CTRL0, CTRL0_RESET);
	regmap_write(rs->map, RSAMP_CTRL0, 0);
	regmap_update_bits(rs->map, RSAMP_CTRL2,
			   CTRL2_AA_TAPS | CTRL2_SINC_TAPS,
			   FIELD_PREP(CTRL2_AA_TAPS, 0x3f) |
			   FIELD_PREP(CTRL2_SINC_TAPS, 0x3f));
	regmap_update_bits(rs->map, RSAMP_CTRL1, CTRL1_BIT12 | CTRL1_CLK_FREE,
			   CTRL1_BIT12 | FIELD_PREP(CTRL1_CLK_FREE, 0x2a));

	/*
	 * The data port advances on every store: each word must be exactly
	 * one 32-bit store, which regmap-mmio's writel is.
	 */
	regmap_write(rs->map, RSAMP_SINC_COEF_ADDR, 0);
	for (i = 0; i < SM1_RSAMP_SINC_WORDS; i++)
		regmap_write(rs->map, RSAMP_SINC_COEF_DATA, sm1_rsamp_sinc8[i]);

	/* Ratio */
	step = div_u64((u64)in_rate << SM1_RSAMP_PHS_SHIFT, out_rate);
	sm1_rsamp_cfg_begin(rs);
	regmap_update_bits(rs->map, RSAMP_CTRL2, CTRL2_AA_MODE, 0);
	regmap_update_bits(rs->map, RSAMP_CTRL1, CTRL1_AA_EN, 0);
	regmap_write(rs->map, RSAMP_PHSSTEP, (u32)step);
	sm1_rsamp_cfg_end(rs);

	/*
	 * Format: the block takes the whole 32-bit word the FIFO would have
	 * taken (msb 31, lsb 0), and the FIFO keeps its own msb-aligned
	 * packing after it. The rate-tracking loop stays off: with a source
	 * on the block's clock tree its jitter held 3 kHz THD+N near -57 dB
	 * against -107 dB without it (P4 step 3 audit, runs 3 and 4).
	 */
	sm1_rsamp_cfg_begin(rs);
	regmap_write(rs->map, RSAMP_PHSINIT, 0);
	regmap_update_bits(rs->map, RSAMP_CTRL2, CTRL2_CHANNELS,
			   FIELD_PREP(CTRL2_CHANNELS, channels));
	regmap_update_bits(rs->map, RSAMP_CTRL1, CTRL1_MSB | CTRL1_LSB,
			   FIELD_PREP(CTRL1_MSB, 31) | FIELD_PREP(CTRL1_LSB, 0));
	regmap_update_bits(rs->map, RSAMP_CTRL0, CTRL0_ADJ_RESET,
			   CTRL0_ADJ_RESET);
	regmap_update_bits(rs->map, RSAMP_ADJ_CTRL1,
			   ADJ_CTRL1_MCLK_RATIO | ADJ_CTRL1_LOW,
			   FIELD_PREP(ADJ_CTRL1_MCLK_RATIO,
				      RSAMP_MCLK_FS / channels));
	regmap_write(rs->map, RSAMP_ADJ_SFT, 0x1f020604);
	regmap_write(rs->map, RSAMP_ADJ_IDET_LEN, 0x100);
	regmap_write(rs->map, RSAMP_ADJ_FORCE, 0);
	regmap_write(rs->map, RSAMP_ADJ_CTRL0, 0);
	regmap_update_bits(rs->map, RSAMP_CTRL0, CTRL0_ADJ_RESET, 0);
	sm1_rsamp_cfg_end(rs);

	/* Source: the FIFO index the block takes its input from */
	sm1_rsamp_cfg_begin(rs);
	regmap_update_bits(rs->map, RSAMP_CTRL1, CTRL1_SRC,
			   FIELD_PREP(CTRL1_SRC, src));
	sm1_rsamp_cfg_end(rs);

	regmap_update_bits(rs->map, RSAMP_CTRL1, CTRL1_BYPASS, 0);

	dev_dbg(rs->dev, "src %u: %u -> %u Hz, %u ch, step 0x%08x\n",
		src, in_rate, out_rate, channels, (u32)step);

	return 0;
}

static void sm1_rsamp_stop(struct meson_resample *rs)
{
	regmap_update_bits(rs->map, RSAMP_CTRL1, CTRL1_BYPASS, CTRL1_BYPASS);
}

static int g12a_rsamp_start(struct meson_resample *rs, unsigned int src,
			   unsigned int in_rate, unsigned int out_rate,
			   unsigned int channels)
{
	unsigned long clk81 = clk_get_rate(rs->pclk);
	const u32 *coef = NULL;
	unsigned int i;
	u64 cnt;
	int ret;

	for (i = 0; i < ARRAY_SIZE(g12a_rsamp_coef); i++)
		if (g12a_rsamp_coef[i].rate == in_rate)
			coef = g12a_rsamp_coef[i].coef;

	cnt = in_rate ? div_u64((u64)clk81 * 4, in_rate) : 0;
	if (!coef || !out_rate || !cnt || cnt > FIELD_MAX(G12A_CTRL0_AVG_CNT) ||
	    !channels || channels > FIELD_MAX(G12A_CTRL3_CHANNELS) ||
	    src > FIELD_MAX(G12A_CTRL0_SRC))
		return -EINVAL;

	/* The block runs its output at its own clock / 256 */
	ret = clk_set_rate(rs->clk, out_rate * RSAMP_MCLK_FS);
	if (ret)
		return ret;

	regmap_update_bits(rs->map, G12A_RSAMP_CTRL0, G12A_CTRL0_EN, 0);
	regmap_update_bits(rs->map, G12A_RSAMP_CTRL0,
			   G12A_CTRL0_METHOD | G12A_CTRL0_CNT_CTRL |
			   G12A_CTRL0_AVG_CNT | G12A_CTRL0_SRC,
			   FIELD_PREP(G12A_CTRL0_CNT_CTRL, 255) |
			   FIELD_PREP(G12A_CTRL0_AVG_CNT, cnt) |
			   FIELD_PREP(G12A_CTRL0_SRC, src));
	for (i = 0; i < 5; i++)
		regmap_write(rs->map, G12A_RSAMP_COEF0 + 4 * i, coef[i]);
	regmap_update_bits(rs->map, G12A_RSAMP_CTRL2,
			   G12A_CTRL2_FILTER | G12A_CTRL2_PAUSE_EN |
			   G12A_CTRL2_PAUSE_THD,
			   G12A_CTRL2_FILTER | G12A_CTRL2_PAUSE_EN |
			   FIELD_PREP(G12A_CTRL2_PAUSE_THD, 128));

	/*
	 * This generation takes left-justified 24-bit samples (the vendor's
	 * asrc_only_left_j): the top 24 bits of the FIFO's 32-bit word.
	 */
	regmap_write(rs->map, G12A_RSAMP_CTRL3,
		     FIELD_PREP(G12A_CTRL3_CHANNELS, channels) |
		     FIELD_PREP(G12A_CTRL3_MSB, 24 - 1));

	/* Reset pulse, then enable, in the vendor's order */
	regmap_update_bits(rs->map, G12A_RSAMP_CTRL0, G12A_CTRL0_RESET, 0);
	regmap_update_bits(rs->map, G12A_RSAMP_CTRL0, G12A_CTRL0_RESET,
			   G12A_CTRL0_RESET);
	regmap_update_bits(rs->map, G12A_RSAMP_CTRL0, G12A_CTRL0_RESET, 0);
	regmap_update_bits(rs->map, G12A_RSAMP_CTRL0, G12A_CTRL0_EN,
			   G12A_CTRL0_EN);

	dev_dbg(rs->dev, "src %u: %u -> %u Hz, %u ch, count %llu\n",
		src, in_rate, out_rate, channels, cnt);

	return 0;
}

static void g12a_rsamp_stop(struct meson_resample *rs)
{
	regmap_update_bits(rs->map, G12A_RSAMP_CTRL0, G12A_CTRL0_EN, 0);
}

int meson_resample_start(struct meson_resample *rs, unsigned int src,
			 unsigned int in_rate, unsigned int out_rate,
			 unsigned int channels)
{
	int ret;

	if (!rs->data->start)
		return -EOPNOTSUPP;

	mutex_lock(&rs->lock);
	if (rs->running && rs->src != src) {
		ret = -EBUSY;
	} else {
		ret = rs->data->start(rs, src, in_rate, out_rate, channels);
		rs->running = !ret;
		rs->src = src;
	}
	mutex_unlock(&rs->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(meson_resample_start);

void meson_resample_stop(struct meson_resample *rs)
{
	mutex_lock(&rs->lock);
	if (rs->running && rs->data->stop)
		rs->data->stop(rs);
	rs->running = false;
	mutex_unlock(&rs->lock);
}
EXPORT_SYMBOL_GPL(meson_resample_stop);

static struct platform_driver meson_resample_pdrv;

static void meson_resample_put(void *data)
{
	put_device(data);
}

/*
 * The resampler a capture FIFO names with "amlogic,resample = <&rs src>",
 * where src is the FIFO's index in the block's source select. NULL when the
 * FIFO names none. The consumer is linked to the block, so the block cannot
 * unbind under it.
 */
struct meson_resample *devm_meson_resample_get(struct device *dev,
					       unsigned int *src)
{
	struct of_phandle_args args;
	struct platform_device *pdev;
	struct meson_resample *rs = NULL;
	int ret;

	ret = of_parse_phandle_with_fixed_args(dev->of_node, "amlogic,resample",
					       1, 0, &args);
	if (ret == -ENOENT)
		return NULL;
	if (ret)
		return ERR_PTR(ret);

	pdev = of_find_device_by_node(args.np);
	of_node_put(args.np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	ret = devm_add_action_or_reset(dev, meson_resample_put, &pdev->dev);
	if (ret)
		return ERR_PTR(ret);

	device_lock(&pdev->dev);
	if (pdev->dev.driver == &meson_resample_pdrv.driver)
		rs = platform_get_drvdata(pdev);
	if (rs && !device_link_add(dev, &pdev->dev,
				   DL_FLAG_AUTOREMOVE_CONSUMER))
		rs = ERR_PTR(-EINVAL);
	device_unlock(&pdev->dev);

	if (!rs)
		return ERR_PTR(-EPROBE_DEFER);
	if (!IS_ERR(rs))
		*src = args.args[0];

	return rs;
}
EXPORT_SYMBOL_GPL(devm_meson_resample_get);

static int meson_resample_probe(struct platform_device *pdev)
{
	const struct meson_resample_data *data;
	struct device *dev = &pdev->dev;
	struct regmap_config cfg = {
		.reg_bits	= 32,
		.val_bits	= 32,
		.reg_stride	= 4,
		.cache_type	= REGCACHE_NONE,
	};
	struct meson_resample *rs;
	void __iomem *regs;
	unsigned int i, val;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -ENODEV;
	cfg.max_register = data->max_register;
	cfg.readable_reg = data->readable_reg;
	cfg.volatile_reg = data->volatile_reg;
	cfg.precious_reg = data->precious_reg;

	rs = devm_kzalloc(dev, sizeof(*rs), GFP_KERNEL);
	if (!rs)
		return -ENOMEM;
	rs->dev = dev;
	rs->data = data;
	ret = devm_mutex_init(dev, &rs->lock);
	if (ret)
		return ret;

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	/* Held until unbind: see the top of this file */
	rs->pclk = devm_clk_get_enabled(dev, "pclk");
	if (IS_ERR(rs->pclk))
		return dev_err_probe(dev, PTR_ERR(rs->pclk),
				     "failed to get pclk\n");
	rs->clk = devm_clk_get_enabled(dev, "resample");
	if (IS_ERR(rs->clk))
		return dev_err_probe(dev, PTR_ERR(rs->clk),
				     "failed to get resample clock\n");

	rs->map = devm_regmap_init_mmio(dev, regs, &cfg);
	if (IS_ERR(rs->map))
		return dev_err_probe(dev, PTR_ERR(rs->map),
				     "failed to init regmap\n");

	dev_info(dev, "resample clock %lu Hz\n", clk_get_rate(rs->clk));
	for (i = 0; i < data->ndump; i++) {
		ret = regmap_read(rs->map, data->dump[i], &val);
		if (ret)
			return ret;
		dev_info(dev, "reset [0x%03x] = 0x%08x\n", data->dump[i], val);
	}

	/* Set last: a consumer gets the block only once it is usable */
	platform_set_drvdata(pdev, rs);

	return 0;
}

static const struct meson_resample_data g12a_resample_data = {
	.start		= g12a_rsamp_start,
	.stop		= g12a_rsamp_stop,
	.max_register	= G12A_RSAMP_STATUS1,
	.readable_reg	= g12a_rsamp_readable,
	.volatile_reg	= g12a_rsamp_volatile,
	.dump		= g12a_rsamp_dump,
	.ndump		= ARRAY_SIZE(g12a_rsamp_dump),
};

static const struct meson_resample_data sm1_resample_data = {
	.start		= sm1_rsamp_start,
	.stop		= sm1_rsamp_stop,
	.max_register	= RSAMP_SINC_COEF_DATA,
	.readable_reg	= sm1_rsamp_readable,
	.volatile_reg	= sm1_rsamp_volatile,
	.precious_reg	= sm1_rsamp_precious,
	.dump		= sm1_rsamp_dump,
	.ndump		= ARRAY_SIZE(sm1_rsamp_dump),
};

static const struct of_device_id meson_resample_of_match[] = {
	{ .compatible = "amlogic,g12a-resample", .data = &g12a_resample_data },
	{ .compatible = "amlogic,sm1-resample", .data = &sm1_resample_data },
	{}
};
MODULE_DEVICE_TABLE(of, meson_resample_of_match);

static struct platform_driver meson_resample_pdrv = {
	.probe = meson_resample_probe,
	.driver = {
		.name = "meson-resample",
		.of_match_table = meson_resample_of_match,
	},
};
module_platform_driver(meson_resample_pdrv);

MODULE_DESCRIPTION("Amlogic G12A/SM1 audio resampler");
MODULE_LICENSE("GPL");
