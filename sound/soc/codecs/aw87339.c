// SPDX-License-Identifier: GPL-2.0
/*
 * aw87339.c -- Awinic AW87339 monaural analog-input Class-K speaker amplifier
 *
 * The AW87339 is the speaker amplifier of the UMIDIGI F3 phone (MT8183 /
 * Helio P70): on &i2c3 at 0x58, its reset on a GPIO, and its audio an ANALOG
 * input -- on the F3 the MT6358 codec's line output. It has no digital audio
 * port. The stock kernel turns it on from the codec's speaker path
 * (Ext_Speaker_Amp_Set() -> AudDrv_GPIO_EXTAMP_Select() -> aw87339_audio_kspk(),
 * alongside Speaker_Amp_Change() powering the MT6358 line-out driver), and the
 * only control it exercises over I2C is the mode register plus a fixed config
 * table. So this is an auxiliary component: an input pin the card routes from
 * the codec's line output, an amplifier stage that sends the table when the
 * path powers up, and the "Speaker" output.
 *
 * Everything known about the silicon here comes from the phone's stock kernel
 * (UMIDIGI_F3_V1-0_20231227, read statically: its symbols are in Image and the
 * register traffic was recovered from it) and from the four
 * mode-config blobs in the stock /vendor/firmware. The stock function names
 * are quoted beside each claim so a reader can check it there:
 *
 *   probe          aw87339_i2c_probe()
 *   presence test  aw87339_read_chipid()   -- reg 0x00 must read 0x39
 *   power up       aw87339_hw_on()         -- reset high, settle, hwen = 1
 *   power down     aw87339_hw_off()        -- reset low, settle, hwen = 0
 *   hard reset     aw87339_hw_reset()      -- reset low, settle, high, settle
 *   speaker mode   aw87339_audio_kspk()   -- the 14 pairs of aw87339_kspk.bin
 *   receiver mode  aw87339_audio_drcv()   -- ditto aw87339_drcv.bin
 *   off            aw87339_audio_off()    -- reg 0x01 = 0x00, then hw_off()
 *
 * What is deliberately NOT reproduced: the stock driver loads its register
 * table with request_firmware() of aw87339_kspk.bin, and reads its reset pin
 * with of_get_named_gpio_flags(). The speaker table is small, fixed and known
 * byte-for-byte, so it is built in here (and can be overridden from DT); no
 * firmware file is needed, and the amp is usable on a rootless first boot. The
 * silicon is known only as far as that driver uses it.
 *
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <sound/pcm.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

/*
 * Register offsets are the ones the stock driver writes. Nothing outside
 * 0x00..0x0a and 0x62..0x64 appears in any stock config blob, so the map is
 * bounded where the blobs end.
 */
#define AW87339_REG_CHIP_ID	0x00
#define AW87339_REG_MODE	0x01
#define AW87339_REG_MAX		0x64

/* aw87339_read_chipid() compares reg 0x00 against this, over five tries. */
#define AW87339_CHIP_ID		0x39

/*
 * The value reg 0x01 carries in each mode: the LAST byte pair of the stock
 * config blob of that name. The first pair of the same blob is reg 0x01 as
 * well, with a lower value (0x06 speaker, 0x02 receiver), so the blob arms the
 * chip and then commits it -- both writes are sent, in blob order. The bit
 * meanings are not known; no datasheet for this part is in the tree.
 */
#define AW87339_MODE_OFF	0x00
#define AW87339_MODE_SPK	0x0e
#define AW87339_MODE_RCV	0x0a

/* The stock aw87339_i2c_write() retries a failed write five times. */
#define AW87339_I2C_TRIES	5

/*
 * The settle delay the stock driver puts after every GPIO edge and after every
 * I2C byte. In the image each of those calls carries the same folded
 * immediate, __const_udelay(0x8312b0); the unit of that argument is the 4.14
 * arm64 udelay scaling and has not been converted here, so this is a plain
 * usleep_range generous against any reading of it. The amp is not on a timing
 * critical path, so erring long is the safe direction.
 */
#define AW87339_SETTLE_US	2000

/* The built-in table: the 14 pairs of the stock aw87339_kspk.bin, in order --
 * transcribed from that file as extracted from the phone's stock /vendor
 * partition,
 * which
 * aw87339_audio_kspk() hands to aw87339_i2c_write() pair by
 * pair.
 */
static const struct reg_sequence aw87339_spk_regs[] = {
	{ AW87339_REG_MODE, 0x06 },
	{ 0x02, 0xa3 },
	{ 0x03, 0x06 },
	{ 0x04, 0x05 },
	{ 0x05, 0x10 },
	{ 0x06, 0x07 },
	{ 0x07, 0x52 },
	{ 0x08, 0x06 },
	{ 0x09, 0x08 },
	{ 0x0a, 0x96 },
	{ 0x62, 0x01 },
	{ 0x63, 0x00 },
	{ 0x64, 0x00 },
	{ AW87339_REG_MODE, AW87339_MODE_SPK },
};

struct aw87339_priv {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *reset;
	const struct reg_sequence *regs;
	unsigned int num_regs;
	u8 mode_on;
	bool hwen;
};

static void aw87339_settle(void)
{
	usleep_range(AW87339_SETTLE_US, AW87339_SETTLE_US + 500);
}

/*
 * regmap_write() over I2C issues the same [reg][val] two-byte transfer the
 * stock driver's i2c_smbus_write_byte_data() does; the retry count and the
 * settle delay after each attempt are the stock aw87339_i2c_write()'s.
 */
static int aw87339_reg_write(struct aw87339_priv *priv, u8 reg, u8 val)
{
	int ret = -EIO;
	int i;

	for (i = 0; i < AW87339_I2C_TRIES; i++) {
		ret = regmap_write(priv->regmap, reg, val);
		if (ret == 0)
			break;
		dev_err(priv->dev, "reg 0x%02x = 0x%02x failed (%d), try %d\n",
			reg, val, ret, i + 1);
	}
	aw87339_settle();

	return ret;
}

/*
 * aw87339_hw_on(): drive reset low, settle, then high, settle -- the chip runs
 * with the line high, which is why the DT declares it GPIO_ACTIVE_HIGH and this
 * ends on value 1. The stock hw_on() and hw_reset() are the same four steps
 * (their only difference is that hw_reset() is called with the line already
 * low). The stock driver uses the *_raw_* gpiod helpers, which ignore the DT
 * polarity; the consuming ones are used here, so a board that wires the pin
 * through an inverter is fixed in its DT and not in the driver.
 */
static void aw87339_hw_on(struct aw87339_priv *priv)
{
	gpiod_set_value_cansleep(priv->reset, 0);
	aw87339_settle();
	gpiod_set_value_cansleep(priv->reset, 1);
	aw87339_settle();
	priv->hwen = true;
}

/* aw87339_hw_off(): reset low, settle. */
static void aw87339_hw_off(struct aw87339_priv *priv)
{
	gpiod_set_value_cansleep(priv->reset, 0);
	aw87339_settle();
	priv->hwen = false;
}

/*
 * The power-up sequence as aw87339_audio_kspk() runs it: bring the chip out of
 * reset if it is not already, then send the config table. That function checks
 * a "needs update" flag first and skips the writes when the chip is already in
 * the requested mode; there is no such cache here, so the table goes on every
 * power-up. The stock driver's own aw87339_cfg_work_routine() re-sends it the
 * same way after a config change.
 */
static int aw87339_play(struct aw87339_priv *priv)
{
	unsigned int i;
	int ret;

	if (!priv->hwen)
		aw87339_hw_on(priv);

	for (i = 0; i < priv->num_regs; i++) {
		ret = aw87339_reg_write(priv, priv->regs[i].reg,
					priv->regs[i].def);
		if (ret)
			return ret;
	}

	return aw87339_reg_write(priv, AW87339_REG_MODE, priv->mode_on);
}

/*
 * aw87339_audio_off(): if the chip is up, reg 0x01 = 0, then hw_off(). The GPIO
 * drops either way -- a failed write must not leave the amp powered and pop the
 * speaker -- and the write is skipped when the chip is already in reset, as in
 * the stock function: an amp held in reset answers no I2C, and five retries at
 * the settle delay each would cost 50 ms on every stream stop.
 */
static int aw87339_mute(struct aw87339_priv *priv)
{
	int ret = 0;

	if (priv->hwen)
		ret = aw87339_reg_write(priv, AW87339_REG_MODE, AW87339_MODE_OFF);
	aw87339_hw_off(priv);

	return ret;
}

static int aw87339_enable_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct aw87339_priv *priv = snd_soc_component_get_drvdata(component);

	if (SND_SOC_DAPM_EVENT_ON(event))
		return aw87339_play(priv);

	return aw87339_mute(priv);
}

/*
 * "AW87339 IN" is the analog input; the machine driver routes it from the
 * codec output that feeds it on the board. The amplifier stage sends the table
 * after its input has powered (POST_PMU), so the codec's line driver is already
 * settled when the amp un-mutes, and mutes the amp before the input powers down
 * (PRE_PMD) -- the order the stock driver keeps to avoid a pop.
 */
static const struct snd_soc_dapm_widget aw87339_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("AW87339 IN"),
	SND_SOC_DAPM_OUT_DRV_E("AW87339 Amp", SND_SOC_NOPM, 0, 0, NULL, 0,
			       aw87339_enable_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("Speaker"),
};

static const struct snd_soc_dapm_route aw87339_dapm_routes[] = {
	{ "AW87339 Amp", NULL, "AW87339 IN" },
	{ "Speaker", NULL, "AW87339 Amp" },
};

static const struct snd_soc_component_driver aw87339_component_driver = {
	.dapm_widgets		= aw87339_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(aw87339_dapm_widgets),
	.dapm_routes		= aw87339_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(aw87339_dapm_routes),
};

static const struct regmap_config aw87339_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = AW87339_REG_MAX,
	/*
	 * No cache. The stock driver reads only the chip ID and every other
	 * access is a write; a cached read would let a change the amp makes to
	 * itself (its own fold-back, which the vendor's DRC paths imply) go
	 * unseen.
	 */
	.cache_type = REGCACHE_NONE,
};

/*
 * An optional DT override of the config table, for a board whose amp is driven
 * in one of the stock driver's other modes (the receiver, say). Cells are
 * reg,value pairs in the order to write them.
 *
 *
 */
static int aw87339_parse_reg_init(struct aw87339_priv *priv)
{
	struct device_node *np = priv->dev->of_node;
	struct reg_sequence *regs;
	unsigned int i;
	int count, ret;
	u32 *cells;

	count = of_property_count_u32_elems(np, "awinic,reg-init");
	if (count == -ENODATA || count == -EINVAL || count == 0)
		return 0;				/* absent, or empty: keep the built-in table */
	if (count < 0)
		return count;
	if (count % 2) {
		dev_err(priv->dev, "awinic,reg-init needs an even cell count\n");
		return -EINVAL;
	}

	cells = devm_kcalloc(priv->dev, count, sizeof(*cells), GFP_KERNEL);
	if (!cells)
		return -ENOMEM;

	ret = of_property_read_u32_array(np, "awinic,reg-init", cells, count);
	if (ret) {
		dev_err(priv->dev, "failed to read awinic,reg-init (%d)\n", ret);
		return ret;
	}

	/*
	 * priv->regs is a pointer to const -- the built-in table it otherwise
	 * points at is -- so the table is filled through a local, writable array
	 * and handed over once it is complete.
	 */
	regs = devm_kcalloc(priv->dev, count / 2, sizeof(*regs), GFP_KERNEL);
	if (!regs)
		return -ENOMEM;

	for (i = 0; i < count / 2; i++) {
		regs[i].reg = cells[2 * i];
		regs[i].def = cells[2 * i + 1];
	}
	priv->regs = regs;
	priv->num_regs = count / 2;
	dev_info(priv->dev, "using %u register pairs from awinic,reg-init\n",
		 priv->num_regs);

	return 0;
}

static int aw87339_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct aw87339_priv *priv;
	unsigned int id = 0;
	u32 mode;
	int ret;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->regs = aw87339_spk_regs;
	priv->num_regs = ARRAY_SIZE(aw87339_spk_regs);
	priv->mode_on = AW87339_MODE_SPK;

	/*
	 * The stock DT's "reset-gpio", GPIO 153 on the F3 with flag 0, i.e.
	 * active high. Optional only so the driver still binds on a board that
	 * hard-wires the pin; with no reset the amp silently produces nothing.
	 */
	priv->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(priv->reset))
		return dev_err_probe(dev, PTR_ERR(priv->reset),
				     "failed to get reset GPIO\n");

	priv->regmap = devm_regmap_init_i2c(client, &aw87339_regmap_config);
	if (IS_ERR(priv->regmap))
		return dev_err_probe(dev, PTR_ERR(priv->regmap),
				     "failed to allocate register map\n");

	i2c_set_clientdata(client, priv);

	/* Out of reset for the ID read, then back to the safe level; DAPM owns
	 * the line from here.
	 */
	gpiod_set_value_cansleep(priv->reset, 1);
	aw87339_settle();

	ret = regmap_read(priv->regmap, AW87339_REG_CHIP_ID, &id);
	if (ret < 0) {
		dev_err(dev, "chip ID read failed (%d)\n", ret);
		gpiod_set_value_cansleep(priv->reset, 0);
		return ret;
	}

	/*
	 * aw87339_read_chipid() fails its probe when reg 0x00 is not 0x39. Not
	 * fatal here: this is the first Linux on this hardware, the register
	 * map is untested, and refusing to bind would leave the board with no
	 * sound card at all. Loud, though -- an amplifier of another part
	 * number will not behave as the built-in table assumes.
	 */
	if (id != AW87339_CHIP_ID)
		dev_warn(dev, "chip ID 0x%02x, expected 0x%02x -- continuing\n",
			 id, AW87339_CHIP_ID);

	gpiod_set_value_cansleep(priv->reset, 0);

	/* The commit value of the mode register, for a board driven in a mode
	 * other than the speaker one.
	 */
	if (of_property_read_u32(dev->of_node, "awinic,mode-on-value",
				 &mode) == 0)
		priv->mode_on = mode;

	ret = aw87339_parse_reg_init(priv);
	if (ret)
		return ret;

	return devm_snd_soc_register_component(dev, &aw87339_component_driver,
					       NULL, 0);
}

static const struct of_device_id aw87339_of_match[] = {
	/* The stock F3 DT's spelling, kept so a vendor-derived tree binds. */
	{ .compatible = "awinic,aw87339_pa" },
	{ .compatible = "awinic,aw87339" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw87339_of_match);

static const struct i2c_device_id aw87339_i2c_id[] = {
	{ "aw87339", 0 },
	{ "aw87339_pa", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw87339_i2c_id);

static struct i2c_driver aw87339_i2c_driver = {
	.driver = {
		.name = "aw87339",
		.of_match_table = aw87339_of_match,
	},
	.probe = aw87339_i2c_probe,
	.id_table = aw87339_i2c_id,
};
module_i2c_driver(aw87339_i2c_driver);

MODULE_DESCRIPTION("Awinic AW87339 speaker amplifier");
MODULE_AUTHOR("Gaema AI Engineering");
MODULE_LICENSE("GPL v2");
