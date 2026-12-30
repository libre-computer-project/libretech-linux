// SPDX-License-Identifier: GPL-2.0
/*
 * Amlogic SM1 eARC/ARC receiver.
 *
 * The block has three register regions: CMDC (the eARC discovery and
 * heartbeat state machine), DMAC (the biphase/eARC data decoder feeding
 * TODDR input 11) and TOP (interrupts, analog front end and the RX PLL).
 * At probe the CMDC is started: the analog termination is calibrated,
 * discovery runs and the attended state is reported in debugfs. The capture
 * DAI programs the DMAC and hands IEC958 subframes to the TODDR, the same
 * word layout the AXG SPDIFIN delivers; a stream is refused while neither
 * ARC nor eARC is attended.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dai.h>

/* CMDC region, register index x 4 */
#define CMDC_TOP_CTRL1			(0x001 << 2)
#define  CMDC_TOP_CTRL1_SOFT_RST	GENMASK(4, 1)
#define CMDC_VSM_CTRL0			(0x007 << 2)
#define  VSM_CTRL0_ARC_INITIATED	BIT(27)
#define  VSM_CTRL0_ARC_TERMINATED	BIT(26)
#define  VSM_CTRL0_ARC_ENABLE		BIT(25)
#define  VSM_CTRL0_COMMA_CNT_RST	BIT(19)
#define  VSM_CTRL0_COMMA_CNT_TH		GENMASK(7, 0)
#define CMDC_STATUS0			(0x027 << 2)
#define  CMDC_STATUS0_STATE		GENMASK(2, 0)
#define  CMDC_STATUS0_ARC_ATTENDED	BIT(3)
#define  CMDC_STATUS0_EARC_ATTENDED	BIT(4)
#define CMDC_MAX			(0x02d << 2)

/* DMAC region */
#define DMAC_TOP_CTRL0			(0x000 << 2)
#define  DMAC_TOP_WORK_EN		BIT(31)
#define DMAC_SYNC_CTRL0			(0x001 << 2)
#define  SYNC_CTRL0_WORK_EN		BIT(31)
#define  SYNC_CTRL0_RST_AFIFO_OUT_N	BIT(30)
#define  SYNC_CTRL0_RST_AFIFO_IN_N	BIT(29)
#define DMAC_SAMPLE_CTRL0		(0x003 << 2)
#define  SAMPLE_CTRL0_WORK_EN		BIT(31)
#define DMAC_SAMPLE_CTRL1		(0x004 << 2)
#define DMAC_SAMPLE_CTRL2		(0x005 << 2)
#define DMAC_SAMPLE_CTRL3		(0x006 << 2)
#define DMAC_SAMPLE_CTRL4		(0x007 << 2)
#define DMAC_SPDIFIN_CTRL0		(0x00c << 2)
#define DMAC_SPDIFIN_CTRL1		(0x00d << 2)
#define DMAC_SPDIFIN_CTRL2		(0x00e << 2)
#define DMAC_SPDIFIN_CTRL3		(0x00f << 2)
#define DMAC_UBIT_CTRL0			(0x013 << 2)
#define  UBIT_CTRL0_WORK_EN		BIT(31)
#define DMAC_ERR_CORRECT_CTRL0		(0x016 << 2)
#define  ERR_CORRECT_WORK_EN		BIT(31)
#define  ERR_CORRECT_RST_AFIFO_OUT_N	BIT(29)
#define  ERR_CORRECT_RST_AFIFO_IN_N	BIT(28)
#define DMAC_ANA_RST_CTRL0		(0x018 << 2)
#define DMAC_MAX			(0x02a << 2)

/* DMAC interrupts, vendor selection for SM1 (bit 5 left off) */
#define DMAC_INT_WATCHED		(BIT(17) | BIT(16) | BIT(15) | BIT(7) | \
					 BIT(6) | BIT(4) | BIT(3) | BIT(2) | \
					 BIT(1))
#define DMAC_INT_ALL			GENMASK(17, 0)

#define DMAC_CLK_RATE			500000000

/* TOP region */
#define TOP_DMAC_INT_MASK		(0x001 << 2)
#define TOP_DMAC_INT_PENDING		(0x002 << 2)
#define TOP_CMDC_INT_MASK		(0x003 << 2)
#define TOP_CMDC_INT_PENDING		(0x004 << 2)
#define TOP_ANA_CTRL0			(0x005 << 2)
#define  ANA_CTRL0_EN_D2A		BIT(31)
#define  ANA_CTRL0_RTERM_TRIM		GENMASK(19, 15)
#define TOP_ANA_CTRL1			(0x006 << 2)
#define  ANA_CTRL1_RTERM_CAL		GENMASK(31, 30)
#define TOP_ANA_STAT0			(0x007 << 2)
#define  ANA_STAT0_CAL_DONE		BIT(31)
#define  ANA_STAT0_RTERM		GENMASK(4, 0)
#define TOP_PLL_CTRL0			(0x008 << 2)
#define  PLL_CTRL0_EN			BIT(28)
#define TOP_PLL_CTRL1			(0x009 << 2)
#define TOP_PLL_CTRL2			(0x00a << 2)
#define TOP_PLL_CTRL3			(0x00b << 2)
#define TOP_PLL_STAT0			(0x00c << 2)
#define TOP_MAX				TOP_PLL_STAT0

/* CMDC interrupts the driver watches */
#define CMDC_INT_IDLE2			BIT(15)
#define CMDC_INT_IDLE1			BIT(14)
#define CMDC_INT_DISC2			BIT(13)
#define CMDC_INT_DISC1			BIT(12)
#define CMDC_INT_EARC			BIT(11)
#define CMDC_INT_HB_STATUS		BIT(10)
#define CMDC_INT_LOSTHB			BIT(9)
#define CMDC_INT_TIMEOUT		BIT(8)
#define CMDC_INT_STATUS_CH		BIT(7)
#define CMDC_INT_WATCHED		GENMASK(15, 7)

#define CMDC_CLK_RATE			10000000

struct sm1_earc_rx {
	struct device *dev;
	struct regmap *cmdc;
	struct regmap *dmac;
	struct regmap *top;
	struct clk *pclk;
	struct clk *cmdc_clk;
	struct clk *dmac_clk;
	struct dentry *debugfs;
	struct mutex lock;
	bool enabled;
	bool streaming;
	bool active;
	u32 rterm;
	bool cal_done;
	atomic_t irqs;
	u32 last_pending;
	atomic_t dmac_irqs;
	u32 last_dmac_pending;
	bool arc;
	/* DMAC read back at the last prepare, while its clock ran */
	unsigned int prepares;
	unsigned long snap_clk;
	unsigned int snap[7];
};

static const char * const sm1_earc_rx_state_names[] = {
	"off", "idle1", "idle2", "disc1", "disc2", "earc", "arc", "?",
};

static const struct regmap_config sm1_earc_rx_cmdc_regmap_cfg = {
	.name		= "cmdc",
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= CMDC_MAX,
};

static const struct regmap_config sm1_earc_rx_dmac_regmap_cfg = {
	.name		= "dmac",
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= DMAC_MAX,
};

static const struct regmap_config sm1_earc_rx_top_regmap_cfg = {
	.name		= "top",
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= TOP_MAX,
};

/* Analog front end and RX PLL at power-up, vendor values for SM1. */
static void sm1_earc_rx_ana_init(struct sm1_earc_rx *priv)
{
	regmap_write(priv->top, TOP_ANA_CTRL0,
		     ANA_CTRL0_EN_D2A |
		     0x10 << 24 |	/* cmdcrx_reftrim */
		     0x8 << 20 |	/* idr_trim */
		     0x10 << 15 |	/* rterm_trim */
		     0x4 << 12 |	/* cmdctx_ack_hystrim */
		     0x10 << 7 |	/* cmdctx_ack_reftrim */
		     0x1 << 4 |		/* cmdcrx_rcfilter_sel */
		     0x4 << 0);		/* cmdcrx_hystrim */

	regmap_write(priv->top, TOP_PLL_CTRL3,
		     0x2 << 20 | 0x4 << 16 | BIT(13));
	regmap_write(priv->top, TOP_PLL_CTRL0,
		     BIT(28) |		/* pll_en */
		     0x1 << 23 |	/* dmacrx_sqout_rstn_sel */
		     0x1 << 10);	/* pll_n */
	regmap_write(priv->top, TOP_PLL_CTRL1, 0x1410a8);
	regmap_update_bits(priv->top, TOP_PLL_CTRL2, 0x3, 0x2);
	regmap_write(priv->top, TOP_PLL_CTRL3, 0x20046000);
}

/* Termination resistor calibration; the result replaces the default trim. */
static int sm1_earc_rx_ana_cal(struct sm1_earc_rx *priv)
{
	unsigned int stat;
	int ret;

	regmap_update_bits(priv->top, TOP_ANA_CTRL1, ANA_CTRL1_RTERM_CAL,
			   ANA_CTRL1_RTERM_CAL);
	ret = regmap_read_poll_timeout(priv->top, TOP_ANA_STAT0, stat,
				       stat & ANA_STAT0_CAL_DONE, 20, 20000);
	if (ret) {
		dev_warn(priv->dev, "termination calibration timed out\n");
		return ret;
	}

	priv->rterm = FIELD_GET(ANA_STAT0_RTERM, stat);
	priv->cal_done = true;
	regmap_update_bits(priv->top, TOP_ANA_CTRL0, ANA_CTRL0_RTERM_TRIM,
			   FIELD_PREP(ANA_CTRL0_RTERM_TRIM, priv->rterm));
	return 0;
}

/* Start eARC discovery with ARC as the default attendance. */
static void sm1_earc_rx_cmdc_start(struct sm1_earc_rx *priv)
{
	regmap_write(priv->top, TOP_CMDC_INT_MASK, CMDC_INT_WATCHED);

	regmap_update_bits(priv->cmdc, CMDC_VSM_CTRL0,
			   VSM_CTRL0_ARC_INITIATED | VSM_CTRL0_ARC_TERMINATED |
			   VSM_CTRL0_ARC_ENABLE,
			   VSM_CTRL0_ARC_INITIATED | VSM_CTRL0_ARC_ENABLE);

	regmap_update_bits(priv->cmdc, CMDC_VSM_CTRL0, VSM_CTRL0_COMMA_CNT_RST,
			   VSM_CTRL0_COMMA_CNT_RST);
	regmap_update_bits(priv->cmdc, CMDC_VSM_CTRL0,
			   VSM_CTRL0_COMMA_CNT_RST | VSM_CTRL0_COMMA_CNT_TH,
			   FIELD_PREP(VSM_CTRL0_COMMA_CNT_TH, 0xa));
}

static void sm1_earc_rx_cmdc_stop(struct sm1_earc_rx *priv)
{
	regmap_write(priv->top, TOP_CMDC_INT_MASK, 0);
	regmap_write(priv->top, TOP_DMAC_INT_MASK, 0);
	regmap_update_bits(priv->cmdc, CMDC_VSM_CTRL0,
			   VSM_CTRL0_ARC_INITIATED | VSM_CTRL0_ARC_TERMINATED |
			   VSM_CTRL0_ARC_ENABLE, VSM_CTRL0_ARC_TERMINATED);
	regmap_update_bits(priv->cmdc, CMDC_TOP_CTRL1, CMDC_TOP_CTRL1_SOFT_RST,
			   CMDC_TOP_CTRL1_SOFT_RST);
	regmap_update_bits(priv->cmdc, CMDC_TOP_CTRL1, CMDC_TOP_CTRL1_SOFT_RST, 0);
	regmap_update_bits(priv->top, TOP_ANA_CTRL0, ANA_CTRL0_EN_D2A, 0);
	regmap_update_bits(priv->top, TOP_PLL_CTRL0, PLL_CTRL0_EN, 0);
}

static int sm1_earc_rx_power_up_locked(struct sm1_earc_rx *priv)
{
	int ret;

	if (priv->active)
		return 0;

	ret = clk_set_rate(priv->cmdc_clk, CMDC_CLK_RATE);
	if (ret)
		return ret;
	ret = clk_prepare_enable(priv->cmdc_clk);
	if (ret)
		return ret;

	sm1_earc_rx_ana_init(priv);
	if (!priv->cal_done)
		sm1_earc_rx_ana_cal(priv);
	else
		regmap_update_bits(priv->top, TOP_ANA_CTRL0,
				   ANA_CTRL0_RTERM_TRIM,
				   FIELD_PREP(ANA_CTRL0_RTERM_TRIM,
					      priv->rterm));
	sm1_earc_rx_cmdc_start(priv);
	priv->active = true;
	return 0;
}

static void sm1_earc_rx_power_down_locked(struct sm1_earc_rx *priv)
{
	if (!priv->active)
		return;

	sm1_earc_rx_cmdc_stop(priv);
	clk_disable_unprepare(priv->cmdc_clk);
	priv->active = false;
}

/* Data path set-up, vendor values for SM1 (no unstable tick, one channel pair). */
static void sm1_earc_rx_dmac_init(struct sm1_earc_rx *priv)
{
	unsigned int c32 = DMAC_CLK_RATE / (32000 * 64);
	unsigned int c44 = DMAC_CLK_RATE / (44100 * 64);
	unsigned int c48 = DMAC_CLK_RATE / (48000 * 64);
	unsigned int c88 = DMAC_CLK_RATE / (88200 * 64);
	unsigned int c96 = DMAC_CLK_RATE / (96000 * 64);
	unsigned int c176 = DMAC_CLK_RATE / (176400 * 64);
	unsigned int c192 = DMAC_CLK_RATE / (192000 * 64);

	regmap_update_bits(priv->top, TOP_DMAC_INT_MASK, DMAC_INT_ALL,
			   DMAC_INT_WATCHED);

	regmap_write(priv->dmac, DMAC_SYNC_CTRL0,
		     BIT(16) |		/* ana_buf_data_sel_en */
		     0x3 << 12 |	/* ana_buf_data_sel */
		     0x7 << 8 |		/* ana_clr_cnt */
		     0x7 << 4);		/* ana_set_cnt */
	regmap_write(priv->dmac, DMAC_UBIT_CTRL0,
		     47 << 16 |		/* fifo_thd */
		     BIT(12) |		/* user_lr */
		     29);		/* data_bit */
	regmap_write(priv->dmac, DMAC_ANA_RST_CTRL0, BIT(31) | 2000);

	/* Biphase sample-rate detection, counted in DMAC clock ticks. */
	regmap_write(priv->dmac, DMAC_SAMPLE_CTRL0, DMAC_CLK_RATE / 10000);
	regmap_write(priv->dmac, DMAC_SAMPLE_CTRL1,
		     (3 * (c32 + c44) >> 1) << 20 |
		     (3 * (c44 + c48) >> 1) << 10 |
		     (3 * (c48 + c88) >> 1));
	regmap_write(priv->dmac, DMAC_SAMPLE_CTRL2,
		     (3 * (c88 + c96) >> 1) << 20 |
		     (3 * (c96 + c176) >> 1) << 10 |
		     (3 * (c176 + c192) >> 1));
	regmap_write(priv->dmac, DMAC_SAMPLE_CTRL3,
		     (c32 >> 1) << 24 | (c44 >> 1) << 16 |
		     (c48 >> 1) << 8 | (c88 >> 1));
	regmap_write(priv->dmac, DMAC_SAMPLE_CTRL4,
		     (c96 >> 1) << 24 | (c176 >> 1) << 16 | (c192 >> 1) << 8);

	regmap_write(priv->dmac, DMAC_SPDIFIN_CTRL0,
		     BIT(31) |		/* work_en */
		     BIT(25) |		/* findpapb_en */
		     BIT(24) |		/* nonpcm2pcm_th enable */
		     0xfff << 12 |	/* nonpcm2pcm_th */
		     BIT(2));		/* check_parity */
	regmap_write(priv->dmac, DMAC_SPDIFIN_CTRL2,
		     BIT(16) | BIT(15) |	/* auto clear compressed mode */
		     BIT(14) |		/* earc_auto */
		     BIT(13) |		/* earcin_papb_lr */
		     BIT(12) |		/* earcin_check_papb */
		     19 << 4);		/* earc_papb_msb */
	regmap_write(priv->dmac, DMAC_SPDIFIN_CTRL3,
		     0xec37 << 16 |	/* earc_pa_value */
		     0x5a5a);		/* earc_pb_value */
}

/* Channel-status mute check: eARC only. */
static void sm1_earc_rx_mute_block(struct sm1_earc_rx *priv, bool en)
{
	regmap_update_bits(priv->dmac, DMAC_SPDIFIN_CTRL1, 0x7fff << 9,
			   0x500 << 12 |	/* threshold */
			   0x4 << 9);		/* tick, 1 ms */
	regmap_update_bits(priv->dmac, DMAC_SPDIFIN_CTRL2, 0x7fff << 17,
			   0x2 << 19 | en << 17);
}

static void sm1_earc_rx_dmac_enable(struct sm1_earc_rx *priv, bool en)
{
	unsigned int rst_sync = SYNC_CTRL0_RST_AFIFO_OUT_N |
				SYNC_CTRL0_RST_AFIFO_IN_N;
	unsigned int rst_err = ERR_CORRECT_RST_AFIFO_OUT_N |
			       ERR_CORRECT_RST_AFIFO_IN_N;

	regmap_update_bits(priv->dmac, DMAC_SYNC_CTRL0, rst_sync,
			   en ? rst_sync : 0);
	regmap_update_bits(priv->dmac, DMAC_ERR_CORRECT_CTRL0, rst_err,
			   en ? rst_err : 0);

	if (priv->arc) {
		sm1_earc_rx_mute_block(priv, false);
		regmap_update_bits(priv->dmac, DMAC_SAMPLE_CTRL0,
				   SAMPLE_CTRL0_WORK_EN,
				   en ? SAMPLE_CTRL0_WORK_EN : 0);
		regmap_write(priv->dmac, DMAC_SYNC_CTRL0, 0);
	} else {
		sm1_earc_rx_mute_block(priv, true);
		regmap_update_bits(priv->dmac, DMAC_SYNC_CTRL0,
				   SYNC_CTRL0_WORK_EN,
				   en ? SYNC_CTRL0_WORK_EN : 0);
	}

	regmap_update_bits(priv->dmac, DMAC_UBIT_CTRL0, UBIT_CTRL0_WORK_EN,
			   en ? UBIT_CTRL0_WORK_EN : 0);
	regmap_update_bits(priv->dmac, DMAC_ERR_CORRECT_CTRL0,
			   ERR_CORRECT_WORK_EN, en ? ERR_CORRECT_WORK_EN : 0);
	regmap_update_bits(priv->dmac, DMAC_TOP_CTRL0, DMAC_TOP_WORK_EN,
			   en ? DMAC_TOP_WORK_EN : 0);
}

static irqreturn_t sm1_earc_rx_irq(int irq, void *data)
{
	struct sm1_earc_rx *priv = data;
	unsigned int pending, dmac_pending, status;

	regmap_read(priv->top, TOP_CMDC_INT_PENDING, &pending);
	regmap_read(priv->top, TOP_DMAC_INT_PENDING, &dmac_pending);
	if (!pending && !dmac_pending)
		return IRQ_NONE;

	if (pending) {
		regmap_write(priv->top, TOP_CMDC_INT_PENDING, pending);
		atomic_inc(&priv->irqs);
		priv->last_pending = pending;
		regmap_read(priv->cmdc, CMDC_STATUS0, &status);
		dev_dbg(priv->dev, "cmdc irq %#x, state %s\n", pending,
			sm1_earc_rx_state_names[FIELD_GET(CMDC_STATUS0_STATE,
							  status)]);
	}

	if (dmac_pending) {
		regmap_write(priv->top, TOP_DMAC_INT_PENDING, dmac_pending);
		atomic_inc(&priv->dmac_irqs);
		priv->last_dmac_pending = dmac_pending;
		dev_dbg(priv->dev, "dmac irq %#x\n", dmac_pending);
	}

	return IRQ_HANDLED;
}

static int sm1_earc_rx_dai_startup(struct snd_pcm_substream *substream,
				   struct snd_soc_dai *dai)
{
	struct sm1_earc_rx *priv = snd_soc_dai_get_drvdata(dai);
	int ret;

	mutex_lock(&priv->lock);
	ret = sm1_earc_rx_power_up_locked(priv);
	if (ret) {
		mutex_unlock(&priv->lock);
		return ret;
	}
	priv->streaming = true;
	mutex_unlock(&priv->lock);

	ret = clk_set_rate(priv->dmac_clk, DMAC_CLK_RATE);
	if (ret) {
		dev_err(dai->dev, "dmac clock rate: %d\n", ret);
		goto err_power;
	}

	ret = clk_prepare_enable(priv->dmac_clk);
	if (ret)
		goto err_power;

	return 0;

err_power:
	mutex_lock(&priv->lock);
	priv->streaming = false;
	if (!priv->enabled)
		sm1_earc_rx_power_down_locked(priv);
	mutex_unlock(&priv->lock);
	return ret;
}

static void sm1_earc_rx_dai_shutdown(struct snd_pcm_substream *substream,
				     struct snd_soc_dai *dai)
{
	struct sm1_earc_rx *priv = snd_soc_dai_get_drvdata(dai);

	regmap_update_bits(priv->top, TOP_DMAC_INT_MASK, DMAC_INT_ALL, 0);
	clk_disable_unprepare(priv->dmac_clk);

	mutex_lock(&priv->lock);
	priv->streaming = false;
	if (!priv->enabled)
		sm1_earc_rx_power_down_locked(priv);
	mutex_unlock(&priv->lock);
}

static int sm1_earc_rx_dai_prepare(struct snd_pcm_substream *substream,
				   struct snd_soc_dai *dai)
{
	struct sm1_earc_rx *priv = snd_soc_dai_get_drvdata(dai);
	unsigned int status;

	sm1_earc_rx_dmac_init(priv);

	priv->prepares++;
	priv->snap_clk = clk_get_rate(priv->dmac_clk);
	regmap_read(priv->top, TOP_DMAC_INT_MASK, &priv->snap[0]);
	regmap_read(priv->dmac, DMAC_SYNC_CTRL0, &priv->snap[1]);
	regmap_read(priv->dmac, DMAC_UBIT_CTRL0, &priv->snap[2]);
	regmap_read(priv->dmac, DMAC_ANA_RST_CTRL0, &priv->snap[3]);
	regmap_read(priv->dmac, DMAC_SAMPLE_CTRL0, &priv->snap[4]);
	regmap_read(priv->dmac, DMAC_SPDIFIN_CTRL0, &priv->snap[5]);
	regmap_read(priv->dmac, DMAC_SPDIFIN_CTRL3, &priv->snap[6]);

	regmap_read(priv->cmdc, CMDC_STATUS0, &status);
	if (status & CMDC_STATUS0_EARC_ATTENDED) {
		priv->arc = false;
	} else if (status & CMDC_STATUS0_ARC_ATTENDED) {
		priv->arc = true;
	} else {
		dev_err(dai->dev, "no ARC or eARC source attended (%s)\n",
			sm1_earc_rx_state_names[FIELD_GET(CMDC_STATUS0_STATE,
							  status)]);
		return -ENOTCONN;
	}

	dev_dbg(dai->dev, "%s attended\n", priv->arc ? "ARC" : "eARC");
	return 0;
}

static int sm1_earc_rx_dai_trigger(struct snd_pcm_substream *substream,
				   int cmd, struct snd_soc_dai *dai)
{
	struct sm1_earc_rx *priv = snd_soc_dai_get_drvdata(dai);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		sm1_earc_rx_dmac_enable(priv, true);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		sm1_earc_rx_dmac_enable(priv, false);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct snd_soc_dai_ops sm1_earc_rx_dai_ops = {
	.startup	= sm1_earc_rx_dai_startup,
	.shutdown	= sm1_earc_rx_dai_shutdown,
	.prepare	= sm1_earc_rx_dai_prepare,
	.trigger	= sm1_earc_rx_dai_trigger,
};

static struct snd_soc_dai_driver sm1_earc_rx_dai_drv = {
	.name = "EARC RX",
	.capture = {
		.stream_name	= "Capture",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_32000 |
				  SNDRV_PCM_RATE_44100 |
				  SNDRV_PCM_RATE_48000 |
				  SNDRV_PCM_RATE_88200 |
				  SNDRV_PCM_RATE_96000 |
				  SNDRV_PCM_RATE_176400 |
				  SNDRV_PCM_RATE_192000,
		.formats	= SNDRV_PCM_FMTBIT_IEC958_SUBFRAME_LE,
	},
	.ops = &sm1_earc_rx_dai_ops,
};

static int sm1_earc_rx_enable_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct sm1_earc_rx *priv = snd_soc_component_get_drvdata(c);

	mutex_lock(&priv->lock);
	ucontrol->value.integer.value[0] = priv->enabled;
	mutex_unlock(&priv->lock);
	return 0;
}

static int sm1_earc_rx_enable_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct sm1_earc_rx *priv = snd_soc_component_get_drvdata(c);
	bool on = ucontrol->value.integer.value[0];
	int ret = 0;

	mutex_lock(&priv->lock);
	if (priv->enabled == on) {
		mutex_unlock(&priv->lock);
		return 0;
	}
	if (on) {
		ret = sm1_earc_rx_power_up_locked(priv);
		if (!ret)
			priv->enabled = true;
	} else {
		priv->enabled = false;
		if (!priv->streaming)
			sm1_earc_rx_power_down_locked(priv);
	}
	mutex_unlock(&priv->lock);
	return ret ? ret : 1;
}

static const struct snd_kcontrol_new sm1_earc_rx_controls[] = {
	SOC_SINGLE_BOOL_EXT("eARC RX Enable Switch", 0,
			    sm1_earc_rx_enable_get, sm1_earc_rx_enable_put),
};

static const struct snd_soc_component_driver sm1_earc_rx_component_drv = {
	.name		= "sm1-earc-rx",
	.controls	= sm1_earc_rx_controls,
	.num_controls	= ARRAY_SIZE(sm1_earc_rx_controls),
};

static int sm1_earc_rx_state_show(struct seq_file *s, void *unused)
{
	struct sm1_earc_rx *priv = s->private;
	unsigned int status = 0, ana = 0, pll = 0;
	bool active;

	mutex_lock(&priv->lock);
	active = priv->active;
	if (active)
		regmap_read(priv->cmdc, CMDC_STATUS0, &status);
	regmap_read(priv->top, TOP_ANA_CTRL0, &ana);
	regmap_read(priv->top, TOP_PLL_STAT0, &pll);
	mutex_unlock(&priv->lock);

	seq_printf(s, "powered: %s\n", active ? "on" : "off");
	seq_printf(s, "state: %s\n",
		   active ? sm1_earc_rx_state_names[FIELD_GET(CMDC_STATUS0_STATE, status)] : "off");
	seq_printf(s, "status0: %#010x\n", status);
	seq_printf(s, "attended: %s\n",
		   !active ? "none" :
		   (status & CMDC_STATUS0_EARC_ATTENDED) ? "earc" :
		   (status & CMDC_STATUS0_ARC_ATTENDED) ? "arc" : "none");
	seq_printf(s, "rterm_cal: %s %u\n", priv->cal_done ? "done" : "pending",
		   priv->rterm);
	seq_printf(s, "ana_ctrl0: %#010x\n", ana);
	seq_printf(s, "pll_stat0: %#010x\n", pll);
	seq_printf(s, "cmdc_irqs: %d last_pending: %#x\n",
		   atomic_read(&priv->irqs), priv->last_pending);

	seq_printf(s, "dmac_irqs: %d last_pending: %#x\n",
		   atomic_read(&priv->dmac_irqs), priv->last_dmac_pending);
	seq_printf(s, "dmac_prepares: %u\n", priv->prepares);
	seq_printf(s, "dmac_at_prepare: clk %lu int_mask %#010x sync_ctrl0 %#010x ubit_ctrl0 %#010x ana_rst_ctrl0 %#010x sample_ctrl0 %#010x spdifin_ctrl0 %#010x spdifin_ctrl3 %#010x\n",
		   priv->snap_clk, priv->snap[0], priv->snap[1], priv->snap[2],
		   priv->snap[3], priv->snap[4], priv->snap[5], priv->snap[6]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sm1_earc_rx_state);

static struct regmap *sm1_earc_rx_map(struct platform_device *pdev,
				      const char *name,
				      const struct regmap_config *cfg)
{
	void __iomem *base = devm_platform_ioremap_resource_byname(pdev, name);

	if (IS_ERR(base))
		return ERR_CAST(base);
	return devm_regmap_init_mmio(&pdev->dev, base, cfg);
}

static void sm1_earc_rx_disable(void *data)
{
	struct sm1_earc_rx *priv = data;

	mutex_lock(&priv->lock);
	sm1_earc_rx_power_down_locked(priv);
	mutex_unlock(&priv->lock);
}

static int sm1_earc_rx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sm1_earc_rx *priv;
	int irq, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->dev = dev;
	mutex_init(&priv->lock);
	platform_set_drvdata(pdev, priv);

	priv->cmdc = sm1_earc_rx_map(pdev, "cmdc", &sm1_earc_rx_cmdc_regmap_cfg);
	if (IS_ERR(priv->cmdc))
		return dev_err_probe(dev, PTR_ERR(priv->cmdc), "cmdc region\n");
	priv->dmac = sm1_earc_rx_map(pdev, "dmac", &sm1_earc_rx_dmac_regmap_cfg);
	if (IS_ERR(priv->dmac))
		return dev_err_probe(dev, PTR_ERR(priv->dmac), "dmac region\n");
	priv->top = sm1_earc_rx_map(pdev, "top", &sm1_earc_rx_top_regmap_cfg);
	if (IS_ERR(priv->top))
		return dev_err_probe(dev, PTR_ERR(priv->top), "top region\n");

	priv->pclk = devm_clk_get_enabled(dev, "pclk");
	if (IS_ERR(priv->pclk))
		return dev_err_probe(dev, PTR_ERR(priv->pclk), "pclk\n");

	priv->cmdc_clk = devm_clk_get(dev, "cmdc");
	if (IS_ERR(priv->cmdc_clk))
		return dev_err_probe(dev, PTR_ERR(priv->cmdc_clk), "cmdc clock\n");

	priv->dmac_clk = devm_clk_get(dev, "dmac");
	if (IS_ERR(priv->dmac_clk))
		return dev_err_probe(dev, PTR_ERR(priv->dmac_clk), "dmac clock\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	/*
	 * Keep the analog front end, RX PLL, and CMDC clock off at probe so
	 * HDMI pins 14/19 stay unpowered until eARC RX is enabled via the
	 * mixer switch or a capture stream is opened.
	 */
	regmap_write(priv->top, TOP_CMDC_INT_MASK, 0);
	regmap_write(priv->top, TOP_CMDC_INT_PENDING, 0xffffffff);
	regmap_write(priv->top, TOP_DMAC_INT_MASK, 0);
	regmap_write(priv->top, TOP_DMAC_INT_PENDING, 0xffffffff);
	regmap_update_bits(priv->top, TOP_ANA_CTRL0, ANA_CTRL0_EN_D2A, 0);
	regmap_update_bits(priv->top, TOP_PLL_CTRL0, PLL_CTRL0_EN, 0);

	ret = devm_request_threaded_irq(dev, irq, NULL, sm1_earc_rx_irq,
					IRQF_ONESHOT, dev_name(dev), priv);
	if (ret)
		return dev_err_probe(dev, ret, "irq\n");

	ret = devm_add_action_or_reset(dev, sm1_earc_rx_disable, priv);
	if (ret)
		return ret;

	priv->debugfs = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("state", 0444, priv->debugfs, priv,
			    &sm1_earc_rx_state_fops);

	ret = devm_snd_soc_register_component(dev, &sm1_earc_rx_component_drv,
					      &sm1_earc_rx_dai_drv, 1);
	if (ret) {
		debugfs_remove_recursive(priv->debugfs);
		return dev_err_probe(dev, ret, "component\n");
	}

	dev_info(dev, "eARC/ARC receiver ready (powered off until enabled)\n");
	return 0;
}

static void sm1_earc_rx_remove(struct platform_device *pdev)
{
	struct sm1_earc_rx *priv = platform_get_drvdata(pdev);

	debugfs_remove_recursive(priv->debugfs);
}

static const struct of_device_id sm1_earc_rx_of_match[] = {
	{ .compatible = "amlogic,sm1-earc-rx" },
	{}
};
MODULE_DEVICE_TABLE(of, sm1_earc_rx_of_match);

static struct platform_driver sm1_earc_rx_pdrv = {
	.probe = sm1_earc_rx_probe,
	.remove = sm1_earc_rx_remove,
	.driver = {
		.name = "sm1-earc-rx",
		.of_match_table = sm1_earc_rx_of_match,
	},
};
module_platform_driver(sm1_earc_rx_pdrv);

MODULE_DESCRIPTION("Amlogic SM1 eARC/ARC receiver");
MODULE_LICENSE("GPL");
