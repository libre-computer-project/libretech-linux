// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT8196 DisplayPort transmitter (DP-TX v2), single stream.
 *
 * The MT8196 DP-TX is a different block from the one mtk_dp.c drives: the
 * MAC keeps 16-bit fields in 32-bit words, the PHY sits in a separate range
 * and the lane count and orientation are set in a mux word outside both.
 * Register values are those of the ChromeOS v6.6 driver,
 * drivers/gpu/drm/mediatek/mtk_dp_v2.c; the line numbers in the comments
 * below point into that file.
 *
 * Not supported: MST, DSC, FEC, HDCP, audio, PSR, eDP, SSC. The stream is
 * 8 bpc RGB.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <drm/display/drm_dp.h>
#include <drm/display/drm_dp_helper.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_edid.h>
#include <drm/drm_of.h>
#include <drm/drm_print.h>

/* MAC top (mtk_dp_reg_v2.h) */
#define DPTX_TOP_PWR_STATE		0x2000
#define DPTX_TOP_RESET_AND_PROBE	0x2020
#define DPTX_TOP_IRQ_STATUS		0x2028
#define DPTX_TOP_IRQ_MASK		0x202c
#define DPTX_TOP_IRQ_ENC0		BIT(0)
#define DPTX_TOP_IRQ_TRANS		BIT(1)
#define DPTX_TOP_IRQ_TRANS2		BIT(2)
#define DPTX_TOP_IRQ_ENC1		BIT(3)

/* Encoder; encoder 1 sits DPTX_ENC_OFFSET above encoder 0 */
#define DPTX_ENC_OFFSET			0xa00
#define DPTX_NUM_ENC			2	/* mt8196_dp_data.encoder_num, 6595 */
#define ENC_3000			0x3000
#define ENC_3000_LANE_NUM		GENMASK(1, 0)
#define ENC_3000_MUTE_VAL		BIT(2)
#define ENC_3000_MUTE_SW		BIT(3)
#define ENC_3000_EF_MODE		BIT(4)
#define ENC_3004			0x3004
#define ENC_3004_MN_OVERWRITE		BIT(8)
#define ENC_3004_ENC_RESET		BIT(9)
#define ENC_3004_SDP_RESET		BIT(13)
#define ENC_300C			0x300c
#define ENC_3010_HTOTAL			0x3010
#define ENC_3014_VTOTAL			0x3014
#define ENC_3018_HSTART			0x3018
#define ENC_301C_VSTART			0x301c
#define ENC_3020_HWIDTH			0x3020
#define ENC_3024_VHEIGHT		0x3024
#define ENC_3028_HSYNC			0x3028
#define ENC_302C_VSYNC			0x302c
#define ENC_SYNC_WIDTH			GENMASK(14, 0)
#define ENC_SYNC_POL			BIT(15)
#define ENC_3030			0x3030
#define ENC_3030_MSA_BYPASS		GENMASK(10, 0)
#define ENC_3030_SCAN			GENMASK(14, 13)
#define ENC_3030_PROGRESSIVE		BIT(14)
#define ENC_3034_MISC			0x3034
#define ENC_3038			0x3038
#define ENC_3038_PATTERN_GEN		BIT(11)
#define ENC_303C			0x303c
#define ENC_303C_SRAM_START		GENMASK(5, 0)
#define ENC_303C_TU_ENCODER		BIT(15)
#define ENC_3040_SDP_DOWN_CNT		0x3040
#define ENC_3064_HDE			0x3064
#define ENC_3154_HTOTAL			0x3154
#define ENC_3158_HFP			0x3158
#define ENC_315C_HSW			0x315c
#define ENC_3160_HSTART			0x3160
#define ENC_3164_HDE			0x3164
#define ENC_3168_VTOTAL			0x3168
#define ENC_316C_VFP			0x316c
#define ENC_3170_VSW			0x3170
#define ENC_3174_VSTART			0x3174
#define ENC_3178_VDE			0x3178
#define ENC_303C_DEPTH			GENMASK(10, 8)
#define ENC_303C_FORMAT			GENMASK(14, 12)
#define ENC_304C			0x304c
#define ENC_304C_VBID_MUTE		BIT(2)
#define ENC_304C_SDP_DOWN_NEW_MODE	BIT(7)
#define ENC_30BC			0x30bc
#define ENC_30BC_ASP_HB23_SEL		BIT(15)
#define ENC_312C			0x312c
#define ENC_31C4			0x31c4
#define ENC_31C4_PPS_HW_BYPASS		BIT(11)
#define ENC_31C4_DSC_BYPASS		BIT(13)
#define ENC_31EC			0x31ec
#define ENC_31FC			0x31fc
#define ENC_31FC_DE_LAST_NUM		GENMASK(13, 12)
#define ENC_3300			0x3300
#define ENC_3364			0x3364
#define ENC_3364_DOWN_CNT_HBLANK	GENMASK(11, 0)
#define ENC_3364_FIFO_READ_START	GENMASK(14, 12)
#define ENC_3368			0x3368
#define ENC_336C			0x336c
#define ENC_336C_DSC_EN			BIT(0)
#define ENC_336C_DSC_BYTE_SWAP		BIT(1)
#define ENC_3374			0x3374
#define ENC_3374_ASP_CNT_INIT		GENMASK(11, 0)
#define ENC_3374_ASP_IN_HBLANK		BIT(12)
#define ENC_402C			0x402c

/* Transmitter */
#define TRANS_3400			0x3400
#define TRANS_3400_PATTERN		GENMASK(15, 12)
#define TRANS_3404			0x3404
#define TRANS_3404_SCRAMBLE		BIT(0)
#define TRANS_340C			0x340c
#define TRANS_340C_SW_RESET		BIT(13)
#define TRANS_342C			0x342c
#define TRANS_34A4			0x34a4
#define TRANS_34A4_LANE_NUM		GENMASK(3, 2)
#define TRANS_3540			0x3540
#define TRANS_3540_FEC_EN		BIT(0)
#define TRANS_3540_FEC_CLK_MODE		BIT(3)
#define TRANS_3540_FEC_FIFO_UNDER	GENMASK(11, 8)
#define TRANS_3580			0x3580
#define TRANS_3580_IDLE_PATTERN		GENMASK(11, 8)
#define TRANS_35F0			0x35f0
#define TRANS_35F0_LANES		GENMASK(3, 2)

/* AUX channel and HPD */
#define AUX_3608_HPD_STATUS		0x3608
#define AUX_360C			0x360c
#define AUX_360C_TIMEOUT_THR		GENMASK(12, 8)
#define AUX_360C_SWAP			BIT(15)
#define AUX_3614			0x3614
#define AUX_3614_RX_UI_CNT_THR		GENMASK(6, 0)
#define AUX_3620			0x3620
#define AUX_3620_RX_DATA		GENMASK(7, 0)
#define AUX_3620_RX_FIFO_READ_PULSE	BIT(8)
#define AUX_3620_RD_MODE		BIT(9)
#define AUX_3624			0x3624
#define AUX_3624_REPLY			GENMASK(3, 0)
#define AUX_362C			0x362c
#define AUX_362C_NO_LENGTH		BIT(0)
#define AUX_3630			0x3630
#define AUX_3630_REQUEST_READY		BIT(3)
#define AUX_3634			0x3634
#define AUX_3634_OVER_SAMPLE_RATE	GENMASK(15, 8)
#define AUX_3640			0x3640
#define AUX_3640_400US_TIMEOUT		BIT(0)
#define AUX_3640_EDID_RECV_DONE		BIT(5)
#define AUX_3640_RECV_DONE		BIT(6)
#define AUX_3640_CLEAR_ALL		0x7f
#define AUX_3644			0x3644
#define AUX_3648			0x3648
#define AUX_364C			0x364c
#define AUX_364C_ADDR_MSB		GENMASK(3, 0)
#define AUX_364C_HPD_INT_THD		GENMASK(9, 4)
#define AUX_364C_HPD_STATUS		BIT(15)
#define AUX_3650			0x3650
#define AUX_3650_ACK_DONE		BIT(8)
#define AUX_3650_DATA_NUM		GENMASK(15, 12)
#define AUX_3658			0x3658
#define AUX_3660_HPD_MASK		0x3660
#define AUX_3668_HPD_CLEAR		0x3668
#define AUX_366C			0x366c
#define AUX_366C_XTAL_FREQ		GENMASK(15, 8)
#define AUX_367C			0x367c
#define AUX_367C_HPD_CONN_THD		GENMASK(9, 6)
#define AUX_3680			0x3680
#define AUX_3680_SWAP_TX		BIT(0)
#define AUX_3690			0x3690
#define AUX_3690_RX_REPLY_COMPLETE_MODE	BIT(8)
#define AUX_36A0			0x36a0
#define AUX_3704			0x3704
#define AUX_3704_FIFO_WRITE_TOGGLE	BIT(1)
#define AUX_3704_FIFO_NEW_MODE		BIT(2)
#define AUX_3708_TX_DATA		0x3708
#define AUX_37A0			0x37a0
#define AUX_37A0_HPD_DISC_THD		GENMASK(7, 4)
#define AUX_37C8			0x37c8
#define AUX_37C8_ATOP_EN		BIT(0)

/* HPD events in AUX_3608 (mtk_dp_common.h 33-36) */
#define HPD_CONNECT			BIT(0)
#define HPD_INT_EVENT			BIT(2)
#define HPD_DISCONNECT			BIT(10)

/* PHY: global block and per-lane blocks (mt8196_dp_data, 6591-6592) */
#define PHY_GLB				0x1000
#define PHY_LANE(n)			(0x1100 + (n) * 0x100)
#define PHY_GLB_PLL_CTL_0		0x10
#define PHY_PLL_FORCE_PWR_EN		BIT(0)
#define PHY_PLL_FORCE_PWR_VAL		GENMASK(2, 1)
#define PHY_GLB_PLL_CTL_1		0x14
#define PHY_PLL_SSC_EN			BIT(3)
#define PHY_GLB_SW_RST			0x38
#define PHY_GLB_BIT_RATE		0x3c
#define PHY_GLB_TX_CTL_0		0x44
#define PHY_TX_LANE_EN			GENMASK(7, 4)
#define PHY_GLB_STATUS_02		0x88
#define PHY_BIAS_READY			BIT(0)
#define PHY_LANE_READY(n)		BIT(3 + (n))
#define PHY_LANE_DRIVING_FORCE		0x18
#define PHY_FORCE_SWING_EN		BIT(0)
#define PHY_FORCE_SWING			GENMASK(2, 1)
#define PHY_FORCE_PRE_EN		BIT(4)
#define PHY_FORCE_PRE			GENMASK(6, 5)
#define PHY_LANE_DRIVING_PARAM(n)	(0x38 + ((n) - 3) * 4)
#define PHY_POLL_TIMEOUT_US		10	/* DP_CHECK_PHY_POLLING_TIMEOUT, 105 */

/* PHY mux word (mt8196_dp_data, 6598-6599) */
#define PHY_MUX_FLIP			BIT(18)
#define PHY_MUX_4LANE			BIT(19)

/* MAC power control word in HFRP (mtk_dp_enable_mac_power_v2, 6249-6262) */
#define MAC_PWR_ON			BIT(0)
#define MAC_PWR_ISO			BIT(4)

#define DPTX_MAX_LANES			2	/* mt8196_dp_data.max_lane_count, 6594 */
#define DPTX_HPD_DEBOUNCE_MS		100	/* HPD_DEBOUNCE, 97 */
#define DPTX_SINK_CAP_TRIES		3	/* DP_CHECK_SINK_CAP_TIMEOUT_COUNT, 83 */
#define DPTX_TRAIN_ATTEMPTS		12	/* DP_CTS_RETRAIN_TIMES_14, 93 */
#define DPTX_TRAIN_TRIES		20	/* DP_LT_RETRY_LIMIT, 95 */
#define DPTX_TRAIN_SAME_REQ		5	/* DPTX_TRAIN_MAX_ITERATION, 96 */
#define DPTX_AUX_WAIT_US		20000	/* AUX_WAIT_REPLY_LP_CNT_NUM x 1 us, 80 */
#define DPTX_AUX_NO_REPLY_US		3200	/* AUX_NO_REPLY_WAIT_TIME, 78 */
#define DPTX_AUX_SETTLE_US		20	/* AUX_WRITE_READ_WAIT_TIME, 79 */
#define DPTX_SRAM_READ_START_MAX	8	/* DP_TBC_BUF_READ_START_ADR_THRD, 85 */
#define DPTX_MUTE_SETTLE_MS		100	/* mtk_dp_video_mute_v2, 3300 */

/* video mute in TF-A (mtk_dp_atf_call_v2, 316-327; MTK_DP_SIP_ATF_VIDEO_UNMUTE, 102) */
#define DPTX_SIP_CONTROL		MTK_SIP_SMC_CMD(0x523)
#define DPTX_SIP_VIDEO_UNMUTE		BIT(5)

enum mtk_dptx_regs {
	DPTX_REG_MAC,
	DPTX_REG_PHY,
	DPTX_REG_PHY_MUX,
	DPTX_REG_MAC_PWR,
	DPTX_NUM_REGS,
};

struct mtk_dptx {
	struct device *dev;
	struct drm_bridge bridge;
	struct drm_dp_aux aux;
	void __iomem *regs[DPTX_NUM_REGS];
	struct clk *mux_clk;
	struct clk *ref_clk;
	struct dev_pm_domain_list *pd_list;
	int irq;
	bool broken;
	u8 max_lanes;
	u8 max_rate;

	/* Taken by the hard IRQ: HPD events not yet handled by the work */
	spinlock_t irq_lock;
	u16 hpd_events;
	/* Raw HPD level from the IRQ; aborts AUX and training without the lock */
	bool hpd_low;
	struct delayed_work hpd_work;

	/*
	 * Covers the sink state below, the PHY and every link and stream
	 * register write: plug, unplug, training and the bridge callbacks.
	 */
	struct mutex lock;
	bool hpd_on;
	bool resync;
	bool plugged;
	bool trained;
	u8 rate;
	u8 lanes;
	u8 sink_count;
	u8 dpcd[DP_RECEIVER_CAP_SIZE];
	/* the CRTC has enabled the bridge (holds a runtime PM reference) */
	bool enabled;
	/* the stream is running on the link */
	bool video_on;
	struct drm_display_mode mode;
};

static inline struct mtk_dptx *bridge_to_dptx(struct drm_bridge *b)
{
	return container_of(b, struct mtk_dptx, bridge);
}

static u32 mtk_dptx_read(struct mtk_dptx *dp, u32 off)
{
	return readl(dp->regs[DPTX_REG_MAC] + off);
}

static void mtk_dptx_write(struct mtk_dptx *dp, u32 off, u32 val)
{
	writel(val, dp->regs[DPTX_REG_MAC] + off);
}

static void mtk_dptx_update(struct mtk_dptx *dp, u32 off, u32 val, u32 mask)
{
	void __iomem *reg = dp->regs[DPTX_REG_MAC] + off;

	writel((readl(reg) & ~mask) | (val & mask), reg);
}

static void mtk_dptx_enc_update(struct mtk_dptx *dp, int enc, u32 off, u32 val, u32 mask)
{
	mtk_dptx_update(dp, off + enc * DPTX_ENC_OFFSET, val, mask);
}

static u32 mtk_dptx_phy_read(struct mtk_dptx *dp, u32 off)
{
	return readl(dp->regs[DPTX_REG_PHY] + off);
}

static void mtk_dptx_phy_write(struct mtk_dptx *dp, u32 off, u32 val)
{
	writel(val, dp->regs[DPTX_REG_PHY] + off);
}

static void mtk_dptx_phy_update(struct mtk_dptx *dp, u32 off, u32 val, u32 mask)
{
	void __iomem *reg = dp->regs[DPTX_REG_PHY] + off;

	writel((readl(reg) & ~mask) | (val & mask), reg);
}

static void mtk_dptx_mux_update(struct mtk_dptx *dp, u32 val, u32 mask)
{
	void __iomem *reg = dp->regs[DPTX_REG_PHY_MUX];

	writel((readl(reg) & ~mask) | (val & mask), reg);
}

static bool mtk_dptx_hpd_level(struct mtk_dptx *dp)
{
	return mtk_dptx_read(dp, AUX_364C) & AUX_364C_HPD_STATUS;
}

/* ---------------------------------------------------------------- PHY */

/* mtk_dp_phy_set_rate_param_v2, 2845-2872: gear 0..3 for RBR..HBR3 */
static void mtk_dptx_phy_set_rate(struct mtk_dptx *dp, u8 rate)
{
	u32 gear;

	switch (rate) {
	case DP_LINK_BW_1_62:
		gear = 0;
		break;
	case DP_LINK_BW_2_7:
		gear = 1;
		break;
	case DP_LINK_BW_5_4:
		gear = 2;
		break;
	default:
		gear = 3;
		break;
	}
	mtk_dptx_phy_write(dp, PHY_GLB + PHY_GLB_BIT_RATE, gear);
}

/* mtk_dp_phy_set_lane_pwr_v2, 2879-2898: enable lanes top down */
static void mtk_dptx_phy_set_lane_pwr(struct mtk_dptx *dp, u8 lanes)
{
	u32 bmp = 0;
	int i;

	for (i = lanes - 1; i >= 0; i--) {
		bmp |= BIT(i);
		mtk_dptx_phy_update(dp, PHY_GLB + PHY_GLB_TX_CTL_0,
				    FIELD_PREP(PHY_TX_LANE_EN, bmp), PHY_TX_LANE_EN);
	}
}

/* mtk_dp_phy_clear_lane_pwr_v2, 2900-2914 */
static void mtk_dptx_phy_clear_lane_pwr(struct mtk_dptx *dp)
{
	u32 bmp = FIELD_GET(PHY_TX_LANE_EN, mtk_dptx_phy_read(dp, PHY_GLB + PHY_GLB_TX_CTL_0));

	do {
		bmp >>= 1;
		mtk_dptx_phy_update(dp, PHY_GLB + PHY_GLB_TX_CTL_0,
				    FIELD_PREP(PHY_TX_LANE_EN, bmp), PHY_TX_LANE_EN);
	} while (bmp);
}

static void mtk_dptx_phy_wait_ready(struct mtk_dptx *dp, u32 bits)
{
	u32 val;

	if (readl_poll_timeout_atomic(dp->regs[DPTX_REG_PHY] + PHY_GLB + PHY_GLB_STATUS_02,
				      val, (val & bits) == bits, 0, PHY_POLL_TIMEOUT_US))
		dev_warn(dp->dev, "PHY not ready: status %#x, want %#x\n", val, bits);
}

/* mtk_dp_phy_power_on_v2, 2916-2935: TPLL and lanes forced on */
static void mtk_dptx_phy_power_on(struct mtk_dptx *dp)
{
	mtk_dptx_phy_update(dp, PHY_GLB + PHY_GLB_PLL_CTL_0,
			    PHY_PLL_FORCE_PWR_EN, PHY_PLL_FORCE_PWR_EN);
	mtk_dptx_phy_update(dp, PHY_GLB + PHY_GLB_PLL_CTL_0,
			    FIELD_PREP(PHY_PLL_FORCE_PWR_VAL, 3), PHY_PLL_FORCE_PWR_VAL);
	mtk_dptx_phy_wait_ready(dp, PHY_BIAS_READY);
}

/* mtk_dp_phy_power_down_v2, 2937-2953 */
static void mtk_dptx_phy_power_down(struct mtk_dptx *dp)
{
	mtk_dptx_phy_clear_lane_pwr(dp);
	mtk_dptx_phy_update(dp, PHY_GLB + PHY_GLB_PLL_CTL_0,
			    PHY_PLL_FORCE_PWR_EN, PHY_PLL_FORCE_PWR_EN);
	mtk_dptx_phy_update(dp, PHY_GLB + PHY_GLB_PLL_CTL_0,
			    FIELD_PREP(PHY_PLL_FORCE_PWR_VAL, 1), PHY_PLL_FORCE_PWR_VAL);
	mtk_dptx_phy_update(dp, PHY_GLB + PHY_GLB_SW_RST, 0, BIT(1) | BIT(3));
	mtk_dptx_phy_update(dp, PHY_GLB + PHY_GLB_SW_RST, BIT(1) | BIT(3), BIT(1) | BIT(3));
}

/* mtk_dp_swingt_set_pre_emphasis_v2, 3483-3504 */
static void mtk_dptx_phy_set_levels(struct mtk_dptx *dp, int lane, u8 swing, u8 pre)
{
	mtk_dptx_phy_update(dp, PHY_LANE(lane) + PHY_LANE_DRIVING_FORCE,
			    FIELD_PREP(PHY_FORCE_SWING, swing) | FIELD_PREP(PHY_FORCE_PRE, pre),
			    PHY_FORCE_SWING | PHY_FORCE_PRE);
}

/* mtk_dp_phy_reset_swing_pre_v2, 2984-3006 */
static void mtk_dptx_phy_reset_levels(struct mtk_dptx *dp)
{
	int i;

	for (i = 0; i < 4; i++)
		mtk_dptx_phy_update(dp, PHY_LANE(i) + PHY_LANE_DRIVING_FORCE,
				    PHY_FORCE_SWING_EN | PHY_FORCE_PRE_EN,
				    PHY_FORCE_SWING_EN | PHY_FORCE_PRE_EN |
				    PHY_FORCE_SWING | PHY_FORCE_PRE);
}

/*
 * mtk_dp_phy_setting_v2, 3192-3210, with the 4-lane mux (3037-3073), the
 * orientation (3075-3109; rauru has no flip GPIO, the EC's mux flips) and
 * mtk_mt8196_dp_phy_set_param_v2 (3111-3135).
 */
static void mtk_dptx_phy_setting(struct mtk_dptx *dp)
{
	static const u32 driving[] = {
		0x110e0c0a, 0x1212110e, 0x1815, 0x7040200, 0x60300, 0x3,
	};
	int i, n;

	if (dp->max_lanes == 4) {
		mtk_dptx_mux_update(dp, PHY_MUX_4LANE, PHY_MUX_4LANE);
		for (i = 1; i <= 4; i++)
			mtk_dptx_phy_update(dp, 0x100 * i, BIT(12) | BIT(13), BIT(12) | BIT(13));
	} else {
		mtk_dptx_mux_update(dp, 0, PHY_MUX_4LANE);
		for (i = 1; i <= 2; i++)
			mtk_dptx_phy_update(dp, 0x100 * i, BIT(12), BIT(12) | BIT(13));
	}

	mtk_dptx_phy_update(dp, 0x01a0, 0x46, 0xff);
	mtk_dptx_phy_update(dp, 0x02a0, 0x46, 0xff);
	mtk_dptx_phy_update(dp, 0x03a0, 0x47, 0xff);
	mtk_dptx_phy_update(dp, 0x04a0, 0x47, 0xff);
	mtk_dptx_mux_update(dp, 0, PHY_MUX_FLIP);

	mtk_dptx_phy_update(dp, 0x0614, BIT(0), BIT(0));
	mtk_dptx_phy_update(dp, 0x0700, 0, BIT(20));
	for (i = 0; i < 4; i++)
		for (n = 0; n < ARRAY_SIZE(driving); n++)
			mtk_dptx_phy_write(dp, PHY_LANE(i) + PHY_LANE_DRIVING_PARAM(3 + n),
					   driving[n]);

	mtk_dptx_phy_power_on(dp);
}

/* mtk_dp_phy_training_config_v2, 3212-3228; SSC stays off (no ssc_support) */
static void mtk_dptx_phy_config_link(struct mtk_dptx *dp, u8 rate, u8 lanes)
{
	u32 ready = PHY_BIAS_READY;
	int i;

	mtk_dptx_phy_reset_levels(dp);
	mtk_dptx_phy_update(dp, PHY_GLB + PHY_GLB_PLL_CTL_1, 0, PHY_PLL_SSC_EN);
	mtk_dptx_phy_power_down(dp);
	mtk_dptx_phy_set_rate(dp, rate);
	mtk_dptx_phy_power_on(dp);
	mtk_dptx_phy_set_lane_pwr(dp, lanes);
	for (i = 0; i < lanes; i++)
		ready |= PHY_LANE_READY(i);
	mtk_dptx_phy_wait_ready(dp, ready);
}

/* mtk_dp_analog_power_on_v2, 4105-4111 */
static void mtk_dptx_analog_power_on(struct mtk_dptx *dp)
{
	mtk_dptx_update(dp, DPTX_TOP_RESET_AND_PROBE, 0, BIT(4));
	usleep_range(10, 20);
	mtk_dptx_update(dp, DPTX_TOP_RESET_AND_PROBE, BIT(4), BIT(4));
	mtk_dptx_update(dp, DPTX_TOP_PWR_STATE, 0, 0xffff);
}

/* mtk_dp_analog_power_off_v2, 4113-4119 */
static void mtk_dptx_analog_power_off(struct mtk_dptx *dp)
{
	usleep_range(10, 20);
	mtk_dptx_phy_update(dp, 0x0034, 0x4aa, 0xffff);
	mtk_dptx_phy_update(dp, 0x1040, 0, 0xffff);
	mtk_dptx_phy_update(dp, 0x0038, 0x555, 0xffff);
}

/* ---------------------------------------------------------------- MAC */

/* mtk_dp_phy_set_idle_pattern_v2, 3230-3234 */
static void mtk_dptx_set_idle_pattern(struct mtk_dptx *dp, bool on)
{
	mtk_dptx_update(dp, TRANS_3580, on ? TRANS_3580_IDLE_PATTERN : 0, TRANS_3580_IDLE_PATTERN);
}

/* mtk_dp_dsc_disable_v2, 2565-2593: the encoder defaults, 8 bpc RGB */
static void mtk_dptx_enc_defaults(struct mtk_dptx *dp, int enc)
{
	mtk_dptx_enc_update(dp, enc, ENC_31C4, 0, ENC_31C4_PPS_HW_BYPASS);
	mtk_dptx_enc_update(dp, enc, ENC_336C, 0, ENC_336C_DSC_EN);
	mtk_dptx_enc_update(dp, enc, ENC_300C, 0, BIT(9));
	mtk_dptx_enc_update(dp, enc, ENC_303C, FIELD_PREP(ENC_303C_DEPTH, 3), ENC_303C_DEPTH);
	mtk_dptx_enc_update(dp, enc, ENC_303C, 0, ENC_303C_FORMAT);
	mtk_dptx_enc_update(dp, enc, ENC_31FC, 0, ENC_31FC_DE_LAST_NUM);
}

/*
 * mtk_dp_initial_setting_v2, 4019-4050. The cros code clears the DSC
 * bypass bits with the loop variable left at encoder 1; encoder 0 is the one
 * carrying the stream here, so both encoders are cleared.
 */
static void mtk_dptx_initial_setting(struct mtk_dptx *dp)
{
	int enc;

	mtk_dptx_update(dp, DPTX_TOP_PWR_STATE, 3, GENMASK(1, 0));
	mtk_dptx_update(dp, TRANS_342C, 0x68, 0xff);	/* 26 MHz crystal */
	mtk_dptx_update(dp, TRANS_3540, TRANS_3540_FEC_CLK_MODE, TRANS_3540_FEC_CLK_MODE);
	mtk_dptx_update(dp, TRANS_3540, FIELD_PREP(TRANS_3540_FEC_FIFO_UNDER, 2),
			TRANS_3540_FEC_FIFO_UNDER);

	for (enc = 0; enc < DPTX_NUM_ENC; enc++) {
		mtk_dptx_enc_update(dp, enc, ENC_31EC, BIT(4), BIT(4));
		mtk_dptx_enc_update(dp, enc, ENC_304C, 0, BIT(8));
		mtk_dptx_enc_update(dp, enc, ENC_304C, BIT(3), BIT(3));
		mtk_dptx_enc_update(dp, enc, ENC_31C4, 0,
				    ENC_31C4_PPS_HW_BYPASS | ENC_31C4_DSC_BYPASS);
		mtk_dptx_enc_update(dp, enc, ENC_336C, 0, ENC_336C_DSC_BYTE_SWAP);
	}
}

/* mtk_dp_aux_setting_v2, 839-879; no AUX swap on MT8196 */
static void mtk_dptx_aux_setting(struct mtk_dptx *dp)
{
	mtk_dptx_update(dp, AUX_360C, 0, AUX_360C_SWAP);
	mtk_dptx_update(dp, AUX_3680, 0, AUX_3680_SWAP_TX);
	mtk_dptx_update(dp, AUX_360C, 0x1d0c, AUX_360C_TIMEOUT_THR);
	mtk_dptx_update(dp, AUX_3658, 0, BIT(0));
	mtk_dptx_update(dp, AUX_36A0, 0xfffc, 0xffff);
	mtk_dptx_update(dp, AUX_3634, FIELD_PREP(AUX_3634_OVER_SAMPLE_RATE, 0x19),
			AUX_3634_OVER_SAMPLE_RATE);
	mtk_dptx_update(dp, AUX_3614, 0x0d, AUX_3614_RX_UI_CNT_THR);
	mtk_dptx_update(dp, AUX_37C8, AUX_37C8_ATOP_EN, AUX_37C8_ATOP_EN);
	mtk_dptx_update(dp, AUX_3690, AUX_3690_RX_REPLY_COMPLETE_MODE,
			AUX_3690_RX_REPLY_COMPLETE_MODE);
	mtk_dptx_update(dp, AUX_367C, FIELD_PREP(AUX_367C_HPD_CONN_THD, 5),
			AUX_367C_HPD_CONN_THD);
	mtk_dptx_update(dp, AUX_37A0, FIELD_PREP(AUX_37A0_HPD_DISC_THD, 5),
			AUX_37A0_HPD_DISC_THD);
}

/* mtk_dp_digital_setting_v2, 4068-4096, with the encoder reset (4052-4066) */
static void mtk_dptx_digital_setting(struct mtk_dptx *dp, int enc)
{
	/* audio HB2/HB3 off: HB3 = 2 channels (1), HB2 = 0 (1581-1594) */
	mtk_dptx_enc_update(dp, enc, ENC_30BC, 0, ENC_30BC_ASP_HB23_SEL);
	mtk_dptx_enc_update(dp, enc, ENC_312C, 0x0100, 0xffff);
	mtk_dptx_enc_update(dp, enc, ENC_304C, 0, ENC_304C_SDP_DOWN_NEW_MODE);
	mtk_dptx_enc_update(dp, enc, ENC_3374, ENC_3374_ASP_IN_HBLANK, ENC_3374_ASP_IN_HBLANK);
	mtk_dptx_enc_update(dp, enc, ENC_304C, 0, ENC_304C_VBID_MUTE);
	mtk_dptx_enc_update(dp, enc, ENC_303C, 0, ENC_303C_FORMAT);
	mtk_dptx_enc_update(dp, enc, ENC_303C, FIELD_PREP(ENC_303C_DEPTH, 3), ENC_303C_DEPTH);
	mtk_dptx_enc_update(dp, enc, ENC_3368,
			    BIT(15) | (4 << 12) | (1 << 8) | (1 << 4) | 1, 0xffffffff);

	mtk_dptx_enc_update(dp, enc, ENC_3004, ENC_3004_ENC_RESET, ENC_3004_ENC_RESET);
	usleep_range(1000, 1100);
	mtk_dptx_enc_update(dp, enc, ENC_3004, 0, ENC_3004_ENC_RESET);
}

/* mtk_dp_hpd_detect_setting_v2, 3978-3994 */
static void mtk_dptx_hpd_setting(struct mtk_dptx *dp)
{
	mtk_dptx_update(dp, AUX_366C, FIELD_PREP(AUX_366C_XTAL_FREQ, 0x68), AUX_366C_XTAL_FREQ);
	mtk_dptx_update(dp, AUX_364C, FIELD_PREP(AUX_364C_HPD_INT_THD, 0x32),
			AUX_364C_HPD_INT_THD);
}

/* mtk_dp_hpd_interrupt_enable_v2, 3962-3976 */
static void mtk_dptx_hpd_irq_enable(struct mtk_dptx *dp, bool on)
{
	mtk_dptx_update(dp, DPTX_TOP_IRQ_MASK, DPTX_TOP_IRQ_TRANS | DPTX_TOP_IRQ_ENC0,
			DPTX_TOP_IRQ_TRANS | DPTX_TOP_IRQ_ENC0);
	if (on)
		mtk_dptx_update(dp, AUX_3660_HPD_MASK, 0,
				HPD_DISCONNECT | HPD_CONNECT | HPD_INT_EVENT);
	else
		mtk_dptx_update(dp, AUX_3660_HPD_MASK, 0xffff, 0xffff);
}

/*
 * mtk_dp_init_port_v2, 4121-4145, MAC part only: HPD and AUX. This runs at
 * every runtime resume, with no sink and possibly with USB3 running on the
 * same Type-C port, so it writes no PHY or PHY-mux register. The PHY part
 * of init_port (mtk_dp_phy_setting_v2) is done in mtk_dptx_plug().
 */
static void mtk_dptx_init_mac(struct mtk_dptx *dp)
{
	int enc;

	mtk_dptx_set_idle_pattern(dp, true);
	mtk_dptx_update(dp, TRANS_3540, 0, TRANS_3540_FEC_EN);
	for (enc = 0; enc < DPTX_NUM_ENC; enc++)
		mtk_dptx_enc_defaults(dp, enc);
	mtk_dptx_initial_setting(dp);
	mtk_dptx_aux_setting(dp);
	for (enc = 0; enc < DPTX_NUM_ENC; enc++)
		mtk_dptx_digital_setting(dp, enc);
	mtk_dptx_analog_power_on(dp);	/* MAC registers 0x2000 and 0x2020 */
	mtk_dptx_hpd_setting(dp);

	mtk_dptx_update(dp, TRANS_340C, TRANS_340C_SW_RESET, TRANS_340C_SW_RESET);
	usleep_range(1000, 1100);
	mtk_dptx_update(dp, TRANS_340C, 0, TRANS_340C_SW_RESET);
}

/* mtk_dp_set_lane_count_v2, 3526-3552 */
static void mtk_dptx_set_lane_count(struct mtk_dptx *dp, u8 lanes)
{
	u32 val = lanes >> 1;
	int enc;

	mtk_dptx_update(dp, TRANS_35F0, val ? BIT(3) : 0, TRANS_35F0_LANES);
	for (enc = 0; enc < DPTX_NUM_ENC; enc++)
		mtk_dptx_enc_update(dp, enc, ENC_3000, FIELD_PREP(ENC_3000_LANE_NUM, val),
				    ENC_3000_LANE_NUM);
	mtk_dptx_update(dp, TRANS_34A4, FIELD_PREP(TRANS_34A4_LANE_NUM, val), TRANS_34A4_LANE_NUM);
}

/* mtk_dp_set_training_pattern_v2, 3554-3565: TPS1..TPS4 as bits 0..3, 0 = off */
static void mtk_dptx_set_pattern(struct mtk_dptx *dp, u32 tps)
{
	if (tps == BIT(0))
		mtk_dptx_set_idle_pattern(dp, false);
	mtk_dptx_update(dp, TRANS_3400, FIELD_PREP(TRANS_3400_PATTERN, tps), TRANS_3400_PATTERN);
	msleep(20);
}

static void mtk_dptx_set_scramble(struct mtk_dptx *dp, bool on)
{
	mtk_dptx_update(dp, TRANS_3404, on ? TRANS_3404_SCRAMBLE : 0, TRANS_3404_SCRAMBLE);
}

static void mtk_dptx_set_enhanced_frame(struct mtk_dptx *dp, bool on)
{
	int enc;

	for (enc = 0; enc < DPTX_NUM_ENC; enc++)
		mtk_dptx_enc_update(dp, enc, ENC_3000, on ? ENC_3000_EF_MODE : 0,
				    ENC_3000_EF_MODE);
}

/* mtk_dp_enable_mac_power_v2 / mtk_dp_disable_mac_power_v2, 6249-6262 */
static void mtk_dptx_mac_power(struct mtk_dptx *dp, bool on)
{
	void __iomem *reg = dp->regs[DPTX_REG_MAC_PWR];

	writel(readl(reg) & ~MAC_PWR_ON, reg);
	writel(readl(reg) | MAC_PWR_ISO, reg);
	if (!on)
		return;
	writel(readl(reg) | MAC_PWR_ON, reg);
	writel(readl(reg) & ~MAC_PWR_ISO, reg);
}

/* ---------------------------------------------------------------- AUX */

static int mtk_dptx_aux_wait(struct mtk_dptx *dp, u32 done)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(dp->regs[DPTX_REG_MAC] + AUX_3640, val,
				 val & (done | AUX_3640_400US_TIMEOUT), 20, DPTX_AUX_WAIT_US);
	if (ret)
		return ret;
	if (val & done)
		return 0;
	/* no reply: the sink needs at least 3.2 ms before the next request */
	usleep_range(DPTX_AUX_NO_REPLY_US, DPTX_AUX_NO_REPLY_US + 100);
	return -ETIMEDOUT;
}

/* dp_aux_read_bytes_v2, 441-557 */
static int mtk_dptx_aux_read(struct mtk_dptx *dp, u8 cmd, u32 addr, u8 *buf, size_t len,
			     u8 *reply)
{
	size_t i;
	int ret;

	mtk_dptx_update(dp, AUX_3640, AUX_3640_CLEAR_ALL, 0xff);
	usleep_range(DPTX_AUX_SETTLE_US, DPTX_AUX_SETTLE_US + 5);

	mtk_dptx_update(dp, AUX_3650, AUX_3650_ACK_DONE, 0xff00);
	mtk_dptx_update(dp, AUX_3644, cmd, 0xff);
	mtk_dptx_update(dp, AUX_3648, addr, 0xffff);
	mtk_dptx_update(dp, AUX_364C, addr >> 16, AUX_364C_ADDR_MSB);
	if (len) {
		mtk_dptx_update(dp, AUX_3650, FIELD_PREP(AUX_3650_DATA_NUM, len - 1),
				AUX_3650_DATA_NUM);
		mtk_dptx_update(dp, AUX_362C, 0, 0xff);
	} else {
		mtk_dptx_update(dp, AUX_362C, AUX_362C_NO_LENGTH, AUX_362C_NO_LENGTH);
	}
	mtk_dptx_update(dp, AUX_3630, AUX_3630_REQUEST_READY, AUX_3630_REQUEST_READY);

	ret = mtk_dptx_aux_wait(dp, AUX_3640_RECV_DONE | AUX_3640_EDID_RECV_DONE);
	if (!ret) {
		*reply = FIELD_GET(AUX_3624_REPLY, mtk_dptx_read(dp, AUX_3624));
		if (!len)
			mtk_dptx_update(dp, AUX_362C, 0, 0xff);
		if (*reply == DP_AUX_NATIVE_REPLY_ACK && len) {
			mtk_dptx_update(dp, AUX_3620, 0, AUX_3620_RD_MODE);
			for (i = 0; i < len; i++) {
				mtk_dptx_update(dp, AUX_3620, AUX_3620_RX_FIFO_READ_PULSE,
						AUX_3620_RX_FIFO_READ_PULSE);
				buf[i] = FIELD_GET(AUX_3620_RX_DATA, mtk_dptx_read(dp, AUX_3620));
			}
		}
	}

	mtk_dptx_update(dp, AUX_3650, AUX_3650_ACK_DONE, AUX_3650_ACK_DONE);
	mtk_dptx_update(dp, AUX_3640, AUX_3640_CLEAR_ALL, 0xff);
	return ret;
}

/* dp_aux_write_bytes_v2, 559-657 */
static int mtk_dptx_aux_write(struct mtk_dptx *dp, u8 cmd, u32 addr, const u8 *buf,
			      size_t len, u8 *reply)
{
	size_t i;
	int ret;

	mtk_dptx_update(dp, AUX_3704, AUX_3704_FIFO_NEW_MODE, AUX_3704_FIFO_NEW_MODE);
	mtk_dptx_update(dp, AUX_3650, AUX_3650_ACK_DONE, 0xff00);
	mtk_dptx_update(dp, AUX_3640, AUX_3640_CLEAR_ALL, 0xff);
	usleep_range(DPTX_AUX_SETTLE_US, DPTX_AUX_SETTLE_US + 5);

	mtk_dptx_update(dp, AUX_3650, AUX_3650_ACK_DONE, 0xff00);
	mtk_dptx_update(dp, AUX_3644, cmd, 0xff);
	mtk_dptx_update(dp, AUX_3648, addr, 0xffff);
	mtk_dptx_update(dp, AUX_364C, addr >> 16, AUX_364C_ADDR_MSB);
	if (len) {
		mtk_dptx_update(dp, AUX_362C, 0, 0xff);
		for (i = 0; i < len; i += 2) {
			u32 val = buf[i], mask = 0xff;

			if (i + 1 < len) {
				val |= buf[i + 1] << 8;
				mask = 0xffff;
			}
			mtk_dptx_update(dp, AUX_3708_TX_DATA + i * 2, val, mask);
		}
		mtk_dptx_update(dp, AUX_3650, FIELD_PREP(AUX_3650_DATA_NUM, len - 1), 0xff00);
	} else {
		mtk_dptx_update(dp, AUX_362C, AUX_362C_NO_LENGTH, 0xff);
	}
	mtk_dptx_update(dp, AUX_3704, AUX_3704_FIFO_WRITE_TOGGLE, AUX_3704_FIFO_WRITE_TOGGLE);
	mtk_dptx_update(dp, AUX_3630, AUX_3630_REQUEST_READY, 0xff);

	ret = mtk_dptx_aux_wait(dp, AUX_3640_RECV_DONE);
	if (!ret)
		*reply = FIELD_GET(AUX_3624_REPLY, mtk_dptx_read(dp, AUX_3624));

	mtk_dptx_update(dp, AUX_3650, AUX_3650_ACK_DONE, 0xff00);
	if (!len)
		mtk_dptx_update(dp, AUX_362C, 0, 0xff);
	mtk_dptx_update(dp, AUX_3640, AUX_3640_CLEAR_ALL, 0xff);
	return ret;
}

/*
 * One AUX transaction per call: retries on DEFER and timeouts are left to
 * the DRM core. The hardware reply nibble uses the DP encoding, so it goes
 * to msg->reply as it is.
 */
static ssize_t mtk_dptx_aux_transfer(struct drm_dp_aux *aux, struct drm_dp_aux_msg *msg)
{
	struct mtk_dptx *dp = container_of(aux, struct mtk_dptx, aux);
	u8 cmd = msg->request & ~DP_AUX_I2C_WRITE_STATUS_UPDATE;
	bool native = cmd & DP_AUX_NATIVE_WRITE;	/* the native bit */
	bool read = cmd & DP_AUX_I2C_READ;
	u8 reply = 0;
	int ret;

	if (msg->size > DP_AUX_MAX_PAYLOAD_BYTES)
		return -E2BIG;
	if (native && !msg->size)
		return -EINVAL;
	/* unplugged: fail at once, so a pulled cable cannot stall training */
	if (READ_ONCE(dp->hpd_low) || !READ_ONCE(dp->plugged))
		return -EIO;
	/* the MAC and PHY stay powered for the whole transaction */
	if (pm_runtime_get_if_active(dp->dev) <= 0)
		return -EIO;

	if (read)
		ret = mtk_dptx_aux_read(dp, cmd, msg->address, msg->buffer, msg->size, &reply);
	else
		ret = mtk_dptx_aux_write(dp, cmd, msg->address, msg->buffer, msg->size, &reply);

	pm_runtime_put(dp->dev);
	if (ret)
		return ret;

	msg->reply = reply;
	return reply == DP_AUX_NATIVE_REPLY_ACK ? msg->size : 0;
}

/* ------------------------------------------------------------ training */

static bool mtk_dptx_aborted(struct mtk_dptx *dp)
{
	return READ_ONCE(dp->hpd_low);
}

/*
 * mtk_dp_training_check_swing_pre_v2, 5042-5132: take the levels the sink
 * asks for, program the PHY, and build TRAINING_LANEx_SET with the
 * max-reached flags.
 */
static void mtk_dptx_apply_request(struct mtk_dptx *dp, const u8 status[DP_LINK_STATUS_SIZE],
				   u8 lane_set[4])
{
	int i;

	for (i = 0; i < dp->lanes; i++) {
		u8 v = drm_dp_get_adjust_request_voltage(status, i);
		u8 p = drm_dp_get_adjust_request_pre_emphasis(status, i);

		mtk_dptx_phy_set_levels(dp, i, v >> DP_TRAIN_VOLTAGE_SWING_SHIFT,
					p >> DP_TRAIN_PRE_EMPHASIS_SHIFT);
		lane_set[i] = v | p;
		if (v == DP_TRAIN_VOLTAGE_SWING_LEVEL_3)
			lane_set[i] |= DP_TRAIN_MAX_SWING_REACHED;
		if (p == DP_TRAIN_PRE_EMPH_LEVEL_3)
			lane_set[i] |= DP_TRAIN_MAX_PRE_EMPHASIS_REACHED;
	}
	usleep_range(1000, 1100);	/* signal settle, 5131 */
}

/* Returns 0 when trained, -EAGAIN with *cr_ok set for the fallback, or an error. */
static int mtk_dptx_train_once(struct mtk_dptx *dp, u8 rate, u8 lanes, bool *cr_ok)
{
	u8 status[DP_LINK_STATUS_SIZE] = {}, lane_set[4] = {};
	u8 link[2] = { rate, lanes | DP_LANE_COUNT_ENHANCED_FRAME_EN };
	u8 last_req = 0xff, pattern, tps;
	int tries, same = 0, ret;

	*cr_ok = false;
	WRITE_ONCE(dp->rate, rate);
	WRITE_ONCE(dp->lanes, lanes);

	/* mtk_dp_training_flow_v2, 5157-5300 */
	ret = drm_dp_dpcd_write_data(&dp->aux, DP_LINK_BW_SET, link, sizeof(link));
	if (ret)
		return ret;
	/* SSC off: DPCD 0x107 = 0 (mtk_dp_ssc_check_v2, 3236-3260) */
	ret = drm_dp_dpcd_write_byte(&dp->aux, DP_DOWNSPREAD_CTRL, 0);
	if (ret)
		return ret;
	mtk_dptx_phy_config_link(dp, rate, lanes);
	mtk_dptx_set_lane_count(dp, lanes);
	usleep_range(5000, 6000);

	/* clock recovery, starting at swing 0 and pre-emphasis 0 */
	mtk_dptx_set_scramble(dp, false);
	mtk_dptx_set_pattern(dp, BIT(0));
	ret = drm_dp_dpcd_write_byte(&dp->aux, DP_TRAINING_PATTERN_SET,
				     DP_TRAINING_PATTERN_1 | DP_LINK_SCRAMBLING_DISABLE);
	if (ret)
		goto out;
	mtk_dptx_apply_request(dp, status, lane_set);

	for (tries = 0; tries < DPTX_TRAIN_TRIES; tries++) {
		ret = -ENODEV;
		if (mtk_dptx_aborted(dp))
			goto out;
		ret = drm_dp_dpcd_write_data(&dp->aux, DP_TRAINING_LANE0_SET, lane_set, lanes);
		if (ret)
			goto out;
		drm_dp_link_train_clock_recovery_delay(&dp->aux, dp->dpcd);
		ret = drm_dp_dpcd_read_link_status(&dp->aux, status);
		if (ret)
			goto out;
		if (drm_dp_clock_recovery_ok(status, lanes)) {
			*cr_ok = true;
			break;
		}
		/* same request again: give up at max swing or after five */
		if (status[4] == last_req) {
			if ((last_req & 0x3) == 0x3 || ++same >= DPTX_TRAIN_SAME_REQ)
				break;
		} else {
			last_req = status[4];
			same = 0;
		}
		mtk_dptx_apply_request(dp, status, lane_set);
	}
	ret = -EAGAIN;
	if (!*cr_ok)
		goto out;

	/* channel equalisation with the best pattern the sink has */
	if (drm_dp_tps4_supported(dp->dpcd)) {
		tps = BIT(3);
		pattern = DP_TRAINING_PATTERN_4;
	} else if (drm_dp_tps3_supported(dp->dpcd)) {
		tps = BIT(2);
		pattern = DP_TRAINING_PATTERN_3 | DP_LINK_SCRAMBLING_DISABLE;
	} else {
		tps = BIT(1);
		pattern = DP_TRAINING_PATTERN_2 | DP_LINK_SCRAMBLING_DISABLE;
	}
	mtk_dptx_set_pattern(dp, tps);
	ret = drm_dp_dpcd_write_byte(&dp->aux, DP_TRAINING_PATTERN_SET, pattern);
	if (ret)
		goto out;
	mtk_dptx_apply_request(dp, status, lane_set);

	last_req = 0xff;
	same = 0;
	for (tries = 0; tries < DPTX_TRAIN_TRIES; tries++) {
		ret = -ENODEV;
		if (mtk_dptx_aborted(dp))
			goto out;
		ret = drm_dp_dpcd_write_data(&dp->aux, DP_TRAINING_LANE0_SET, lane_set, lanes);
		if (ret)
			goto out;
		drm_dp_link_train_channel_eq_delay(&dp->aux, dp->dpcd);
		ret = drm_dp_dpcd_read_link_status(&dp->aux, status);
		if (ret)
			goto out;
		ret = -EAGAIN;
		if (!drm_dp_clock_recovery_ok(status, lanes)) {
			*cr_ok = false;
			goto out;
		}
		/* drm_dp_channel_eq_ok() includes the interlane alignment */
		if (drm_dp_channel_eq_ok(status, lanes)) {
			ret = 0;
			goto out;
		}
		if (status[4] == last_req) {
			if (++same >= DPTX_TRAIN_SAME_REQ)
				goto out;
		} else {
			last_req = status[4];
			same = 0;
		}
		mtk_dptx_apply_request(dp, status, lane_set);
	}
	ret = -EAGAIN;

out:
	drm_dp_dpcd_write_byte(&dp->aux, DP_TRAINING_PATTERN_SET, DP_TRAINING_PATTERN_DISABLE);
	mtk_dptx_set_pattern(dp, 0);
	if (!ret) {
		mtk_dptx_set_scramble(dp, true);
		mtk_dptx_set_enhanced_frame(dp, true);
	}
	return ret;
}

/*
 * mtk_dp_set_training_start_v2, 5347-5452: start at the highest common
 * rate and lane count. A clock recovery failure steps the rate down and,
 * below RBR, halves the lanes at the top rate again; an equalisation
 * failure halves the lanes. At most twelve attempts.
 */
static int mtk_dptx_train(struct mtk_dptx *dp)
{
	u8 top, rate, lanes;
	int i, ret = -EIO;
	bool cr_ok;

	WRITE_ONCE(dp->trained, false);
	top = min(dp->dpcd[DP_MAX_LINK_RATE], dp->max_rate);
	if (top >= DP_LINK_BW_8_1)
		top = DP_LINK_BW_8_1;
	else if (top >= DP_LINK_BW_5_4)
		top = DP_LINK_BW_5_4;
	else if (top >= DP_LINK_BW_2_7)
		top = DP_LINK_BW_2_7;
	else
		top = DP_LINK_BW_1_62;
	rate = top;
	lanes = min(drm_dp_max_lane_count(dp->dpcd), dp->max_lanes);
	if (lanes >= 4)
		lanes = 4;
	else if (lanes >= 2)
		lanes = 2;
	else
		lanes = 1;

	for (i = 0; i < DPTX_TRAIN_ATTEMPTS; i++) {
		if (mtk_dptx_aborted(dp))
			return -ENODEV;

		ret = mtk_dptx_train_once(dp, rate, lanes, &cr_ok);
		if (!ret) {
			WRITE_ONCE(dp->trained, true);
			dev_info(dp->dev, "link trained: %d lanes at %d kHz\n",
				 lanes, drm_dp_bw_code_to_link_rate(rate));
			return 0;
		}
		/* an AUX error counts as a failed attempt; only an unplug stops */
		if (ret == -ENODEV)
			break;

		if (!cr_ok) {
			if (rate == DP_LINK_BW_1_62) {
				lanes /= 2;
				rate = top;
				if (!lanes)
					break;
			} else if (rate == DP_LINK_BW_2_7) {
				rate = DP_LINK_BW_1_62;
			} else if (rate == DP_LINK_BW_5_4) {
				rate = DP_LINK_BW_2_7;
			} else {
				rate = DP_LINK_BW_5_4;
			}
		} else {
			if (lanes == 1)
				break;
			lanes /= 2;
		}
	}

	dev_warn(dp->dev, "link training failed (%d); the sink stays connected\n", ret);
	return ret;
}

static bool mtk_dptx_link_ok(struct mtk_dptx *dp)
{
	u8 status[DP_LINK_STATUS_SIZE];

	if (!dp->trained || drm_dp_dpcd_read_link_status(&dp->aux, status))
		return false;
	return drm_dp_channel_eq_ok(status, dp->lanes);
}

/* --------------------------------------------------------------- video */

static void mtk_dptx_enc0_write16(struct mtk_dptx *dp, u32 off, u32 val)
{
	mtk_dptx_update(dp, off, val, 0xffff);
}

/* mtk_dp_video_mute_v2, 3271-3301 */
static void mtk_dptx_video_mute(struct mtk_dptx *dp, bool mute)
{
	struct arm_smccc_res res;

	mtk_dptx_update(dp, ENC_304C, mute ? ENC_304C_VBID_MUTE : 0, ENC_304C_VBID_MUTE);
	mtk_dptx_update(dp, ENC_3000, ENC_3000_MUTE_SW | (mute ? ENC_3000_MUTE_VAL : 0),
			ENC_3000_MUTE_SW | ENC_3000_MUTE_VAL);
	arm_smccc_smc(DPTX_SIP_CONTROL, DPTX_SIP_VIDEO_UNMUTE, mute,
		      (DPTX_SIP_VIDEO_UNMUTE << 16) | mute, 0xfefd, 0, 0, 0, &res);
	/*
	 * cros writes 0 and then 1 under mask BIT(4) (3297-3298); 1 & BIT(4)
	 * is 0, so the bit ends up clear. That is what is kept here.
	 */
	mtk_dptx_update(dp, ENC_402C, 0, BIT(4));
	msleep(DPTX_MUTE_SETTLE_MS);
}

/* mtk_dp_msa_set_v2, 941-999: one 16-bit field per word, encoder 0 */
static void mtk_dptx_set_msa(struct mtk_dptx *dp)
{
	const struct drm_display_mode *m = &dp->mode;
	u32 hsw = m->hsync_end - m->hsync_start, hbp = m->htotal - m->hsync_end;
	u32 hfp = m->hsync_start - m->hdisplay;
	u32 vsw = m->vsync_end - m->vsync_start, vbp = m->vtotal - m->vsync_end;
	u32 vfp = m->vsync_start - m->vdisplay;
	/* MSA polarity: 0 = active high (3732, 3738) */
	u32 hsp = m->flags & DRM_MODE_FLAG_PHSYNC ? 0 : ENC_SYNC_POL;
	u32 vsp = m->flags & DRM_MODE_FLAG_PVSYNC ? 0 : ENC_SYNC_POL;

	mtk_dptx_enc0_write16(dp, ENC_3010_HTOTAL, m->htotal);
	mtk_dptx_enc0_write16(dp, ENC_3018_HSTART, hsw + hbp);
	mtk_dptx_update(dp, ENC_3028_HSYNC, hsp | FIELD_PREP(ENC_SYNC_WIDTH, hsw),
			ENC_SYNC_POL | ENC_SYNC_WIDTH);
	mtk_dptx_enc0_write16(dp, ENC_3020_HWIDTH, m->hdisplay);
	mtk_dptx_enc0_write16(dp, ENC_3014_VTOTAL, m->vtotal);
	mtk_dptx_enc0_write16(dp, ENC_301C_VSTART, vsw + vbp);
	mtk_dptx_update(dp, ENC_302C_VSYNC, vsp | FIELD_PREP(ENC_SYNC_WIDTH, vsw),
			ENC_SYNC_POL | ENC_SYNC_WIDTH);
	mtk_dptx_enc0_write16(dp, ENC_3024_VHEIGHT, m->vdisplay);
	mtk_dptx_enc0_write16(dp, ENC_3064_HDE, m->hdisplay);
	mtk_dptx_enc0_write16(dp, ENC_3154_HTOTAL, m->htotal);
	mtk_dptx_enc0_write16(dp, ENC_3158_HFP, hfp);
	mtk_dptx_enc0_write16(dp, ENC_315C_HSW, hsw);
	mtk_dptx_enc0_write16(dp, ENC_3160_HSTART, hbp + hsw);
	mtk_dptx_enc0_write16(dp, ENC_3164_HDE, m->hdisplay);
	mtk_dptx_enc0_write16(dp, ENC_3168_VTOTAL, m->vtotal);
	mtk_dptx_enc0_write16(dp, ENC_316C_VFP, vfp);
	mtk_dptx_enc0_write16(dp, ENC_3170_VSW, vsw);
	mtk_dptx_enc0_write16(dp, ENC_3174_VSTART, vbp + vsw);
	mtk_dptx_enc0_write16(dp, ENC_3178_VDE, m->vdisplay);
}

/* the 1/2/4-lane floors of mtk_dp_calculate_sdp_down_cnt_v2, 3331-3355 */
static u32 mtk_dptx_sdp_floor(struct mtk_dptx *dp, u32 cnt)
{
	switch (dp->lanes) {
	case 1:
		return max(cnt, 0x1eU);
	case 2:
		return max(cnt, 0x14U);
	default:
		return max(cnt, 0x08U);
	}
}

/*
 * mtk_dp_tu_set_v2, 3446-3481: SRAM read start, the fixed TU settings of
 * mtk_dp_tu_set_encoder_v2 (3435-3445) and the SDP and audio-sample
 * counters (3303-3410). Rates are the DPCD codes, the pixel clock in kHz.
 */
static void mtk_dptx_set_tu(struct mtk_dptx *dp)
{
	const struct drm_display_mode *m = &dp->mode;
	u64 pix_khz = max(m->clock, 1);
	u32 hblank = m->htotal - m->hdisplay;
	u32 sram_start, cnt;

	sram_start = min_t(u32, m->hdisplay / (dp->lanes * 4 * 2 * 2), DPTX_SRAM_READ_START_MAX);
	mtk_dptx_update(dp, ENC_303C, FIELD_PREP(ENC_303C_SRAM_START, sram_start),
			ENC_303C_SRAM_START);

	mtk_dptx_update(dp, ENC_303C, ENC_303C_TU_ENCODER, ENC_303C_TU_ENCODER);
	mtk_dptx_enc0_write16(dp, ENC_3040_SDP_DOWN_CNT, 0x2020);
	mtk_dptx_update(dp, ENC_3364, 0x2020, ENC_3364_DOWN_CNT_HBLANK);
	mtk_dptx_update(dp, ENC_3300, 0x2 << 8, GENMASK(9, 8));
	mtk_dptx_update(dp, ENC_3364, 0x4000, ENC_3364_FIFO_READ_START);

	/* hblank * link rate / pixel clock, 3380-3410 */
	cnt = div64_u64((u64)hblank * dp->rate * 2700 * 2, pix_khz);
	mtk_dptx_update(dp, ENC_3364, mtk_dptx_sdp_floor(dp, cnt), ENC_3364_DOWN_CNT_HBLANK);

	/* SRAM read start * lanes * 2 * link rate / pixel clock, 3357-3378 */
	cnt = div64_u64((u64)sram_start * dp->lanes * 2 * dp->rate * 2700 * 8, pix_khz);
	mtk_dptx_update(dp, ENC_3040_SDP_DOWN_CNT, mtk_dptx_sdp_floor(dp, cnt), GENMASK(11, 0));

	/* audio sample packet counter, 3303-3329 */
	cnt = div64_u64((u64)hblank * dp->rate * 27 * 250 * 4, pix_khz * 5);
	mtk_dptx_update(dp, ENC_3374, cnt, ENC_3374_ASP_CNT_INIT);
}

/*
 * The stream on encoder 0: video_config (3704-3798), set_dp_out
 * (3653-3664) and the enable order of mtk_dp_bridge_atomic_enable_v2
 * (4596-4598): mute, configure, unmute. M/N come from the hardware below
 * UHBR10 (1001-1029, 1075-1085).
 */
static void mtk_dptx_video_start(struct mtk_dptx *dp)
{
	mtk_dptx_video_mute(dp, true);

	mtk_dptx_update(dp, ENC_3004, 0, ENC_3004_MN_OVERWRITE);
	mtk_dptx_set_msa(dp);
	/* MISC0: 8 bpc (1 << 5), RGB; MISC1 0 (3590-3640) */
	mtk_dptx_update(dp, ENC_3034_MISC, 0x20, GENMASK(7, 1));
	mtk_dptx_update(dp, ENC_3034_MISC, 0, GENMASK(15, 8));
	mtk_dptx_update(dp, ENC_303C, FIELD_PREP(ENC_303C_DEPTH, 3), ENC_303C_DEPTH);
	mtk_dptx_update(dp, ENC_303C, 0, ENC_303C_FORMAT);

	/* MSA from the registers above, progressive scan (933-939, 3516-3524) */
	mtk_dptx_update(dp, ENC_3030, 0x3ff, ENC_3030_MSA_BYPASS);
	mtk_dptx_update(dp, ENC_3030, ENC_3030_PROGRESSIVE, ENC_3030_SCAN);
	mtk_dptx_update(dp, ENC_3038, 0, ENC_3038_PATTERN_GEN);
	mtk_dptx_set_tu(dp);

	mtk_dptx_video_mute(dp, false);
	dp->video_on = true;
}

/* mtk_dp_video_disable_v2, 3694-3702: mute, SDP path reset, defaults */
static void mtk_dptx_video_stop(struct mtk_dptx *dp)
{
	if (!dp->video_on)
		return;

	mtk_dptx_video_mute(dp, true);
	mtk_dptx_update(dp, ENC_3004, ENC_3004_SDP_RESET, ENC_3004_SDP_RESET);
	udelay(5);
	mtk_dptx_update(dp, ENC_3004, 0, ENC_3004_SDP_RESET);
	mtk_dptx_enc_defaults(dp, 0);
	dp->video_on = false;
}

/* (Re)train if needed and start the stream when the CRTC wants one. */
static void mtk_dptx_resume_stream(struct mtk_dptx *dp)
{
	if (!dp->enabled || !dp->plugged || dp->video_on)
		return;
	if (!dp->trained || !mtk_dptx_link_ok(dp))
		mtk_dptx_train(dp);
	if (dp->trained)
		mtk_dptx_video_start(dp);
	else
		dev_warn(dp->dev, "no link, the stream stays off\n");
}

/* ----------------------------------------------------------------- HPD */

/* HPD_CON path of mtk_dp_hpd_event_thread_v2, 6032-6060 */
static void mtk_dptx_plug(struct mtk_dptx *dp)
{
	int i, ret = -EIO, count;

	WRITE_ONCE(dp->plugged, true);
	mtk_dptx_initial_setting(dp);
	mtk_dptx_analog_power_on(dp);
	mtk_dptx_phy_setting(dp);

	for (i = 0; i < DPTX_SINK_CAP_TRIES; i++) {
		if (mtk_dptx_aborted(dp))
			return;
		ret = drm_dp_read_dpcd_caps(&dp->aux, dp->dpcd);
		if (!ret)
			break;
		msleep(100);
	}
	if (ret) {
		dev_warn(dp->dev, "no DPCD from the sink (%d)\n", ret);
		return;
	}

	count = drm_dp_read_sink_count(&dp->aux);
	dp->sink_count = count > 0 ? count : 0;
	ret = drm_dp_link_power_up(&dp->aux, dp->dpcd[DP_DPCD_REV]);
	if (ret)
		dev_dbg(dp->dev, "sink power up: %d\n", ret);

	mtk_dptx_train(dp);
	/* a CRTC enabled before the plug gets its stream now */
	mtk_dptx_resume_stream(dp);
}

/* mtk_dp_disconnect_release_v2, 4147-4177, with the PHY powered down */
static void mtk_dptx_unplug(struct mtk_dptx *dp)
{
	mtk_dptx_video_stop(dp);
	WRITE_ONCE(dp->plugged, false);
	WRITE_ONCE(dp->trained, false);
	dp->sink_count = 0;
	memset(dp->dpcd, 0, sizeof(dp->dpcd));

	mtk_dptx_set_idle_pattern(dp, true);
	mtk_dptx_update(dp, TRANS_3540, 0, TRANS_3540_FEC_EN);
	mtk_dptx_enc_defaults(dp, 0);
	mtk_dptx_phy_power_down(dp);
	mtk_dptx_analog_power_off(dp);
}

/*
 * IRQ_HPD from the sink (mtk_dp_hpd_event_handler_v2, 5859-5904): a new
 * sink count retrains (a branch device gaining a sink), and so does a link
 * that lost lock. Returns true when userspace should be told.
 */
static bool mtk_dptx_irq_hpd(struct mtk_dptx *dp)
{
	int count = drm_dp_read_sink_count(&dp->aux);
	bool notify = false;
	u8 vec;

	if (count >= 0 && count != dp->sink_count) {
		dp->sink_count = count;
		notify = true;
		if (count)
			WRITE_ONCE(dp->trained, false);
	}

	if (dp->dpcd[DP_DPCD_REV] >= DP_DPCD_REV_11 &&
	    !drm_dp_dpcd_read_byte(&dp->aux, DP_DEVICE_SERVICE_IRQ_VECTOR, &vec) && vec)
		drm_dp_dpcd_write_byte(&dp->aux, DP_DEVICE_SERVICE_IRQ_VECTOR, vec);

	if (dp->trained && !mtk_dptx_link_ok(dp))
		WRITE_ONCE(dp->trained, false);
	if (!dp->trained && count > 0) {
		/* TU and SDP counters depend on the link: stop, retrain, restart */
		mtk_dptx_video_stop(dp);
		mtk_dptx_train(dp);
		mtk_dptx_resume_stream(dp);
	}

	return notify;
}

static void mtk_dptx_hpd_work(struct work_struct *work)
{
	struct mtk_dptx *dp = container_of(to_delayed_work(work), struct mtk_dptx, hpd_work);
	enum drm_connector_status status;
	bool level, notify = false;
	u16 events;

	spin_lock_irq(&dp->irq_lock);
	events = dp->hpd_events;
	dp->hpd_events = 0;
	spin_unlock_irq(&dp->irq_lock);

	mutex_lock(&dp->lock);
	if (!dp->hpd_on) {
		mutex_unlock(&dp->lock);
		return;
	}

	/* the level after the debounce decides; short pulses are gone by now */
	level = mtk_dptx_hpd_level(dp);
	WRITE_ONCE(dp->hpd_low, !level);
	/* a sink dropped across system sleep still has to be reported */
	notify = dp->resync;
	dp->resync = false;

	if (dp->plugged && (!level || (events & HPD_DISCONNECT))) {
		mtk_dptx_unplug(dp);
		notify = true;
	}
	if (!dp->plugged && level) {
		mtk_dptx_plug(dp);
		notify = true;
	} else if (dp->plugged && (events & HPD_INT_EVENT)) {
		notify |= mtk_dptx_irq_hpd(dp);
	}
	status = dp->plugged ? connector_status_connected : connector_status_disconnected;
	mutex_unlock(&dp->lock);

	/* outside dp->lock: hpd_disable() holds the bridge HPD mutex and takes dp->lock */
	if (notify)
		drm_bridge_hpd_notify(&dp->bridge, status);
}

/* mtk_dp_hpd_event_v2, 6134-6176 */
static irqreturn_t mtk_dptx_irq(int irq, void *data)
{
	struct mtk_dptx *dp = data;
	u32 top = mtk_dptx_read(dp, DPTX_TOP_IRQ_STATUS);
	u16 status;

	if (top & DPTX_TOP_IRQ_ENC1)
		mtk_dptx_update(dp, DPTX_TOP_IRQ_MASK, DPTX_TOP_IRQ_ENC1, DPTX_TOP_IRQ_ENC1);
	if (top & DPTX_TOP_IRQ_ENC0)
		mtk_dptx_update(dp, DPTX_TOP_IRQ_MASK, DPTX_TOP_IRQ_ENC0, DPTX_TOP_IRQ_ENC0);
	if (!(top & (DPTX_TOP_IRQ_TRANS | DPTX_TOP_IRQ_TRANS2)))
		return top ? IRQ_HANDLED : IRQ_NONE;
	if (top & DPTX_TOP_IRQ_TRANS)
		mtk_dptx_update(dp, DPTX_TOP_IRQ_MASK, DPTX_TOP_IRQ_TRANS, DPTX_TOP_IRQ_TRANS);

	spin_lock(&dp->irq_lock);
	status = mtk_dptx_read(dp, AUX_3608_HPD_STATUS);
	if (status) {
		mtk_dptx_update(dp, AUX_3668_HPD_CLEAR, status, status);
		mtk_dptx_update(dp, AUX_3668_HPD_CLEAR, 0, status);
	}
	dp->hpd_events |= status;
	if (status & (HPD_CONNECT | HPD_DISCONNECT))
		WRITE_ONCE(dp->hpd_low, !mtk_dptx_hpd_level(dp));
	spin_unlock(&dp->irq_lock);

	/* a plug or unplug restarts the debounce; IRQ_HPD runs at once */
	if (status & (HPD_CONNECT | HPD_DISCONNECT))
		mod_delayed_work(system_long_wq, &dp->hpd_work,
				 msecs_to_jiffies(DPTX_HPD_DEBOUNCE_MS));
	else if (status & HPD_INT_EVENT)
		queue_delayed_work(system_long_wq, &dp->hpd_work, 0);

	return IRQ_HANDLED;
}

/* -------------------------------------------------------------- bridge */

static int mtk_dptx_bridge_attach(struct drm_bridge *bridge, struct drm_encoder *encoder,
				  enum drm_bridge_attach_flags flags)
{
	struct mtk_dptx *dp = bridge_to_dptx(bridge);

	if (!(flags & DRM_BRIDGE_ATTACH_NO_CONNECTOR))
		return -EINVAL;
	if (dp->broken)
		return 0;

	dp->aux.drm_dev = bridge->dev;
	return drm_dp_aux_register(&dp->aux);
}

static void mtk_dptx_bridge_detach(struct drm_bridge *bridge)
{
	struct mtk_dptx *dp = bridge_to_dptx(bridge);

	if (!dp->broken)
		drm_dp_aux_unregister(&dp->aux);
}

static enum drm_connector_status
mtk_dptx_bridge_detect(struct drm_bridge *bridge, struct drm_connector *connector)
{
	struct mtk_dptx *dp = bridge_to_dptx(bridge);

	return READ_ONCE(dp->plugged) ? connector_status_connected :
					connector_status_disconnected;
}

static const struct drm_edid *
mtk_dptx_bridge_edid_read(struct drm_bridge *bridge, struct drm_connector *connector)
{
	struct mtk_dptx *dp = bridge_to_dptx(bridge);

	if (!READ_ONCE(dp->plugged))
		return NULL;
	return drm_edid_read_ddc(connector, &dp->aux.ddc);
}

/*
 * mtk_dp_check_mode_v2, 4402-4458, with the mt8196_dp_data limits
 * (6585-6589) and the timing alignment of mtk_dp_v2.h 92-108. Before
 * training the check uses the highest rate and lane count.
 */
static enum drm_mode_status
mtk_dptx_bridge_mode_valid(struct drm_bridge *bridge, const struct drm_display_info *info,
			   const struct drm_display_mode *mode)
{
	struct mtk_dptx *dp = bridge_to_dptx(bridge);
	int hfp = mode->hsync_start - mode->hdisplay;
	int hsw = mode->hsync_end - mode->hsync_start;
	int hbp = mode->htotal - mode->hsync_end;
	u8 rate = dp->max_rate, lanes = dp->max_lanes;
	u64 bw;

	if (mode->hdisplay > 3840 || mode->vdisplay > 2160 ||
	    mode->hdisplay < 800 || mode->vdisplay < 600 ||
	    mode->htotal - mode->hdisplay < 80)
		return MODE_BAD;
	if ((mode->hdisplay & 1) || (hfp & 3) || (hsw & 3) || (hbp & 3) || (mode->htotal & 3))
		return MODE_BAD;

	if (READ_ONCE(dp->trained)) {
		rate = READ_ONCE(dp->rate);
		lanes = READ_ONCE(dp->lanes);
	}
	bw = (u64)drm_dp_bw_code_to_link_rate(rate) * lanes * 97 / 100;
	if ((u64)mode->clock * 24 / 8 >= bw)
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

static void mtk_dptx_bridge_mode_set(struct drm_bridge *bridge,
				     const struct drm_display_mode *mode,
				     const struct drm_display_mode *adjusted_mode)
{
	struct mtk_dptx *dp = bridge_to_dptx(bridge);

	mutex_lock(&dp->lock);
	drm_mode_copy(&dp->mode, adjusted_mode);
	mutex_unlock(&dp->lock);
}

/*
 * dp->lock orders this against plug, unplug and training in the HPD work.
 * An unplug during the modeset sets hpd_low from the IRQ, so the AUX
 * accesses and any training here end at once; the work then tears the
 * stream down under the same lock. Without a sink only the state is kept,
 * and the stream starts when the sink comes.
 */
static void mtk_dptx_bridge_atomic_enable(struct drm_bridge *bridge,
					  struct drm_atomic_commit *commit)
{
	struct mtk_dptx *dp = bridge_to_dptx(bridge);

	if (dp->broken || pm_runtime_resume_and_get(dp->dev))
		return;

	mutex_lock(&dp->lock);
	dp->enabled = true;
	mtk_dptx_resume_stream(dp);
	mutex_unlock(&dp->lock);
}

static void mtk_dptx_bridge_atomic_disable(struct drm_bridge *bridge,
					   struct drm_atomic_commit *commit)
{
	struct mtk_dptx *dp = bridge_to_dptx(bridge);
	bool was_enabled;

	mutex_lock(&dp->lock);
	mtk_dptx_video_stop(dp);
	was_enabled = dp->enabled;
	dp->enabled = false;
	mutex_unlock(&dp->lock);

	if (was_enabled)
		pm_runtime_put(dp->dev);
}

static void mtk_dptx_bridge_hpd_enable(struct drm_bridge *bridge)
{
	struct mtk_dptx *dp = bridge_to_dptx(bridge);
	bool level;

	if (dp->broken)
		return;
	if (pm_runtime_resume_and_get(dp->dev)) {
		dev_err(dp->dev, "cannot power up for HPD\n");
		return;
	}

	mutex_lock(&dp->lock);
	dp->hpd_on = true;
	mtk_dptx_hpd_irq_enable(dp, true);
	level = mtk_dptx_hpd_level(dp);
	WRITE_ONCE(dp->hpd_low, !level);
	mutex_unlock(&dp->lock);

	enable_irq(dp->irq);
	/* a sink that is already there gives no edge */
	if (level) {
		spin_lock_irq(&dp->irq_lock);
		dp->hpd_events |= HPD_CONNECT;
		spin_unlock_irq(&dp->irq_lock);
		mod_delayed_work(system_long_wq, &dp->hpd_work,
				 msecs_to_jiffies(DPTX_HPD_DEBOUNCE_MS));
	}
}

static void mtk_dptx_bridge_hpd_disable(struct drm_bridge *bridge)
{
	struct mtk_dptx *dp = bridge_to_dptx(bridge);

	mutex_lock(&dp->lock);
	if (!dp->hpd_on) {
		mutex_unlock(&dp->lock);
		return;
	}
	/*
	 * No cancel_delayed_work_sync() here: the work may wait for the bridge
	 * HPD mutex we are called with. Clearing hpd_on under dp->lock keeps it
	 * off the hardware instead.
	 */
	dp->hpd_on = false;
	disable_irq(dp->irq);
	cancel_delayed_work(&dp->hpd_work);
	if (dp->plugged)
		mtk_dptx_unplug(dp);
	mtk_dptx_hpd_irq_enable(dp, false);
	mutex_unlock(&dp->lock);

	pm_runtime_put(dp->dev);
}

static const struct drm_bridge_funcs mtk_dptx_bridge_funcs = {
	.attach = mtk_dptx_bridge_attach,
	.detach = mtk_dptx_bridge_detach,
	.detect = mtk_dptx_bridge_detect,
	.edid_read = mtk_dptx_bridge_edid_read,
	.mode_valid = mtk_dptx_bridge_mode_valid,
	.mode_set = mtk_dptx_bridge_mode_set,
	.atomic_enable = mtk_dptx_bridge_atomic_enable,
	.atomic_disable = mtk_dptx_bridge_atomic_disable,
	.hpd_enable = mtk_dptx_bridge_hpd_enable,
	.hpd_disable = mtk_dptx_bridge_hpd_disable,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
};

/* ------------------------------------------------------------- power */

/*
 * Runtime PM holds what the HPD detector in the MAC needs: both power
 * domains (device links), the dp0 mux at 26 MHz and the MAC power word.
 * The PHY and its lane mux are only written between plug and unplug:
 * the phy domain and Type-C port 0 are shared with USB3. Dropping our
 * domain vote is safe, the xsphy driver keeps no runtime PM and so holds
 * the domain on for as long as it is bound.
 */
static int mtk_dptx_runtime_resume(struct device *dev)
{
	struct mtk_dptx *dp = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(dp->mux_clk);
	if (ret)
		return ret;
	mtk_dptx_mac_power(dp, true);
	mtk_dptx_init_mac(dp);
	return 0;
}

static int mtk_dptx_runtime_suspend(struct device *dev)
{
	struct mtk_dptx *dp = dev_get_drvdata(dev);

	mtk_dptx_hpd_irq_enable(dp, false);
	mtk_dptx_mac_power(dp, false);
	clk_disable_unprepare(dp->mux_clk);
	return 0;
}

static int mtk_dptx_suspend(struct device *dev)
{
	struct mtk_dptx *dp = dev_get_drvdata(dev);
	bool hpd_on;

	if (dp->broken)
		return 0;

	mutex_lock(&dp->lock);
	hpd_on = dp->hpd_on;
	dp->hpd_on = false;
	mutex_unlock(&dp->lock);
	if (hpd_on)
		disable_irq(dp->irq);
	cancel_delayed_work_sync(&dp->hpd_work);

	mutex_lock(&dp->lock);
	if (dp->plugged) {
		mtk_dptx_unplug(dp);
		dp->resync = true;
	}
	dp->hpd_on = hpd_on;
	mutex_unlock(&dp->lock);

	return pm_runtime_force_suspend(dev);
}

static int mtk_dptx_resume(struct device *dev)
{
	struct mtk_dptx *dp = dev_get_drvdata(dev);
	bool level = false;
	int ret;

	if (dp->broken)
		return 0;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;

	mutex_lock(&dp->lock);
	if (dp->hpd_on) {
		mtk_dptx_hpd_irq_enable(dp, true);
		level = mtk_dptx_hpd_level(dp);
		WRITE_ONCE(dp->hpd_low, !level);
		enable_irq(dp->irq);
	}
	mutex_unlock(&dp->lock);

	/* the sink may have gone while we slept: let the work tell DRM */
	spin_lock_irq(&dp->irq_lock);
	dp->hpd_events |= level ? HPD_CONNECT : 0;
	spin_unlock_irq(&dp->irq_lock);
	mod_delayed_work(system_long_wq, &dp->hpd_work, msecs_to_jiffies(DPTX_HPD_DEBOUNCE_MS));
	return 0;
}

static const struct dev_pm_ops mtk_dptx_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(mtk_dptx_suspend, mtk_dptx_resume)
	RUNTIME_PM_OPS(mtk_dptx_runtime_suspend, mtk_dptx_runtime_resume, NULL)
};

/* ------------------------------------------------------------- probe */

/* runs before the IRQ is freed and before runtime PM is disabled */
static void mtk_dptx_quiesce(void *data)
{
	struct mtk_dptx *dp = data;
	bool hpd_on;

	mutex_lock(&dp->lock);
	hpd_on = dp->hpd_on;
	dp->hpd_on = false;
	mutex_unlock(&dp->lock);
	if (hpd_on)
		disable_irq(dp->irq);
	cancel_delayed_work_sync(&dp->hpd_work);
	if (hpd_on)
		pm_runtime_put_sync(dp->dev);
}

static int mtk_dptx_get_resources(struct mtk_dptx *dp, struct platform_device *pdev)
{
	static const char * const pd_names[] = { "dp-tx", "phy" };
	const struct dev_pm_domain_attach_data pd_data = {
		.pd_names = pd_names,
		.num_pd_names = ARRAY_SIZE(pd_names),
	};
	struct device *dev = dp->dev;
	struct resource res;
	u32 mhz;
	int i, ret;

	for (i = DPTX_REG_MAC; i <= DPTX_REG_PHY; i++) {
		dp->regs[i] = devm_platform_ioremap_resource(pdev, i);
		if (IS_ERR(dp->regs[i]))
			return dev_err_probe(dev, PTR_ERR(dp->regs[i]), "reg %d\n", i);
	}
	/* single words inside blocks other drivers may own: mapped, not claimed */
	for (i = DPTX_REG_PHY_MUX; i < DPTX_NUM_REGS; i++) {
		ret = of_address_to_resource(dev->of_node, i, &res);
		if (ret)
			return dev_err_probe(dev, ret, "reg %d\n", i);
		dp->regs[i] = devm_ioremap(dev, res.start, resource_size(&res));
		if (!dp->regs[i])
			return -ENOMEM;
	}

	dp->mux_clk = devm_clk_get(dev, "mux");
	if (IS_ERR(dp->mux_clk))
		return dev_err_probe(dev, PTR_ERR(dp->mux_clk), "mux clock\n");
	dp->ref_clk = devm_clk_get(dev, "ref");
	if (IS_ERR(dp->ref_clk))
		return dev_err_probe(dev, PTR_ERR(dp->ref_clk), "ref clock\n");
	/* the MAC runs from the 26 MHz reference (mtk_drm_dp_probe_v2, 6494-6501) */
	ret = clk_set_parent(dp->mux_clk, dp->ref_clk);
	if (ret)
		return dev_err_probe(dev, ret, "mux parent\n");

	ret = devm_pm_domain_attach_list(dev, &pd_data, &dp->pd_list);
	if (ret < 0)
		return dev_err_probe(dev, ret, "power domains\n");
	if (ret != ARRAY_SIZE(pd_names))
		return dev_err_probe(dev, -ENODEV, "power domains\n");

	dp->irq = platform_get_irq(pdev, 0);
	if (dp->irq < 0)
		return dp->irq;
	ret = devm_request_irq(dev, dp->irq, mtk_dptx_irq, IRQF_NO_AUTOEN, dev_name(dev), dp);
	if (ret)
		return dev_err_probe(dev, ret, "irq\n");

	ret = drm_of_get_data_lanes_count_ep(dev->of_node, 1, 0, 1, 4);
	if (ret < 0)
		return dev_err_probe(dev, ret, "data-lanes\n");
	dp->max_lanes = min(ret >= 4 ? 4 : ret >= 2 ? 2 : 1, DPTX_MAX_LANES);

	dp->max_rate = DP_LINK_BW_8_1;	/* mt8196_dp_data.max_link_rate, 6593 */
	if (!of_property_read_u32(dev->of_node, "max-linkrate-mhz", &mhz))
		dp->max_rate = min_t(u8, dp->max_rate, drm_dp_link_rate_to_bw_code(mhz * 100));

	return devm_pm_runtime_enable(dev);
}

static int mtk_dptx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_dptx *dp;
	int ret;

	dp = devm_drm_bridge_alloc(dev, struct mtk_dptx, bridge, &mtk_dptx_bridge_funcs);
	if (IS_ERR(dp))
		return PTR_ERR(dp);

	dp->dev = dev;
	platform_set_drvdata(pdev, dp);
	spin_lock_init(&dp->irq_lock);
	INIT_DELAYED_WORK(&dp->hpd_work, mtk_dptx_hpd_work);
	ret = devm_mutex_init(dev, &dp->lock);
	if (ret)
		return ret;

	drm_dp_aux_init(&dp->aux);
	dp->aux.name = "mtk-dp-tx-v2";
	dp->aux.dev = dev;
	dp->aux.transfer = mtk_dptx_aux_transfer;

	/*
	 * DP_INTF0 waits for this bridge before it binds into the DRM device
	 * the panel lives in. Only a deferral or a lack of memory keeps the
	 * bridge away; any other failure registers it as a bridge that never
	 * reports a sink, so the panel comes up either way.
	 */
	ret = mtk_dptx_get_resources(dp, pdev);
	if (ret == -EPROBE_DEFER || ret == -ENOMEM)
		return ret;
	if (ret) {
		dev_err(dev, "DP-TX unusable (%d), registered without a sink\n", ret);
		dp->broken = true;
	} else {
		ret = devm_add_action_or_reset(dev, mtk_dptx_quiesce, dp);
		if (ret)
			return ret;
	}

	dp->bridge.of_node = dev->of_node;
	dp->bridge.type = DRM_MODE_CONNECTOR_DisplayPort;
	/* a broken DP-TX still answers detect, so the connector is never "unknown" */
	dp->bridge.ops = DRM_BRIDGE_OP_DETECT;
	if (!dp->broken)
		dp->bridge.ops |= DRM_BRIDGE_OP_EDID | DRM_BRIDGE_OP_HPD;

	return devm_drm_bridge_add(dev, &dp->bridge);
}

static const struct of_device_id mtk_dptx_of_match[] = {
	{ .compatible = "mediatek,mt8196-dp-tx" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_dptx_of_match);

static struct platform_driver mtk_dptx_driver = {
	.probe = mtk_dptx_probe,
	.driver = {
		.name = "mediatek-dp-tx-v2",
		.of_match_table = mtk_dptx_of_match,
		.pm = pm_ptr(&mtk_dptx_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mtk_dptx_driver);

MODULE_DESCRIPTION("MediaTek MT8196 DisplayPort transmitter");
MODULE_LICENSE("GPL");
