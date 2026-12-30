// SPDX-License-Identifier: GPL-2.0-only
/*
 * Raw capture through the input stage of the Amlogic A9 ISP
 *
 * Copyright (C) 2026 Da Xue <da@libre.computer>
 *
 * Register layout and sequences are taken from Amlogic's ISP5 driver,
 * Copyright (C) 2025 Amlogic, Inc.
 *
 * Each camera receiver feeds an input stage (IPP) of the ISP. The IPP can send
 * its pixels past the image processor, to a "user" write DMA. This driver sets
 * up only that route, so there is no image processing and there are no
 * statistics. The IPP also has a pattern generator, which works as a source
 * when no camera is connected.
 *
 * A driver for the whole ISP has to take over the registers used here. Offsets
 * are from the start of the ISP, n is the receiver (0 or 2):
 *
 *   0x10000           MIPI_ISP_CTRL0        shared, resets
 *   0x10800 + n*0x100 PRE_PROCESS_CTL       crop enable
 *   0x10804 + n*0x100 PRE_PROCESS_CROP_START
 *   0x10808 + n*0x100 PRE_PROCESS_CROP_SIZE
 *   0x1087c + n*0x100 PRE_4MUX2_CTL         channel 0 fields
 *   0x10888 + n*0x100 PRE_TOP_CTRL
 *   0x10898 + n*0x100 PRE_TOP_CTRL1         pattern timing, also n + 1
 *   0x108a8 + n*0x100 PRE_TMG_SIZE_TOTAL    pattern, also n + 1
 *   0x108b4 + n*0x100 PRE_TMG_SIZE_IDX      pattern, also n + 1
 *   0x108b8 + n*0x100 PRE_TMG_CTRL0         pattern, also n + 1
 *   0x1400c           MIPI_INTF_DPATH3      shared, inputs of user DMA 0 and 2
 *   0x14014           MIPI_INTF_DPATH5      shared, channel separation off
 *   0x14044           MIPI_INTF_CTRL1       shared, fields of receivers 0 and 2
 *   0x14054           MIPI_INTF_CTRL5       shared, fields of receivers 0 and 2
 *   0x14058           MIPI_INTF_IRQ_EN      shared, user DMA 0 and 2
 *   0x1405c           MIPI_INTF_IRQ_CLR     shared, user DMA 0 and 2
 *   0x14060           MIPI_INTF_IRQ_STATUS  shared, user DMA 0 and 2
 *   0x17500 + n*0x80  IDWMIF, user DMA n    channel 0
 *
 * and the "intf" interrupt.
 *
 * The registers are behind the VAPB bus. They need the VAPB clock, the ISP clock
 * and the ISP power domain: an access without the ISP clock never returns and
 * hangs the CPU. The debug messages of this driver name each step, so that the
 * last one shows where that happened.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/spinlock.h>

#include <media/media-device.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#define A9_ISP_NAME			"a9-isp-raw"

/* Resets */
#define MIPI_ISP_CTRL0			0x10000
#define ISP_RST_CSI_IPP_TOP		BIT(1)
#define ISP_RST_CORE			BIT(2)
#define ISP_RST_TOP_CTRL		BIT(5)
#define ISP_RST_MIPI_INTF		BIT(6)
#define ISP_RST_RDMA_TRIGGER		BIT(7)
#define ISP_RST_VENC_SYNC		BIT(8)
#define ISP_RST_ALL			(ISP_RST_CSI_IPP_TOP | ISP_RST_CORE | \
					 ISP_RST_TOP_CTRL | ISP_RST_MIPI_INTF | \
					 ISP_RST_RDMA_TRIGGER | ISP_RST_VENC_SYNC)

/* Input stage of receiver n */
#define IPP_REG(n, reg)			(0x10800 + (n) * 0x100 + (reg))
#define PRE_PROCESS_CTL			0x00
#define PRE_CTL_CROP_EN			BIT(21)
#define PRE_PROCESS_CROP_START		0x04
#define PRE_PROCESS_CROP_SIZE		0x08
#define PRE_CROP_HSIZE			GENMASK(31, 16)
#define PRE_CROP_VSIZE			GENMASK(15, 0)
#define PRE_4MUX2_CTL			0x7c
#define PRE_4MUX2_CH0_VC		GENMASK(9, 8)
#define PRE_4MUX2_CH0_MASK_EN		BIT(16)
#define PRE_4MUX2_CH0_SS_SEL		BIT(20)
#define PRE_TOP_CTRL			0x88
#define PRE_TOP_MULTI_VC		BIT(5)
#define PRE_TOP_RO_ENABLE		BIT(21)
#define PRE_TOP_CTRL1			0x98
#define PRE_TOP1_TMG_EN			BIT(18)

/* Pattern generator of receiver n */
#define PRE_TMG_SIZE_TOTAL		0xa8
#define PRE_TMG_VTOTAL			GENMASK(31, 16)
#define PRE_TMG_HTOTAL			GENMASK(15, 0)
#define PRE_TMG_SIZE_IDX		0xb4
#define PRE_TMG_YIDX_SCALE		GENMASK(27, 16)
#define PRE_TMG_XIDX_SCALE		GENMASK(11, 0)
#define PRE_TMG_CTRL0			0xb8
#define PRE_TMG_PAT_EN			BIT(0)
#define PRE_TMG_PAT_ROLL		BIT(1)
#define PRE_TMG_PAT_VERTICAL		BIT(2)
#define PRE_TMG_PAT_XPHS_OFST		GENMASK(5, 4)
#define PRE_TMG_PAT_RATIO		GENMASK(17, 8)
#define PRE_TMG_PAT_MODE		GENMASK(31, 30)

/* Routing between the input stages and the write DMAs */
#define MIPI_INTF_DPATH3		0x1400c
#define INTF_DPATH3_DMA_SRC_MASK(n)	(0xf << (4 * (n)))
#define INTF_DPATH3_DMA_SRC(n)		((n) << (4 * (n)))
#define MIPI_INTF_DPATH5		0x14014
#define INTF_DPATH5_VC_SEP		GENMASK(11, 8)
#define INTF_DPATH5_VC_SEP_OFF		0xf
#define MIPI_INTF_CTRL1			0x14044
#define INTF_CTRL1_FORCE_OTHER(n)	BIT(16 + (n))
#define INTF_CTRL1_BITS_MASK(n)		(0x3U << (24 + 2 * (n)))
#define INTF_CTRL1_BITS_10(n)		(0x1U << (24 + 2 * (n)))
#define INTF_CTRL1_BITS_12(n)		(0x2U << (24 + 2 * (n)))
#define MIPI_INTF_CTRL5			0x14054
#define INTF_CTRL5_LOSS_EN(n)		BIT(n)
#define INTF_CTRL5_LOSS_MODE(n)		BIT(4 + (n))
#define INTF_CTRL5_YUV420(n)		BIT(16 + (n))
#define INTF_CTRL5_2PLANE(n)		BIT(28 + (n))
#define MIPI_INTF_IRQ_EN		0x14058
#define MIPI_INTF_IRQ_CLR		0x1405c
#define MIPI_INTF_IRQ_STATUS		0x14060
#define INTF_IRQ_DMA_END(n)		BIT(6 + (n))
#define INTF_IRQ_DMA_ERR(n)		BIT(14 + (n))
#define INTF_IRQ_DMA(n)			(INTF_IRQ_DMA_END(n) | INTF_IRQ_DMA_ERR(n))

/* User write DMA n, channel 0 */
#define DMA_REG(n, reg)			(0x17500 + (n) * 0x80 + (reg))
#define IDWMIF_BADDR			0x00
#define IDWMIF_BADDR_SHIFT		4
#define IDWMIF_CFG			0x04
#define IDWMIF_CFG_EN			BIT(0)
#define IDWMIF_CFG_BITS			GENMASK(4, 1)
#define IDWMIF_CFG_BITS_16		2
#define IDWMIF_CFG_PACK			GENMASK(7, 5)
#define IDWMIF_CFG_PACK_1X		0
#define IDWMIF_CFG_STRIDE		GENMASK(20, 8)
#define IDWMIF_CFG_STRIDE_UNIT		16
#define IDWMIF_DDR_LOOP			0x0c
#define IDWMIF_DDR_LOOP_MAX		GENMASK(12, 0)
#define IDWMIF_DDR_LOOP_EN		BIT(31)
#define IDWMIF_LEN_SIZE			0x10
#define IDWMIF_LEN_SIZE_LINES		GENMASK(13, 0)
#define IDWMIF_LEN_SIZE_CNT		GENMASK(31, 28)
#define IDWMIF_FRM_CTRL			0x74
#define IDWMIF_FRM_CTRL_EOL_SEL		BIT(24)
#define IDWMIF_FRM_CTRL_VMODE_SEL	BIT(26)

#define A9_ISP_MIN_WIDTH		160
#define A9_ISP_MAX_WIDTH		8192
#define A9_ISP_MIN_HEIGHT		120
#define A9_ISP_MAX_HEIGHT		6144
#define A9_ISP_DEF_WIDTH		1920
#define A9_ISP_DEF_HEIGHT		1080
#define A9_ISP_STRIDE_ALIGN		64

/* Size of a pattern frame with its blanking, the values Amlogic uses */
#define A9_ISP_PATTERN_HTOTAL		5000
#define A9_ISP_PATTERN_VTOTAL		6000

#define A9_ISP_STOP_TIMEOUT_MS		500

#define A9_ISP_NUM_RECEIVERS		4

struct a9_isp;

struct a9_isp_format {
	u32 fourcc;
	u32 code;
	u8 bits;
};

struct a9_isp_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

/*
 * struct a9_isp_path - one receiver with its input stage and write DMA
 *
 * @isp: the ISP
 * @id: number of the receiver, the input stage and the DMA
 * @media_dev: media device of this path
 * @v4l2_dev: V4L2 device of this path
 * @notifier: waits for the adapter
 * @ctrls: controls of the video node
 * @test_pattern: test pattern control
 * @vdev: video node
 * @pad: sink pad of the video node
 * @pipe: media pipeline
 * @queue: buffer queue
 * @lock: serializes the ioctls and the queue
 * @pix: format of the frames
 * @fmt: entry of @pix in the format table
 * @src_pad: pad of the adapter while it streams, NULL for the pattern
 * @dummy_virt: cookie of the buffer that takes frames nobody waits for
 * @dummy_dma: address of that buffer
 * @stopped: the DMA has finished its last frame
 * @buf_lock: protects the members below and the DMA registers of the path
 * @pending: buffers that wait for a frame
 * @active: buffer the DMA writes, NULL for the dummy buffer
 * @sequence: number of the current frame
 * @streaming: the DMA is on
 * @stopping: stop the DMA at the end of the frame
 */
struct a9_isp_path {
	struct a9_isp *isp;
	unsigned int id;

	struct media_device media_dev;
	struct v4l2_device v4l2_dev;
	struct v4l2_async_notifier notifier;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *test_pattern;
	struct video_device vdev;
	struct media_pad pad;
	struct media_pipeline pipe;
	struct vb2_queue queue;
	struct mutex lock;

	struct v4l2_pix_format pix;
	const struct a9_isp_format *fmt;
	struct media_pad *src_pad;

	void *dummy_virt;
	dma_addr_t dummy_dma;
	struct completion stopped;

	spinlock_t buf_lock;
	struct list_head pending;
	struct a9_isp_buffer *active;
	u32 sequence;
	bool streaming;
	bool stopping;
};

/*
 * struct a9_isp - the ISP
 *
 * @dev: device
 * @base: registers. Access them only while the device is runtime resumed.
 * @clks: clocks
 * @pds: power domains
 * @irq: "intf" interrupt, enabled only while the device is runtime resumed
 * @lock: protects the registers that the paths share
 * @paths: paths by receiver, NULL if the device tree does not enable it
 */
struct a9_isp {
	struct device *dev;
	void __iomem *base;
	struct clk_bulk_data clks[4];
	struct dev_pm_domain_list *pds;
	int irq;
	spinlock_t lock;
	struct a9_isp_path *paths[A9_ISP_NUM_RECEIVERS];
};

static const struct a9_isp_format a9_isp_formats[] = {
	{ V4L2_PIX_FMT_SRGGB10, MEDIA_BUS_FMT_SRGGB10_1X10, 10 },
	{ V4L2_PIX_FMT_SBGGR10, MEDIA_BUS_FMT_SBGGR10_1X10, 10 },
	{ V4L2_PIX_FMT_SGBRG10, MEDIA_BUS_FMT_SGBRG10_1X10, 10 },
	{ V4L2_PIX_FMT_SGRBG10, MEDIA_BUS_FMT_SGRBG10_1X10, 10 },
	{ V4L2_PIX_FMT_SRGGB12, MEDIA_BUS_FMT_SRGGB12_1X12, 12 },
	{ V4L2_PIX_FMT_SBGGR12, MEDIA_BUS_FMT_SBGGR12_1X12, 12 },
	{ V4L2_PIX_FMT_SGBRG12, MEDIA_BUS_FMT_SGBRG12_1X12, 12 },
	{ V4L2_PIX_FMT_SGRBG12, MEDIA_BUS_FMT_SGRBG12_1X12, 12 },
};

static const char * const a9_isp_test_patterns[] = {
	"Disabled",
	"Rolling Pattern",
};

static const char * const a9_isp_clk_names[] = {
	"vapb", "pclk", "isp", "dewarp"
};
static const char * const a9_isp_pd_names[] = { "isp", "opp" };

static inline struct a9_isp_buffer *to_a9_isp_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct a9_isp_buffer, vb);
}

/* Hardware */

static void a9_isp_write(struct a9_isp *isp, u32 reg, u32 val)
{
	writel(val, isp->base + reg);
}

static void a9_isp_update(struct a9_isp *isp, u32 reg, u32 mask, u32 val)
{
	u32 tmp = readl(isp->base + reg);

	writel((tmp & ~mask) | (val & mask), isp->base + reg);
}

static void a9_isp_reset(struct a9_isp *isp)
{
	a9_isp_update(isp, MIPI_ISP_CTRL0, ISP_RST_ALL, ISP_RST_ALL);
	a9_isp_update(isp, MIPI_ISP_CTRL0, ISP_RST_ALL, 0);

	/*
	 * Off is a precondition of the route used here: with separation on,
	 * one receiver takes the DMAs of all others.
	 */
	a9_isp_update(isp, MIPI_INTF_DPATH5, INTF_DPATH5_VC_SEP,
		      FIELD_PREP(INTF_DPATH5_VC_SEP, INTF_DPATH5_VC_SEP_OFF));
}

static void a9_isp_cfg_input(struct a9_isp_path *path)
{
	struct a9_isp *isp = path->isp;
	unsigned int n = path->id;

	a9_isp_write(isp, IPP_REG(n, PRE_PROCESS_CROP_START), 0);
	a9_isp_write(isp, IPP_REG(n, PRE_PROCESS_CROP_SIZE),
		     FIELD_PREP(PRE_CROP_HSIZE, path->pix.width) |
		     FIELD_PREP(PRE_CROP_VSIZE, path->pix.height));
	a9_isp_update(isp, IPP_REG(n, PRE_PROCESS_CTL),
		      PRE_CTL_CROP_EN, PRE_CTL_CROP_EN);
}

static void a9_isp_cfg_pattern(struct a9_isp_path *path, bool enable)
{
	struct a9_isp *isp = path->isp;
	u32 ctrl;

	ctrl = PRE_TMG_PAT_ROLL | PRE_TMG_PAT_VERTICAL |
	       FIELD_PREP(PRE_TMG_PAT_XPHS_OFST, 1) |
	       FIELD_PREP(PRE_TMG_PAT_RATIO, 64) |
	       FIELD_PREP(PRE_TMG_PAT_MODE, 1);
	if (enable)
		ctrl |= PRE_TMG_PAT_EN;

	/* The stages work in pairs, set up both of them */
	for (unsigned int n = path->id; n < path->id + 2; n++) {
		a9_isp_write(isp, IPP_REG(n, PRE_TMG_SIZE_TOTAL),
			     FIELD_PREP(PRE_TMG_HTOTAL, A9_ISP_PATTERN_HTOTAL) |
			     FIELD_PREP(PRE_TMG_VTOTAL, A9_ISP_PATTERN_VTOTAL));
		a9_isp_write(isp, IPP_REG(n, PRE_TMG_SIZE_IDX),
			     FIELD_PREP(PRE_TMG_XIDX_SCALE, 0xfff) |
			     FIELD_PREP(PRE_TMG_YIDX_SCALE, 0xff0));
		a9_isp_write(isp, IPP_REG(n, PRE_TMG_CTRL0), ctrl);
		a9_isp_update(isp, IPP_REG(n, PRE_TOP_CTRL1), PRE_TOP1_TMG_EN,
			      enable ? PRE_TOP1_TMG_EN : 0);
	}
}

/*
 * The input stage reaches the write DMA only in its "multi VC" mode. Use that
 * mode with virtual channel 0 alone.
 */
static void a9_isp_cfg_multi_vc(struct a9_isp_path *path, bool enable)
{
	struct a9_isp *isp = path->isp;
	unsigned int n = path->id;

	a9_isp_update(isp, IPP_REG(n, PRE_4MUX2_CTL),
		      PRE_4MUX2_CH0_SS_SEL | PRE_4MUX2_CH0_MASK_EN |
		      PRE_4MUX2_CH0_VC,
		      enable ? PRE_4MUX2_CH0_MASK_EN : 0);
	a9_isp_update(isp, IPP_REG(n, PRE_TOP_CTRL),
		      PRE_TOP_RO_ENABLE | PRE_TOP_MULTI_VC,
		      PRE_TOP_RO_ENABLE | (enable ? PRE_TOP_MULTI_VC : 0));
}

static void a9_isp_cfg_route(struct a9_isp_path *path)
{
	struct a9_isp *isp = path->isp;
	unsigned int n = path->id;

	guard(spinlock_irqsave)(&isp->lock);

	a9_isp_update(isp, MIPI_INTF_DPATH3, INTF_DPATH3_DMA_SRC_MASK(n),
		      INTF_DPATH3_DMA_SRC(n));

	/* One plane, no lines dropped */
	a9_isp_update(isp, MIPI_INTF_CTRL5,
		      INTF_CTRL5_LOSS_EN(n) | INTF_CTRL5_LOSS_MODE(n) |
		      INTF_CTRL5_YUV420(n) | INTF_CTRL5_2PLANE(n), 0);

	a9_isp_update(isp, MIPI_INTF_CTRL1,
		      INTF_CTRL1_BITS_MASK(n) | INTF_CTRL1_FORCE_OTHER(n),
		      (path->fmt->bits == 12 ? INTF_CTRL1_BITS_12(n) :
					       INTF_CTRL1_BITS_10(n)) |
		      INTF_CTRL1_FORCE_OTHER(n));

	/* Drop what an earlier stream left behind */
	a9_isp_write(isp, MIPI_INTF_IRQ_CLR, INTF_IRQ_DMA(n));
	a9_isp_update(isp, MIPI_INTF_IRQ_EN, INTF_IRQ_DMA(n), INTF_IRQ_DMA(n));
}

static void a9_isp_clear_route(struct a9_isp_path *path)
{
	struct a9_isp *isp = path->isp;
	unsigned int n = path->id;

	guard(spinlock_irqsave)(&isp->lock);

	a9_isp_update(isp, MIPI_INTF_IRQ_EN, INTF_IRQ_DMA(n), 0);
	a9_isp_update(isp, MIPI_INTF_CTRL1, INTF_CTRL1_FORCE_OTHER(n), 0);
}

static void a9_isp_cfg_dma(struct a9_isp_path *path)
{
	struct a9_isp *isp = path->isp;
	unsigned int n = path->id;

	/* The formats have 16 bits per pixel in memory */
	a9_isp_update(isp, DMA_REG(n, IDWMIF_CFG),
		      IDWMIF_CFG_STRIDE | IDWMIF_CFG_BITS | IDWMIF_CFG_PACK,
		      FIELD_PREP(IDWMIF_CFG_STRIDE, path->pix.bytesperline /
						    IDWMIF_CFG_STRIDE_UNIT) |
		      FIELD_PREP(IDWMIF_CFG_BITS, IDWMIF_CFG_BITS_16) |
		      FIELD_PREP(IDWMIF_CFG_PACK, IDWMIF_CFG_PACK_1X));
	a9_isp_update(isp, DMA_REG(n, IDWMIF_FRM_CTRL),
		      IDWMIF_FRM_CTRL_EOL_SEL | IDWMIF_FRM_CTRL_VMODE_SEL,
		      IDWMIF_FRM_CTRL_EOL_SEL | IDWMIF_FRM_CTRL_VMODE_SEL);
	a9_isp_write(isp, DMA_REG(n, IDWMIF_LEN_SIZE),
		     FIELD_PREP(IDWMIF_LEN_SIZE_LINES, path->pix.height) |
		     FIELD_PREP(IDWMIF_LEN_SIZE_CNT, 1));
	a9_isp_update(isp, DMA_REG(n, IDWMIF_DDR_LOOP),
		      IDWMIF_DDR_LOOP_MAX | IDWMIF_DDR_LOOP_EN, 0);
}

static void a9_isp_enable_dma(struct a9_isp_path *path, bool enable)
{
	a9_isp_update(path->isp, DMA_REG(path->id, IDWMIF_CFG), IDWMIF_CFG_EN,
		      enable ? IDWMIF_CFG_EN : 0);
}

/* Give the DMA the address for the next frame. Call with buf_lock held. */
static void a9_isp_set_addr(struct a9_isp_path *path)
{
	dma_addr_t addr = path->dummy_dma;

	if (path->active)
		addr = vb2_dma_contig_plane_dma_addr(&path->active->vb.vb2_buf, 0);

	a9_isp_write(path->isp, DMA_REG(path->id, IDWMIF_BADDR),
		     addr >> IDWMIF_BADDR_SHIFT);
}

/* Call with buf_lock held */
static void a9_isp_next_buffer(struct a9_isp_path *path)
{
	path->active = list_first_entry_or_null(&path->pending,
						struct a9_isp_buffer, list);
	if (path->active)
		list_del(&path->active->list);

	a9_isp_set_addr(path);
}

/* Interrupt */

static void a9_isp_path_irq(struct a9_isp_path *path, u32 status)
{
	struct a9_isp_buffer *buf;

	guard(spinlock_irqsave)(&path->buf_lock);

	if (!path->streaming)
		return;

	if (status & INTF_IRQ_DMA_ERR(path->id)) {
		dev_warn_ratelimited(path->isp->dev,
				     "receiver %u: write DMA error\n", path->id);
	} else {
		buf = path->active;
		path->active = NULL;
		if (buf) {
			buf->vb.sequence = path->sequence;
			buf->vb.field = V4L2_FIELD_NONE;
			buf->vb.vb2_buf.timestamp = ktime_get_ns();
			vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
		}
		path->sequence++;
	}

	if (path->stopping) {
		a9_isp_enable_dma(path, false);
		path->streaming = false;
		complete(&path->stopped);
		return;
	}

	/* After an error, use the same buffer again */
	if (path->active)
		a9_isp_set_addr(path);
	else
		a9_isp_next_buffer(path);
}

static irqreturn_t a9_isp_irq(int irq, void *data)
{
	struct a9_isp *isp = data;
	u32 status, mask = 0;

	for (unsigned int n = 0; n < A9_ISP_NUM_RECEIVERS; n++)
		if (isp->paths[n])
			mask |= INTF_IRQ_DMA(n);

	status = readl(isp->base + MIPI_INTF_IRQ_STATUS) & mask;
	if (!status)
		return IRQ_NONE;

	a9_isp_write(isp, MIPI_INTF_IRQ_CLR, status);

	for (unsigned int n = 0; n < A9_ISP_NUM_RECEIVERS; n++)
		if (status & INTF_IRQ_DMA(n))
			a9_isp_path_irq(isp->paths[n], status);

	return IRQ_HANDLED;
}

/* Buffer queue */

static int a9_isp_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			      unsigned int *num_planes, unsigned int sizes[],
			      struct device *alloc_devs[])
{
	struct a9_isp_path *path = vb2_get_drv_priv(q);

	if (*num_planes)
		return sizes[0] < path->pix.sizeimage ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = path->pix.sizeimage;

	return 0;
}

static int a9_isp_buf_prepare(struct vb2_buffer *vb)
{
	struct a9_isp_path *path = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < path->pix.sizeimage)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, path->pix.sizeimage);

	return 0;
}

static void a9_isp_buf_queue(struct vb2_buffer *vb)
{
	struct a9_isp_path *path = vb2_get_drv_priv(vb->vb2_queue);

	guard(spinlock_irqsave)(&path->buf_lock);

	list_add_tail(&to_a9_isp_buffer(vb)->list, &path->pending);
}

static void a9_isp_return_buffers(struct a9_isp_path *path,
				  enum vb2_buffer_state state)
{
	struct a9_isp_buffer *buf, *tmp;

	guard(spinlock_irqsave)(&path->buf_lock);

	if (path->active)
		vb2_buffer_done(&path->active->vb.vb2_buf, state);
	path->active = NULL;

	list_for_each_entry_safe(buf, tmp, &path->pending, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static int a9_isp_enable_source(struct a9_isp_path *path)
{
	struct v4l2_subdev *sd;

	if (!path->src_pad)
		return 0;

	sd = media_entity_to_v4l2_subdev(path->src_pad->entity);

	return v4l2_subdev_enable_streams(sd, path->src_pad->index, BIT(0));
}

static void a9_isp_disable_source(struct a9_isp_path *path)
{
	struct v4l2_subdev *sd;

	if (!path->src_pad)
		return;

	sd = media_entity_to_v4l2_subdev(path->src_pad->entity);
	v4l2_subdev_disable_streams(sd, path->src_pad->index, BIT(0));
}

static void a9_isp_hw_start(struct a9_isp_path *path)
{
	struct device *dev = path->isp->dev;

	dev_dbg(dev, "receiver %u: setting up the write DMA\n", path->id);
	scoped_guard(spinlock_irqsave, &path->buf_lock) {
		path->sequence = 0;
		path->stopping = false;
		reinit_completion(&path->stopped);

		a9_isp_cfg_dma(path);
		a9_isp_next_buffer(path);
		a9_isp_enable_dma(path, true);
		path->streaming = true;
	}

	dev_dbg(dev, "receiver %u: setting up the input stage\n", path->id);
	a9_isp_cfg_input(path);
	dev_dbg(dev, "receiver %u: setting up the route\n", path->id);
	a9_isp_cfg_route(path);
	dev_dbg(dev, "receiver %u: starting the input\n", path->id);
	a9_isp_cfg_pattern(path, !path->src_pad);
	a9_isp_cfg_multi_vc(path, true);
	dev_dbg(dev, "receiver %u: started\n", path->id);
}

static void a9_isp_hw_stop(struct a9_isp_path *path)
{
	scoped_guard(spinlock_irqsave, &path->buf_lock) {
		a9_isp_enable_dma(path, false);
		path->streaming = false;
	}

	a9_isp_cfg_pattern(path, false);
	a9_isp_clear_route(path);
	a9_isp_cfg_multi_vc(path, false);
}

static int a9_isp_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct a9_isp_path *path = vb2_get_drv_priv(q);
	bool pattern = v4l2_ctrl_g_ctrl(path->test_pattern);
	struct device *dev = path->isp->dev;
	int ret;

	path->src_pad = NULL;

	if (pattern) {
		if (path->pix.width >= A9_ISP_PATTERN_HTOTAL ||
		    path->pix.height >= A9_ISP_PATTERN_VTOTAL) {
			dev_dbg(dev, "frame too large for the test pattern\n");
			ret = -EINVAL;
			goto err_return_buffers;
		}
	} else {
		struct media_pad *pad = media_pad_remote_pad_unique(&path->pad);

		if (IS_ERR(pad)) {
			dev_dbg(dev, "receiver %u: no camera\n", path->id);
			ret = -ENOLINK;
			goto err_return_buffers;
		}

		ret = video_device_pipeline_start(&path->vdev, &path->pipe);
		if (ret)
			goto err_return_buffers;

		path->src_pad = pad;
	}

	path->dummy_virt = dma_alloc_attrs(dev, path->pix.sizeimage,
					   &path->dummy_dma, GFP_KERNEL,
					   DMA_ATTR_NO_KERNEL_MAPPING);
	if (!path->dummy_virt) {
		ret = -ENOMEM;
		goto err_pipeline_stop;
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		goto err_free_dummy;

	a9_isp_hw_start(path);

	ret = a9_isp_enable_source(path);
	if (ret)
		goto err_hw_stop;

	v4l2_ctrl_grab(path->test_pattern, true);

	return 0;

err_hw_stop:
	a9_isp_hw_stop(path);
	pm_runtime_put_sync(dev);
err_free_dummy:
	dma_free_attrs(dev, path->pix.sizeimage, path->dummy_virt,
		       path->dummy_dma, DMA_ATTR_NO_KERNEL_MAPPING);
err_pipeline_stop:
	if (path->src_pad)
		video_device_pipeline_stop(&path->vdev);
	path->src_pad = NULL;
err_return_buffers:
	a9_isp_return_buffers(path, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void a9_isp_stop_streaming(struct vb2_queue *q)
{
	struct a9_isp_path *path = vb2_get_drv_priv(q);
	struct device *dev = path->isp->dev;

	/* Let the DMA finish its frame, so it does not write to freed memory */
	scoped_guard(spinlock_irqsave, &path->buf_lock)
		path->stopping = true;

	if (!wait_for_completion_timeout(&path->stopped,
					 msecs_to_jiffies(A9_ISP_STOP_TIMEOUT_MS)))
		dev_warn(dev, "receiver %u: no frame end before the stop\n",
			 path->id);

	a9_isp_disable_source(path);
	a9_isp_hw_stop(path);
	pm_runtime_put_sync(dev);

	a9_isp_return_buffers(path, VB2_BUF_STATE_ERROR);
	dma_free_attrs(dev, path->pix.sizeimage, path->dummy_virt,
		       path->dummy_dma, DMA_ATTR_NO_KERNEL_MAPPING);

	if (path->src_pad)
		video_device_pipeline_stop(&path->vdev);
	path->src_pad = NULL;

	v4l2_ctrl_grab(path->test_pattern, false);
}

static const struct vb2_ops a9_isp_vb2_ops = {
	.queue_setup = a9_isp_queue_setup,
	.buf_prepare = a9_isp_buf_prepare,
	.buf_queue = a9_isp_buf_queue,
	.start_streaming = a9_isp_start_streaming,
	.stop_streaming = a9_isp_stop_streaming,
};

/* Video node */

static const struct a9_isp_format *a9_isp_find_format(u32 fourcc)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(a9_isp_formats); i++)
		if (a9_isp_formats[i].fourcc == fourcc)
			return &a9_isp_formats[i];

	return NULL;
}

static const struct a9_isp_format *a9_isp_adjust_format(struct v4l2_pix_format *pix)
{
	const struct a9_isp_format *fmt = a9_isp_find_format(pix->pixelformat);

	if (!fmt)
		fmt = &a9_isp_formats[0];

	/* The crop unit needs even sizes */
	v4l_bound_align_image(&pix->width, A9_ISP_MIN_WIDTH, A9_ISP_MAX_WIDTH, 1,
			      &pix->height, A9_ISP_MIN_HEIGHT,
			      A9_ISP_MAX_HEIGHT, 1, 0);

	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = ALIGN(pix->width * 2, A9_ISP_STRIDE_ALIGN);
	pix->sizeimage = pix->bytesperline * pix->height;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	pix->xfer_func = V4L2_XFER_FUNC_NONE;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;

	return fmt;
}

static int a9_isp_querycap(struct file *file, void *fh,
			   struct v4l2_capability *cap)
{
	strscpy(cap->driver, A9_ISP_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Amlogic A9 ISP raw capture", sizeof(cap->card));

	return 0;
}

static int a9_isp_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	unsigned int index = f->index;

	for (unsigned int i = 0; i < ARRAY_SIZE(a9_isp_formats); i++) {
		if (f->mbus_code && f->mbus_code != a9_isp_formats[i].code)
			continue;

		if (index--)
			continue;

		f->pixelformat = a9_isp_formats[i].fourcc;
		return 0;
	}

	return -EINVAL;
}

static int a9_isp_enum_framesizes(struct file *file, void *fh,
				  struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || !a9_isp_find_format(fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = A9_ISP_MIN_WIDTH;
	fsize->stepwise.max_width = A9_ISP_MAX_WIDTH;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = A9_ISP_MIN_HEIGHT;
	fsize->stepwise.max_height = A9_ISP_MAX_HEIGHT;
	fsize->stepwise.step_height = 2;

	return 0;
}

static int a9_isp_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct a9_isp_path *path = video_drvdata(file);

	f->fmt.pix = path->pix;

	return 0;
}

static int a9_isp_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	a9_isp_adjust_format(&f->fmt.pix);

	return 0;
}

static int a9_isp_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct a9_isp_path *path = video_drvdata(file);

	if (vb2_is_busy(&path->queue))
		return -EBUSY;

	path->fmt = a9_isp_adjust_format(&f->fmt.pix);
	path->pix = f->fmt.pix;

	return 0;
}

static const struct v4l2_ioctl_ops a9_isp_ioctl_ops = {
	.vidioc_querycap = a9_isp_querycap,
	.vidioc_enum_fmt_vid_cap = a9_isp_enum_fmt,
	.vidioc_enum_framesizes = a9_isp_enum_framesizes,
	.vidioc_g_fmt_vid_cap = a9_isp_g_fmt,
	.vidioc_try_fmt_vid_cap = a9_isp_try_fmt,
	.vidioc_s_fmt_vid_cap = a9_isp_s_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations a9_isp_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

static int a9_isp_link_validate(struct media_link *link)
{
	struct video_device *vdev =
		media_entity_to_video_device(link->sink->entity);
	struct a9_isp_path *path = video_get_drvdata(vdev);
	struct v4l2_subdev *sd =
		media_entity_to_v4l2_subdev(link->source->entity);
	struct v4l2_subdev_format src = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = link->source->index,
	};
	int ret;

	ret = v4l2_subdev_call_state_active(sd, pad, get_fmt, &src);
	if (ret)
		return ret;

	if (src.format.code != path->fmt->code ||
	    src.format.width != path->pix.width ||
	    src.format.height != path->pix.height) {
		dev_dbg(path->isp->dev,
			"receiver %u: source is 0x%04x %ux%u, capture is 0x%04x %ux%u\n",
			path->id, src.format.code, src.format.width,
			src.format.height, path->fmt->code, path->pix.width,
			path->pix.height);
		return -EPIPE;
	}

	return 0;
}

static const struct media_entity_operations a9_isp_entity_ops = {
	.link_validate = a9_isp_link_validate,
};

static int a9_isp_video_register(struct a9_isp_path *path)
{
	struct video_device *vdev = &path->vdev;
	struct vb2_queue *q = &path->queue;
	int ret;

	path->pix.width = A9_ISP_DEF_WIDTH;
	path->pix.height = A9_ISP_DEF_HEIGHT;
	path->fmt = a9_isp_adjust_format(&path->pix);

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->drv_priv = path;
	q->ops = &a9_isp_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct a9_isp_buffer);
	q->dev = path->isp->dev;
	q->lock = &path->lock;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	path->pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &path->pad);
	if (ret)
		return ret;

	snprintf(vdev->name, sizeof(vdev->name), "%s%u", A9_ISP_NAME, path->id);
	vdev->fops = &a9_isp_fops;
	vdev->ioctl_ops = &a9_isp_ioctl_ops;
	vdev->entity.ops = &a9_isp_entity_ops;
	vdev->v4l2_dev = &path->v4l2_dev;
	vdev->ctrl_handler = &path->ctrls;
	vdev->queue = q;
	vdev->lock = &path->lock;
	vdev->release = video_device_release_empty;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
			    V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, path);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		media_entity_cleanup(&vdev->entity);

	return ret;
}

/* Link to the adapter */

static int a9_isp_notify_bound(struct v4l2_async_notifier *notifier,
			       struct v4l2_subdev *sd,
			       struct v4l2_async_connection *asc)
{
	struct a9_isp_path *path =
		container_of(notifier, struct a9_isp_path, notifier);
	int pad;

	pad = media_entity_get_fwnode_pad(&sd->entity, sd->fwnode,
					  MEDIA_PAD_FL_SOURCE);
	if (pad < 0)
		return pad;

	return media_create_pad_link(&sd->entity, pad, &path->vdev.entity, 0,
				     MEDIA_LNK_FL_ENABLED |
				     MEDIA_LNK_FL_IMMUTABLE);
}

static int a9_isp_notify_complete(struct v4l2_async_notifier *notifier)
{
	struct a9_isp_path *path =
		container_of(notifier, struct a9_isp_path, notifier);

	return v4l2_device_register_subdev_nodes(&path->v4l2_dev);
}

static const struct v4l2_async_notifier_operations a9_isp_notify_ops = {
	.bound = a9_isp_notify_bound,
	.complete = a9_isp_notify_complete,
};

static int a9_isp_async_register(struct a9_isp_path *path,
				 struct fwnode_handle *fwnode)
{
	struct v4l2_async_connection *asc;
	struct fwnode_handle *ep;
	int ret;

	v4l2_async_nf_init(&path->notifier, &path->v4l2_dev);

	/* Without an enabled adapter, only the test pattern can be captured */
	ep = fwnode_graph_get_endpoint_by_id(fwnode, 0, 0, 0);
	if (!ep)
		return 0;

	asc = v4l2_async_nf_add_fwnode_remote(&path->notifier, ep,
					      struct v4l2_async_connection);
	fwnode_handle_put(ep);
	if (IS_ERR(asc)) {
		ret = PTR_ERR(asc);
		goto err_cleanup;
	}

	path->notifier.ops = &a9_isp_notify_ops;
	ret = v4l2_async_nf_register(&path->notifier);
	if (ret)
		goto err_cleanup;

	return 0;

err_cleanup:
	v4l2_async_nf_cleanup(&path->notifier);
	return ret;
}

/* Paths */

static void a9_isp_path_unregister(struct a9_isp_path *path)
{
	v4l2_async_nf_unregister(&path->notifier);
	v4l2_async_nf_cleanup(&path->notifier);
	vb2_video_unregister_device(&path->vdev);
	media_entity_cleanup(&path->vdev.entity);
	media_device_unregister(&path->media_dev);
	v4l2_device_unregister(&path->v4l2_dev);
	v4l2_ctrl_handler_free(&path->ctrls);
	media_device_cleanup(&path->media_dev);
	mutex_destroy(&path->lock);
}

static int a9_isp_path_register(struct a9_isp *isp, struct fwnode_handle *fwnode)
{
	struct device *dev = isp->dev;
	struct a9_isp_path *path;
	u32 id;
	int ret;

	ret = fwnode_property_read_u32(fwnode, "reg", &id);
	if (ret)
		return ret;

	/* Receivers 1 and 3 share the input stage of the one before them */
	if ((id != 0 && id != 2) || isp->paths[id])
		return -EINVAL;

	path = devm_kzalloc_obj(dev, *path);
	if (!path)
		return -ENOMEM;

	path->isp = isp;
	path->id = id;
	mutex_init(&path->lock);
	spin_lock_init(&path->buf_lock);
	INIT_LIST_HEAD(&path->pending);
	init_completion(&path->stopped);

	strscpy(path->media_dev.model, "Amlogic A9 ISP raw capture",
		sizeof(path->media_dev.model));
	path->media_dev.dev = dev;
	media_device_init(&path->media_dev);
	snprintf(path->media_dev.bus_info, sizeof(path->media_dev.bus_info),
		 "platform:%s:%u", dev_name(dev), id);

	v4l2_ctrl_handler_init(&path->ctrls, 1);
	path->test_pattern =
		v4l2_ctrl_new_std_menu_items(&path->ctrls, NULL,
					     V4L2_CID_TEST_PATTERN,
					     ARRAY_SIZE(a9_isp_test_patterns) - 1,
					     0, 0, a9_isp_test_patterns);
	ret = path->ctrls.error;
	if (ret)
		goto err_free_ctrls;

	path->v4l2_dev.mdev = &path->media_dev;
	snprintf(path->v4l2_dev.name, sizeof(path->v4l2_dev.name), "%s%u",
		 A9_ISP_NAME, id);
	ret = v4l2_device_register(dev, &path->v4l2_dev);
	if (ret)
		goto err_free_ctrls;

	/* The interrupt handler needs the path as soon as the node exists */
	isp->paths[id] = path;

	ret = a9_isp_video_register(path);
	if (ret)
		goto err_unregister_v4l2;

	ret = media_device_register(&path->media_dev);
	if (ret)
		goto err_unregister_video;

	ret = a9_isp_async_register(path, fwnode);
	if (ret)
		goto err_unregister_media;

	return 0;

err_unregister_media:
	media_device_unregister(&path->media_dev);
err_unregister_video:
	vb2_video_unregister_device(&path->vdev);
	media_entity_cleanup(&path->vdev.entity);
err_unregister_v4l2:
	isp->paths[id] = NULL;
	v4l2_device_unregister(&path->v4l2_dev);
err_free_ctrls:
	v4l2_ctrl_handler_free(&path->ctrls);
	media_device_cleanup(&path->media_dev);
	mutex_destroy(&path->lock);
	return ret;
}

static void a9_isp_unregister_paths(struct a9_isp *isp)
{
	for (unsigned int n = 0; n < A9_ISP_NUM_RECEIVERS; n++)
		if (isp->paths[n])
			a9_isp_path_unregister(isp->paths[n]);
}

/* Power management */

static int a9_isp_runtime_suspend(struct device *dev)
{
	struct a9_isp *isp = dev_get_drvdata(dev);

	dev_dbg(dev, "suspend\n");

	/* The handler reads registers, so it must not run without a clock */
	disable_irq(isp->irq);

	/* Let the last writes arrive before their clocks stop */
	readl(isp->base + MIPI_ISP_CTRL0);
	clk_bulk_disable_unprepare(ARRAY_SIZE(isp->clks), isp->clks);

	return 0;
}

static int a9_isp_runtime_resume(struct device *dev)
{
	struct a9_isp *isp = dev_get_drvdata(dev);
	int ret;

	dev_dbg(dev, "resume: domains are on, enabling the clocks\n");
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(isp->clks), isp->clks);
	if (ret)
		return ret;

	dev_dbg(dev, "resume: first register read\n");
	dev_dbg(dev, "resume: MIPI_ISP_CTRL0 is 0x%08x, resetting\n",
		readl(isp->base + MIPI_ISP_CTRL0));

	/* No path streams yet, so the shared resets are safe here */
	a9_isp_reset(isp);

	dev_dbg(dev, "resume: reset done, enabling the interrupt\n");
	enable_irq(isp->irq);

	return 0;
}

static const struct dev_pm_ops a9_isp_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	RUNTIME_PM_OPS(a9_isp_runtime_suspend, a9_isp_runtime_resume, NULL)
};

static int a9_isp_probe(struct platform_device *pdev)
{
	const struct dev_pm_domain_attach_data pd_data = {
		.pd_names = a9_isp_pd_names,
		.num_pd_names = ARRAY_SIZE(a9_isp_pd_names),
	};
	struct device *dev = &pdev->dev;
	unsigned int num_paths = 0;
	struct a9_isp *isp;
	int ret;

	dev_dbg(dev, "probe: default clock rates are set\n");

	isp = devm_kzalloc_obj(dev, *isp);
	if (!isp)
		return -ENOMEM;

	isp->dev = dev;
	spin_lock_init(&isp->lock);
	platform_set_drvdata(pdev, isp);

	isp->base = devm_platform_ioremap_resource_byname(pdev, "isp");
	if (IS_ERR(isp->base))
		return PTR_ERR(isp->base);

	for (unsigned int i = 0; i < ARRAY_SIZE(isp->clks); i++)
		isp->clks[i].id = a9_isp_clk_names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(isp->clks), isp->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the clocks\n");

	dev_dbg(dev, "probe: attaching the power domains\n");
	ret = devm_pm_domain_attach_list(dev, &pd_data, &isp->pds);
	if (ret < 0)
		return dev_err_probe(dev, ret,
				     "failed to attach the power domains\n");

	/* The DMA takes 36 address bits. Stay below 4 GiB until that is tested. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));

	dev_dbg(dev, "probe: requesting the interrupt\n");
	isp->irq = platform_get_irq_byname(pdev, "intf");
	if (isp->irq < 0)
		return isp->irq;

	ret = devm_request_irq(dev, isp->irq, a9_isp_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), isp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the interrupt\n");

	pm_runtime_enable(dev);

	device_for_each_child_node_scoped(dev, child) {
		if (!fwnode_device_is_available(child))
			continue;

		dev_dbg(dev, "probe: registering %pfwP\n", child);
		ret = a9_isp_path_register(isp, child);
		if (ret) {
			dev_err_probe(dev, ret, "failed to register %pfwP\n",
				      child);
			goto err_unregister;
		}
		num_paths++;
	}

	if (!num_paths) {
		ret = dev_err_probe(dev, -ENODEV, "no input is enabled\n");
		goto err_unregister;
	}

	dev_dbg(dev, "probe: done\n");

	return 0;

err_unregister:
	a9_isp_unregister_paths(isp);
	pm_runtime_disable(dev);
	return ret;
}

static void a9_isp_remove(struct platform_device *pdev)
{
	struct a9_isp *isp = platform_get_drvdata(pdev);

	a9_isp_unregister_paths(isp);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id a9_isp_of_match[] = {
	{ .compatible = "amlogic,a9-isp" },
	{ }
};
MODULE_DEVICE_TABLE(of, a9_isp_of_match);

static struct platform_driver a9_isp_driver = {
	.probe = a9_isp_probe,
	.remove = a9_isp_remove,
	.driver = {
		.name = A9_ISP_NAME,
		.of_match_table = a9_isp_of_match,
		.pm = pm_ptr(&a9_isp_pm_ops),
	},
};
module_platform_driver(a9_isp_driver);

MODULE_AUTHOR("Da Xue <da@libre.computer>");
MODULE_DESCRIPTION("Amlogic A9 ISP raw capture driver");
MODULE_LICENSE("GPL");
