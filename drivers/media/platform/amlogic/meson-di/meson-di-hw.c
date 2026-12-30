// SPDX-License-Identifier: GPL-2.0-only
/*
 * Amlogic G12A/G12B/SM1 VPU Hardware Deinterlacer (DI) drm/twod backend.
 *
 * Registers "amlogic,di" with the drm/twod core in free-running POST M2M mode
 * (no display timing required), modeled on sun8i-di-hw.c.
 */

#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/amlogic/meson-canvas.h>

#include <drm/drm_fourcc.h>
#include <drm/twod.h>
#include <uapi/drm/twod_drm.h>

#include "meson-di.h"
#include "meson-di-regs.h"

static inline u32 di_read(struct meson_di *di, u32 word)
{
	return readl_relaxed(di->base + DI_REG(word));
}

static inline void di_write(struct meson_di *di, u32 word, u32 val)
{
	writel_relaxed(val, di->base + DI_REG(word));
}

static irqreturn_t meson_di_post_irq(int irq, void *data)
{
	struct meson_di *di = data;
	u32 status = di_read(di, DI_INTR_CTRL);

	if (!(status & DI_INTR_POST_WR_DONE))
		return IRQ_NONE;

	/* Clear POST_WR_DONE while preserving mask bits */
	di_write(di, DI_INTR_CTRL, (status & 0xffff0000U) | DI_INTR_POST_WR_DONE);
	di_write(di, DI_POST_CTRL, 0);

	twod_engine_job_done(di->eng);
	return IRQ_HANDLED;
}

static int meson_di_hw_reset(struct meson_di *di)
{
	di_write(di, DI_POST_CTRL, 0);
	di_write(di, DI_POST_GL_CTRL, 0);
	di_write(di, DI_INTR_CTRL,
		 DI_INTR_NRWR_MASK | DI_INTR_MTNWR_MASK |
		 DI_INTR_POST_WR_MASK | DI_INTR_POST_WR_DONE);
	return 0;
}

static bool meson_di_fmt_ok(u32 fourcc)
{
	return fourcc == DRM_FORMAT_NV12 ||
	       fourcc == DRM_FORMAT_NV21 ||
	       fourcc == DRM_FORMAT_YUYV;
}

static int meson_di_be_validate(struct twod_engine *eng, struct twod_job *tj)
{
	struct meson_di_hwjob *hw = twod_job_priv(tj);
	u32 sbpp, dbpp;

	if (!hw->v4l2_job) {
		const struct drm_twod_blit_params *bp;

		if (!tj->state || !tj->surf[0] || !tj->surf[1])
			return -EINVAL;
		if (tj->state->size != sizeof(*bp))
			return -EINVAL;

		bp = twod_state_params(tj->state);
		if (bp->magic != DRM_TWOD_STATE_BLIT_MAGIC || bp->flags)
			return -EINVAL;
		if (bp->src_w != bp->dst_w || bp->src_h != bp->dst_h)
			return -EINVAL;

		hw->src_dma = twod_job_dma(tj, 0);
		hw->dst_dma = twod_job_dma(tj, 1);
		hw->width = bp->src_w;
		hw->height = bp->src_h;
		hw->src_stride = bp->src_stride;
		hw->dst_stride = bp->dst_stride;
		hw->src_fourcc = bp->src_fourcc;
		hw->dst_fourcc = bp->dst_fourcc;
	}

	if (!meson_di_fmt_ok(hw->src_fourcc) || !meson_di_fmt_ok(hw->dst_fourcc))
		return -EINVAL;
	if (hw->width < MESON_DI_MIN_WIDTH || hw->width > MESON_DI_MAX_WIDTH ||
	    hw->height < MESON_DI_MIN_HEIGHT || hw->height > MESON_DI_MAX_HEIGHT)
		return -EINVAL;
	if ((hw->width & 3) || (hw->height & 3))
		return -EINVAL;

	sbpp = (hw->src_fourcc == DRM_FORMAT_YUYV) ? 2 : 1;
	dbpp = (hw->dst_fourcc == DRM_FORMAT_YUYV) ? 2 : 1;
	if (hw->src_stride < hw->width * sbpp || (hw->src_stride & 7) ||
	    hw->dst_stride < hw->width * dbpp || (hw->dst_stride & 7))
		return -EINVAL;

	return 0;
}

static int meson_di_be_precommit(struct twod_engine *eng, struct twod_job *tj)
{
	return 0;
}

static void meson_di_be_commit(struct twod_engine *eng, struct twod_job *tj)
{
	struct meson_di *di = twod_engine_priv(eng);
	struct meson_di_hwjob *hw = twod_job_priv(tj);
	bool src_nv = (hw->src_fourcc != DRM_FORMAT_YUYV);
	bool dst_nv = (hw->dst_fourcc != DRM_FORMAT_YUYV);

	meson_canvas_config(di->canvas, di->canvas_ids[0], hw->src_dma,
			    hw->src_stride, hw->height,
			    MESON_CANVAS_WRAP_NONE, MESON_CANVAS_BLKMODE_LINEAR,
			    MESON_CANVAS_ENDIAN_SWAP64);
	if (src_nv)
		meson_canvas_config(di->canvas, di->canvas_ids[1],
				    hw->src_dma + (dma_addr_t)hw->src_stride * hw->height,
				    hw->src_stride, hw->height / 2,
				    MESON_CANVAS_WRAP_NONE, MESON_CANVAS_BLKMODE_LINEAR,
				    MESON_CANVAS_ENDIAN_SWAP64);

	meson_canvas_config(di->canvas, di->canvas_ids[2], hw->dst_dma,
			    hw->dst_stride, hw->height,
			    MESON_CANVAS_WRAP_NONE, MESON_CANVAS_BLKMODE_LINEAR,
			    MESON_CANVAS_ENDIAN_SWAP64);
	if (dst_nv)
		meson_canvas_config(di->canvas, di->canvas_ids[3],
				    hw->dst_dma + (dma_addr_t)hw->dst_stride * hw->height,
				    hw->dst_stride, hw->height / 2,
				    MESON_CANVAS_WRAP_NONE, MESON_CANVAS_BLKMODE_LINEAR,
				    MESON_CANVAS_ENDIAN_SWAP64);

	/* Program IF1 source MIF */
	di_write(di, DI_IF1_CANVAS0,
		 di->canvas_ids[0] | ((u32)di->canvas_ids[1] << 8));
	di_write(di, DI_IF1_LUMA_X0, (hw->width - 1) << 16);
	di_write(di, DI_IF1_LUMA_Y0, (hw->height - 1) << 16);
	di_write(di, DI_IF1_CHROMA_X0, ((hw->width / 2) - 1) << 16);
	di_write(di, DI_IF1_CHROMA_Y0, ((hw->height / 2) - 1) << 16);
	di_write(di, DI_IF1_RPT_LOOP, 0);
	di_write(di, DI_IF1_LUMA0_RPT_PAT, 0);
	di_write(di, DI_IF1_CHROMA0_RPT_PAT, 0);
	di_write(di, DI_IF1_DUMMY_PIXEL, 0x00808000);
	di_write(di, DI_IF1_LUMA_FIFO_SIZE, 0x00000080);
	di_write(di, DI_IF1_GEN_REG,
		 DI_MIF_ENABLE | DI_MIF_URGENT | (src_nv ? DI_MIF_SEPARATE_EN : 0));

	/* Program DIWR writeback MIF */
	di_write(di, DI_DIWR_X, (hw->width - 1));
	di_write(di, DI_DIWR_Y, (hw->height - 1));
	di_write(di, DI_DIWR_CTRL,
		 DI_DIWR_CTRL_BURST_LIM(2) |
		 DI_DIWR_CTRL_CHROMA_IDX(di->canvas_ids[3]) |
		 DI_DIWR_CTRL_LUMA_IDX(di->canvas_ids[2]));

	/* Program POST size and unmask POST_WR_DONE IRQ */
	di_write(di, DI_POST_SIZE, ((hw->height - 1) << 16) | (hw->width - 1));
	di_write(di, DI_INTR_CTRL,
		 DI_INTR_NRWR_MASK | DI_INTR_MTNWR_MASK | DI_INTR_POST_WR_DONE);
}

static void meson_di_be_kick(struct twod_engine *eng, struct twod_job *tj)
{
	struct meson_di *di = twod_engine_priv(eng);

	di_write(di, DI_POST_CTRL,
		 DI_POST_CTRL_EN | DI_POST_CTRL_EI_EN | DI_POST_CTRL_WR_BK_EN);
	di_write(di, DI_POST_GL_CTRL, DI_POST_GL_CTRL_KICK_RST);
	di_write(di, DI_POST_GL_CTRL, DI_POST_GL_CTRL_FREE_RUN);
}

static void meson_di_be_release_job(struct twod_engine *eng, struct twod_job *tj)
{
}

static int meson_di_be_reset(struct twod_engine *eng)
{
	return meson_di_hw_reset(twod_engine_priv(eng));
}

static const struct twod_caps meson_di_caps = {
	.dispatch_class = TWOD_DISPATCH_ATOMIC_SLOT,
	.mem_class = TWOD_MEM_CONTIG,
	.min_width = MESON_DI_MIN_WIDTH,
	.min_height = MESON_DI_MIN_HEIGHT,
	.max_width = MESON_DI_MAX_WIDTH,
	.max_height = MESON_DI_MAX_HEIGHT,
	.quantum_us = 2000,
	.max_rects = 1,
};

static const struct twod_backend_ops meson_di_backend = {
	.caps = &meson_di_caps,
	.job_priv_size = sizeof(struct meson_di_hwjob),
	.validate = meson_di_be_validate,
	.precommit = meson_di_be_precommit,
	.commit = meson_di_be_commit,
	.kick = meson_di_be_kick,
	.release_job = meson_di_be_release_job,
	.reset = meson_di_be_reset,
};

static int meson_di_runtime_resume(struct device *dev)
{
	struct meson_di *di = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(di->clkb_tmp);
	if (ret)
		return ret;
	ret = clk_prepare_enable(di->clkb);
	if (ret) {
		clk_disable_unprepare(di->clkb_tmp);
		return ret;
	}
	return 0;
}

static int meson_di_runtime_suspend(struct device *dev)
{
	struct meson_di *di = dev_get_drvdata(dev);

	clk_disable_unprepare(di->clkb);
	clk_disable_unprepare(di->clkb_tmp);
	return 0;
}

static int meson_di_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct meson_di *di;
	int i, ret;

	di = devm_kzalloc(dev, sizeof(*di), GFP_KERNEL);
	if (!di)
		return -ENOMEM;

	di->dev = dev;
	platform_set_drvdata(pdev, di);

	/*
	 * DI registers live at disjoint word offsets (0x1700..0x17ff,
	 * 0x20a0..0x20ff) inside vpu@ff900000; map non-exclusively so
	 * meson-drm and meson-di do not collide on request_mem_region().
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	di->base = devm_ioremap(dev, res->start, resource_size(res));
	if (!di->base)
		return -ENOMEM;

	di->clkb_tmp = devm_clk_get(dev, "vpu_clkb_tmp");
	if (IS_ERR(di->clkb_tmp))
		return dev_err_probe(dev, PTR_ERR(di->clkb_tmp),
				     "failed to get vpu_clkb_tmp\n");

	di->clkb = devm_clk_get(dev, "vpu_clkb");
	if (IS_ERR(di->clkb))
		return dev_err_probe(dev, PTR_ERR(di->clkb),
				     "failed to get vpu_clkb\n");

	di->canvas = meson_canvas_get(dev);
	if (IS_ERR(di->canvas))
		return dev_err_probe(dev, PTR_ERR(di->canvas),
				     "failed to get meson canvas\n");

	for (i = 0; i < 4; i++) {
		ret = meson_canvas_alloc(di->canvas, &di->canvas_ids[i]);
		if (ret) {
			while (--i >= 0)
				meson_canvas_free(di->canvas, di->canvas_ids[i]);
			return ret;
		}
	}

	di->post_irq = platform_get_irq_byname(pdev, "post");
	if (di->post_irq < 0) {
		ret = di->post_irq;
		goto err_canvas;
	}

	ret = devm_request_irq(dev, di->post_irq, meson_di_post_irq, 0,
			       dev_name(dev), di);
	if (ret)
		goto err_canvas;

	pm_runtime_enable(dev);

	di->eng = devm_twod_engine_create(dev, MESON_DI_NAME,
					  &meson_di_backend, di);
	if (IS_ERR(di->eng)) {
		ret = PTR_ERR(di->eng);
		goto err_pm;
	}

	twod_engine_set_irq(di->eng, di->post_irq);

	ret = twod_engine_add_client(di->eng, "meson_di_v4l2");
	if (ret)
		goto err_pm;

	ret = twod_engine_add_client(di->eng, "drm");
	if (ret)
		goto err_pm;

	twod_engine_publish(di->eng);

	dev_info(dev, "registered %s twod deinterlacer backend\n", MESON_DI_NAME);
	return 0;

err_pm:
	pm_runtime_disable(dev);
err_canvas:
	for (i = 0; i < 4; i++)
		meson_canvas_free(di->canvas, di->canvas_ids[i]);
	return ret;
}

static void meson_di_remove(struct platform_device *pdev)
{
	struct meson_di *di = platform_get_drvdata(pdev);
	int i;

	pm_runtime_disable(&pdev->dev);
	for (i = 0; i < 4; i++)
		meson_canvas_free(di->canvas, di->canvas_ids[i]);
}

static const struct dev_pm_ops meson_di_pm_ops = {
	SET_RUNTIME_PM_OPS(meson_di_runtime_suspend,
			   meson_di_runtime_resume, NULL)
};

static const struct of_device_id meson_di_of_match[] = {
	{ .compatible = "amlogic,meson-g12a-di" },
	{ .compatible = "amlogic,meson-sm1-di" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, meson_di_of_match);

static struct platform_driver meson_di_driver = {
	.probe = meson_di_probe,
	.remove = meson_di_remove,
	.driver = {
		.name = "meson-di",
		.of_match_table = meson_di_of_match,
		.pm = &meson_di_pm_ops,
	},
};
module_platform_driver(meson_di_driver);

MODULE_DESCRIPTION("Amlogic G12A/G12B/SM1 VPU Hardware Deinterlacer (DI) twod backend");
MODULE_LICENSE("GPL");
