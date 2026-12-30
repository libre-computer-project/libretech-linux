// SPDX-License-Identifier: GPL-2.0
/*
 * FDVT 4.0 job execution: the kernel writes every register and every
 * address, starts the block, and finishes the job on its interrupt or on
 * a timeout. No SCP takes part.
 *
 * Register map: MediaTek's public MT6771 kernel (camera_fdvt.c, FDVT 4.0).
 * A job whose
 * resize widths disagree with the rest of its tables stalls without an
 * interrupt or a fault; the timeout stops the
 * block and fails the job.
 */

#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_fd.h"
#include "mtk_fd40_params.h"

#define FDVT_START		0x000
#define FDVT_ENABLE		0x004
#define FDVT_RS			0x008
#define FDVT_RSCON_BASE_ADR	0x00c
#define FDVT_RGB2Y0		0x010
#define FDVT_INVG0		0x018
#define FDVT_FNUM_0		0x024
#define FDVT_T_FNUM_4		0x034
#define FDVT_FF_NUM_0		0x044
#define FDVT_FF_BASE_ADR_0	0x054
#define FDVT_RMAP_0		0x074
#define FDVT_FD			0x07c
#define FDVT_FD_CON_BASE_ADR	0x080
#define FDVT_GFD		0x084
#define FDVT_LFD		0x088
#define FDVT_GFD_POS_0		0x08c
#define FDVT_GFD_DET0		0x094
#define FDVT_FD_RLT_BASE_ADR	0x09c
#define FDVT_LFD_INFO_CTRL_0	0x0a4
#define FDVT_INT_EN		0x15c
#define FDVT_SRC_WD_HT		0x160
#define FDVT_INT		0x168
#define FDVT_RESULT		0x178
#define FDVT_CTRL		0x19c
#define FDVT_FF_BASE_ADR_8	0x1a4
#define FDVT_FF_NUM_4		0x1c4
#define FDVT_FF_BASE_ADR_16	0x1d8

#define FDVT_ENABLE_VAL		0x00000111	/* MT6771 default */
#define FDVT_INT_EN_VAL		0x02220101	/* as the stock SCP sets it (FD rounds 9-13) */
/*
 * FDVT_START bits 16-17: written high then low, they bring back a block that stopped answering. MT6771's FDVT 4.0
 * kernel does this on an interrupt timeout ("LDVT Disable", camera_fdvt.c FDVT_WaitIRQ). Clearing FDVT_START alone
 * leaves the block hung for every later job.
 */
#define FDVT_START_RECOVER	0x00030000

/* Raw result entries the kernel's buffer holds; the copy out is capped at the capture size. */
#define MTK_FD_RLT_BYTES	PAGE_ALIGN(MTK_FD_MAX_RESULT_NUM * MTK_FD40_RESULT_BYTES)

static void wr(struct mtk_fd_dev *fd, u32 off, u32 v)
{
	writel(v, fd->fd_base + off);
}

static void wr_n(struct mtk_fd_dev *fd, u32 off, const u32 *v, unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++)
		wr(fd, off + 4 * i, v[i]);
}

static void mtk_fd40_hw_stop(struct mtk_fd_dev *fd)
{
	wr(fd, FDVT_START, 0);
	wr(fd, FDVT_INT_EN, 0);
	wr(fd, FDVT_ENABLE, 0);
}

static irqreturn_t mtk_fd40_irq(int irq, void *data)
{
	struct mtk_fd_dev *fd = data;

	/* Only a running job has the clock on; anything else is not ours. */
	if (!READ_ONCE(fd->busy) || READ_ONCE(fd->irq_seen))
		return IRQ_NONE;
	readl(fd->fd_base + FDVT_INT);	/* reading it acknowledges the interrupt */
	wr(fd, FDVT_START, 0);
	WRITE_ONCE(fd->irq_seen, true);
	schedule_work(&fd->done_work);
	return IRQ_HANDLED;
}

static void mtk_fd40_done_work(struct work_struct *work)
{
	struct mtk_fd_dev *fd = container_of(work, struct mtk_fd_dev, done_work);
	u32 number;

	mutex_lock(&fd->lock);
	if (fd->busy && fd->irq_seen) {
		cancel_delayed_work(&fd->timeout_work);
		number = readl(fd->fd_base + FDVT_RESULT);
		dev_dbg(fd->dev, "job done in %lld us, %u results\n",
			ktime_us_delta(ktime_get(), fd->started), number);
		pm_runtime_put(fd->dev);
		mtk_fd40_job_done(fd, true, number);
		mtk_fd_try_job(fd);
	}
	mutex_unlock(&fd->lock);
}

static void mtk_fd40_timeout_work(struct work_struct *work)
{
	struct mtk_fd_dev *fd = container_of(to_delayed_work(work), struct mtk_fd_dev,
					     timeout_work);

	mutex_lock(&fd->lock);
	if (fd->busy && !fd->irq_seen) {
		wr(fd, FDVT_START, FDVT_START_RECOVER);
		mtk_fd40_hw_stop(fd);
		dev_warn(fd->dev, "job timeout after %u ms, block reset\n",
			 MTK_FD_JOB_TIMEOUT_MS);
		pm_runtime_put(fd->dev);
		mtk_fd40_job_done(fd, false, 0);
		mtk_fd_try_job(fd);
	}
	mutex_unlock(&fd->lock);
}

/* Called with @lock held and no job running. */
int mtk_fd40_hw_start(struct mtk_fd_dev *fd, struct mtk_fd_buf **bufs)
{
	struct mtk_fd_node *img = &fd->node[MTK_FD_NODE_IMAGE];
	struct vb2_buffer *ivb = &bufs[MTK_FD_NODE_IMAGE]->vb.vb2_buf;
	struct vb2_buffer *pvb = &bufs[MTK_FD_NODE_PARAMS]->vb.vb2_buf;
	struct mtk_fd40_params_v2 p;
	struct mtk_fd40_addr a;
	dma_addr_t model;
	size_t len;
	u32 levels, i;
	void *pv;
	int ret;

	/* Only the image's first plane address is known (resize word 0). */
	if (img->fmt.pix.num_planes != 1)
		return -EOPNOTSUPP;

	pv = vb2_plane_vaddr(pvb, 0);
	if (!pv)
		return -EINVAL;
	len = pvb->planes[0].bytesused ? pvb->planes[0].bytesused : vb2_plane_size(pvb, 0);

	a.img_dma = vb2_dma_contig_plane_dma_addr(ivb, 0);
	a.rs_dma = fd->rs_dma;
	a.rs_size = MTK_FD_RS_BUF_SIZE;
	ret = mtk_fd40_job_build(pv, len, img->fmt.pix.width, img->fmt.pix.height, &a, &p,
				 fd->rs_tbl, fd->fd_tbl, &levels);
	if (ret)
		return ret;
	model = vb2_dma_contig_plane_dma_addr(pvb, 0) + p.model_offset;

	ret = pm_runtime_resume_and_get(fd->dev);
	if (ret)
		return ret;

	/*
	 * The block carries state from one job to the next: without a reset, its result list depends on the job
	 * count modulo 5 since the block was last reset. The timeout path's recovery sequence before every job makes
	 * the result a function of this job alone.
	 */
	wr(fd, FDVT_START, FDVT_START_RECOVER);
	mtk_fd40_hw_stop(fd);

	memset(fd->rlt, 0, MTK_FD_RLT_BYTES);
	wr(fd, FDVT_ENABLE, FDVT_ENABLE_VAL);
	wr(fd, FDVT_RS, p.rs_ctl);
	wr(fd, FDVT_RSCON_BASE_ADR, fd->rs_tbl_dma);
	wr_n(fd, FDVT_RGB2Y0, p.rgb2y, ARRAY_SIZE(p.rgb2y));
	wr_n(fd, FDVT_INVG0, p.invg, ARRAY_SIZE(p.invg));
	wr_n(fd, FDVT_FNUM_0, p.fnum, ARRAY_SIZE(p.fnum));
	wr_n(fd, FDVT_T_FNUM_4, p.t_fnum, ARRAY_SIZE(p.t_fnum));
	wr_n(fd, FDVT_FF_NUM_0, p.ff_num, 4);
	wr_n(fd, FDVT_FF_NUM_4, p.ff_num + 4, 5);
	for (i = 0; i < MTK_FD40_NUM_BLOBS; i++) {
		u32 off = i < 8 ? FDVT_FF_BASE_ADR_0 + 4 * i :
			  i < 16 ? FDVT_FF_BASE_ADR_8 + 4 * (i - 8) :
				   FDVT_FF_BASE_ADR_16 + 4 * (i - 16);

		wr(fd, off, model + p.ff_offset[i]);
	}
	wr_n(fd, FDVT_RMAP_0, p.rmap, ARRAY_SIZE(p.rmap));
	wr(fd, FDVT_FD, p.fd_ctl);
	wr(fd, FDVT_FD_CON_BASE_ADR, fd->fd_tbl_dma);
	wr(fd, FDVT_GFD, p.gfd);
	wr(fd, FDVT_LFD, p.lfd);
	wr_n(fd, FDVT_GFD_POS_0, p.gfd_pos, ARRAY_SIZE(p.gfd_pos));
	wr_n(fd, FDVT_GFD_DET0, p.gfd_det, ARRAY_SIZE(p.gfd_det));
	wr(fd, FDVT_FD_RLT_BASE_ADR, fd->rlt_dma);
	wr_n(fd, FDVT_LFD_INFO_CTRL_0, &p.lfd_info[0][0], MTK_FD40_NUM_LFD * 3);
	wr(fd, FDVT_INT_EN, FDVT_INT_EN_VAL);
	wr(fd, FDVT_SRC_WD_HT, p.src_wd_ht);
	wr(fd, FDVT_CTRL, p.ctrl);

	for (i = 0; i < MTK_FD_NODE_COUNT; i++)
		fd->job[i] = bufs[i];
	WRITE_ONCE(fd->irq_seen, false);
	WRITE_ONCE(fd->busy, true);
	fd->started = ktime_get();
	schedule_delayed_work(&fd->timeout_work, msecs_to_jiffies(MTK_FD_JOB_TIMEOUT_MS));
	wmb();	/* tables, results and registers before the start */
	wr(fd, FDVT_START, 1);
	dev_dbg(fd->dev, "job started, %u levels\n", levels);
	return 0;
}

/* Stop a running job (stream off). Called with @lock held. */
void mtk_fd40_hw_abort(struct mtk_fd_dev *fd)
{
	if (!fd->busy)
		return;
	cancel_delayed_work(&fd->timeout_work);
	mtk_fd40_hw_stop(fd);
	pm_runtime_put(fd->dev);
	mtk_fd40_job_done(fd, false, 0);
}

int mtk_fd40_hw_init(struct mtk_fd_dev *fd)
{
	struct device *dev = fd->dev;
	int ret;

	INIT_WORK(&fd->done_work, mtk_fd40_done_work);
	INIT_DELAYED_WORK(&fd->timeout_work, mtk_fd40_timeout_work);

	fd->rs_buf = dmam_alloc_coherent(dev, MTK_FD_RS_BUF_SIZE, &fd->rs_dma, GFP_KERNEL);
	fd->rs_tbl = dmam_alloc_coherent(dev, MTK_FD40_RS_TBL_MAX, &fd->rs_tbl_dma, GFP_KERNEL);
	fd->fd_tbl = dmam_alloc_coherent(dev, MTK_FD40_FD_TBL_MAX, &fd->fd_tbl_dma, GFP_KERNEL);
	fd->rlt = dmam_alloc_coherent(dev, MTK_FD_RLT_BYTES, &fd->rlt_dma, GFP_KERNEL);
	if (!fd->rs_buf || !fd->rs_tbl || !fd->fd_tbl || !fd->rlt)
		return -ENOMEM;

	ret = devm_request_irq(dev, fd->irq, mtk_fd40_irq, IRQF_SHARED, dev_name(dev), fd);
	if (ret)
		return ret;
	return 0;
}

void mtk_fd40_hw_fini(struct mtk_fd_dev *fd)
{
	cancel_work_sync(&fd->done_work);
	cancel_delayed_work_sync(&fd->timeout_work);
}
