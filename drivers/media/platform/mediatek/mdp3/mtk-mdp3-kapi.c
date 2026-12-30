// SPDX-License-Identifier: GPL-2.0-only
/*
 * In-kernel MDP3 frame conversion (see mtk-mdp3-kapi.h).
 *
 * A job is described the way the m2m node describes one -- an
 * mdp_frameparam built from V4L2 formats -- and runs through the same
 * kernel-direct compute (mdp_vpu_process) and cmdq submit, under
 * mdp->job_lock, which the m2m device_run takes as well. Only conversions that
 * finish in the hardware are accepted: the CPU-assisted "hybrid" outputs and
 * the multi-chunk mt8183 detile return -EOPNOTSUPP.
 */

#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/vmalloc.h>
#include "mtk-mdp3-cmdq.h"
#include "mtk-mdp3-core.h"
#include "mtk-mdp3-kapi.h"
#include "mtk-mdp3-regs.h"
#include "mtk-mdp3-vpu.h"

#define MDP_KAPI_TIMEOUT_MS	1000

/*
 * One in-kernel job in flight at a time: mdp->kapi_busy, set under job_lock at
 * submit and cleared by the completion callback (which cannot release a
 * mutex it does not own). The m2m device_run waits for it under job_lock too.
 */
struct mdp_kapi_job {
	struct mdp_dev *mdp;
	struct mdp_frameparam *fp;
	struct img_ipi_frameparam *param;
	void (*done)(void *priv, int ret);
	void *priv;
};

static void mdp_kapi_cmdq_cb(struct cmdq_cb_data data)
{
	struct mdp_cmdq_cmd *cmd = container_of(data.pkt, struct mdp_cmdq_cmd, pkt);
	struct mdp_kapi_job *job = cmd->user_cb_data;
	struct mdp_dev *mdp = job->mdp;

	kfree(job->param);
	kfree(job->fp);
	WRITE_ONCE(mdp->kapi_busy, false);
	wake_up(&mdp->kapi_wq);
	job->done(job->priv, data.sta ? -EIO : 0);
	kfree(job);
}

static int mdp_kapi_frame(struct mdp_dev *mdp, struct mdp_frameparam *fp,
			  struct mdp_frame *f, const struct v4l2_pix_format_mplane *pix,
			  bool capture)
{
	f->format.type = capture ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
				   V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	f->format.fmt.pix_mp = *pix;
	f->mdp_fmt = mdp_try_fmt_mplane(mdp, &f->format, fp, 0);
	if (!f->mdp_fmt || f->format.fmt.pix_mp.pixelformat != pix->pixelformat ||
	    f->format.fmt.pix_mp.width != pix->width ||
	    f->format.fmt.pix_mp.height != pix->height)
		return -EINVAL;
	f->ycbcr_prof = mdp_map_ycbcr_prof_mplane(&f->format, f->mdp_fmt->mdp_color);
	f->usage = capture ? MDP_BUFFER_USAGE_MDP : MDP_BUFFER_USAGE_HW_READ;
	return 0;
}

/*
 * The conversion core, on addresses valid for the MDP3 device: build and
 * submit the job. 0: submitted, @done(@priv, ret) runs exactly once when it
 * completes (from the cmdq completion work); negative: nothing submitted and
 * @done is not called. Sleeps while another job is in flight.
 */
static int mdp_kapi_submit(struct mdp_dev *mdp,
			   const struct v4l2_pix_format_mplane *spix, const dma_addr_t *siova,
			   const struct v4l2_rect *crop,
			   const struct v4l2_pix_format_mplane *dpix, const dma_addr_t *diova,
			   const struct mtk_mdp3_fg *fg,
			   void (*done)(void *priv, int ret), void *priv)
{
	struct device *dev = &mdp->pdev->dev;
	struct img_ipi_frameparam *param;
	struct mdp_cmdq_param task = {};
	struct mdp_kapi_job *job;
	struct mdp_frameparam *fp;
	struct mdp_frame *out, *cap;
	struct mdp_vpu_dev *vpu = &mdp->vpu;
	int ret;

	job = kzalloc(sizeof(*job), GFP_KERNEL);
	fp = kzalloc(sizeof(*fp), GFP_KERNEL);
	param = kzalloc(sizeof(*param), GFP_KERNEL);
	if (!job || !fp || !param) {
		ret = -ENOMEM;
		goto out_free;
	}
	job->mdp = mdp;
	job->fp = fp;
	job->param = param;
	job->done = done;
	job->priv = priv;

	ret = mdp_frameparam_init(mdp, fp);
	if (ret)
		goto out_free;
	out = &fp->output;
	cap = &fp->captures[0];
	ret = mdp_kapi_frame(mdp, fp, out, spix, false);
	if (!ret)
		ret = mdp_kapi_frame(mdp, fp, cap, dpix, true);
	if (ret)
		goto out_free;
	memset(&cap->crop, 0, sizeof(cap->crop));
	cap->crop.c = *crop;
	cap->compose = (struct v4l2_rect){ 0, 0, dpix->width, dpix->height };

	param->type = mdp_check_pp_enable(mdp, cap) ? MDP_STREAM_TYPE_DUAL_BITBLT :
						       MDP_STREAM_TYPE_BITBLT;
	param->num_inputs = 1;
	param->num_outputs = 1;
	mdp_set_src_config_iova(&param->inputs[0], out, siova);
	/* no vb2 here, so no plane lengths: this entry never places a COMPOSE
	 * (compose_set is 0 and the rectangle is the full destination), so the
	 * byte-extent check in mdp_apply_compose_offset() has nothing to bound;
	 * the geometry check against the capture format still runs. */
	ret = mdp_set_dst_config_iova(&param->outputs[0], cap, diova, NULL);
	if (ret)
		goto out_free;

	mutex_lock(&mdp->job_lock);
	/* the previous in-kernel job (its callback does not take job_lock) */
	wait_event(mdp->kapi_wq, !READ_ONCE(mdp->kapi_busy));
	vpu->out_mem_planes = dpix->num_planes;
	ret = mdp_vpu_process(vpu, param);
	if (ret)
		goto out_unlock;
	if (vpu->detile_nchunks > 1 || vpu->i420_deint || vpu->ym16_deint ||
	    vpu->hybrid_chroma) {
		ret = -EOPNOTSUPP;
		goto out_unlock;
	}
	task.config = vpu->config;
	task.param = param;
	task.composes[0] = &cap->compose;
	task.cmdq_cb = mdp_kapi_cmdq_cb;
	task.cb_data = job;
	task.rsz_table = -1;
	task.rsz_kd = vpu->kd_used;
	if (fg) {
		ret = mdp_fg_tables_get(mdp);
		if (ret)
			goto out_unlock;
		task.fg = fg;
	}
	if (refcount_read(&mdp->job_count) &&
	    !wait_event_timeout(mdp->callback_wq, !refcount_read(&mdp->job_count),
				msecs_to_jiffies(MDP_KAPI_TIMEOUT_MS))) {
		ret = -EBUSY;
		goto out_unlock;
	}
	/*
	 * Busy until the callback: the m2m device_run re-arms job_count for
	 * its own job, so it must not start while this one is in flight. The
	 * GCE watchdog guarantees the callback fires for an event wait.
	 */
	WRITE_ONCE(mdp->kapi_busy, true);
	ret = mdp_cmdq_send(mdp, &task);
	if (ret)
		WRITE_ONCE(mdp->kapi_busy, false);
out_unlock:
	mutex_unlock(&mdp->job_lock);
	if (!ret)
		return 0;	/* the callback owns job, fp and param */
	wake_up(&mdp->kapi_wq);
	dev_dbg(dev, "kapi convert %ux%u -> %ux%u: %d\n", spix->width,
		spix->height, dpix->width, dpix->height, ret);
out_free:
	kfree(param);
	kfree(fp);
	kfree(job);
	return ret;
}

/*
 * Run a frame whose register program the SCP's DIP service built (MT8183: the
 * ISP feeds MDP3 through the direct link). There is nothing to compute here,
 * only the same one-job gate as a conversion.
 */
int mtk_mdp3_run_config(struct mdp_dev *mdp, struct img_config *config,
			size_t config_size, struct img_ipi_frameparam *param,
			void (*done)(void *priv, int ret), void *priv)
{
	struct mdp_cmdq_param task = {
		.config = config,
		.config_size = config_size,
		.param = param,
		.cmdq_cb = mdp_kapi_cmdq_cb,
		.rsz_table = -1,
	};
	struct mdp_kapi_job *job;
	int ret;

	job = kzalloc(sizeof(*job), GFP_KERNEL);
	if (!job)
		return -ENOMEM;
	job->mdp = mdp;
	job->done = done;
	job->priv = priv;
	task.cb_data = job;

	mutex_lock(&mdp->job_lock);
	wait_event(mdp->kapi_wq, !READ_ONCE(mdp->kapi_busy));
	if (refcount_read(&mdp->job_count) &&
	    !wait_event_timeout(mdp->callback_wq, !refcount_read(&mdp->job_count),
				msecs_to_jiffies(MDP_KAPI_TIMEOUT_MS))) {
		ret = -EBUSY;
		goto out_unlock;
	}
	WRITE_ONCE(mdp->kapi_busy, true);
	ret = mdp_cmdq_send(mdp, &task);
	if (ret)
		WRITE_ONCE(mdp->kapi_busy, false);
out_unlock:
	mutex_unlock(&mdp->job_lock);
	if (ret) {
		wake_up(&mdp->kapi_wq);
		kfree(job);
	}
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_mdp3_run_config);

struct mdp_kapi_sync {
	struct completion done;
	int ret;
};

static void mdp_kapi_sync_done(void *priv, int ret)
{
	struct mdp_kapi_sync *s = priv;

	s->ret = ret;
	complete(&s->done);
}

/* The conversion core, waiting for the job. */
static int mdp_kapi_run(struct mdp_dev *mdp,
			const struct v4l2_pix_format_mplane *spix, const dma_addr_t *siova,
			const struct v4l2_rect *crop,
			const struct v4l2_pix_format_mplane *dpix, const dma_addr_t *diova,
			const struct mtk_mdp3_fg *fg)
{
	struct mdp_kapi_sync s;
	int ret;

	init_completion(&s.done);
	ret = mdp_kapi_submit(mdp, spix, siova, crop, dpix, diova, fg,
			      mdp_kapi_sync_done, &s);
	if (ret)
		return ret;
	wait_for_completion(&s.done);
	return s.ret;
}

int mtk_mdp3_try_fmt(struct mdp_dev *mdp, struct v4l2_pix_format_mplane *pix,
		     bool capture)
{
	struct mdp_frameparam *fp;
	struct v4l2_format f = {};
	int ret = 0;

	fp = kzalloc(sizeof(*fp), GFP_KERNEL);
	if (!fp)
		return -ENOMEM;
	mdp_frameparam_init(mdp, fp);
	f.type = capture ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
			   V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	f.fmt.pix_mp = *pix;
	if (!mdp_try_fmt_mplane(mdp, &f, fp, 0) ||
	    f.fmt.pix_mp.pixelformat != pix->pixelformat)
		ret = -EINVAL;
	else
		*pix = f.fmt.pix_mp;
	kfree(fp);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_mdp3_try_fmt);

struct mdp_kapi_map {
	struct dma_buf_attachment *att[VIDEO_MAX_PLANES];
	struct sg_table *sgt[VIDEO_MAX_PLANES];
	dma_addr_t iova[VIDEO_MAX_PLANES];
	unsigned int n;
};

/* A dma-buf mapped for MDP3 once and reused across conversions. */
struct mtk_mdp3_map {
	struct dma_buf_attachment *att;
	struct sg_table *sgt;
	dma_addr_t iova;
};

struct mtk_mdp3_map *mtk_mdp3_map_dmabuf(struct mdp_dev *mdp, struct dma_buf *dbuf)
{
	struct mtk_mdp3_map *m;
	int ret;

	m = kzalloc(sizeof(*m), GFP_KERNEL);
	if (!m)
		return ERR_PTR(-ENOMEM);
	m->att = dma_buf_attach(dbuf, &mdp->pdev->dev);
	if (IS_ERR(m->att)) {
		ret = PTR_ERR(m->att);
		goto err_free;
	}
	m->sgt = dma_buf_map_attachment_unlocked(m->att, DMA_BIDIRECTIONAL);
	if (IS_ERR(m->sgt)) {
		ret = PTR_ERR(m->sgt);
		goto err_detach;
	}
	/* a plane must be one contiguous IOVA range */
	if (m->sgt->nents != 1) {
		ret = -EINVAL;
		goto err_unmap;
	}
	m->iova = sg_dma_address(m->sgt->sgl);
	return m;

err_unmap:
	dma_buf_unmap_attachment_unlocked(m->att, m->sgt, DMA_BIDIRECTIONAL);
err_detach:
	dma_buf_detach(dbuf, m->att);
err_free:
	kfree(m);
	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(mtk_mdp3_map_dmabuf);

void mtk_mdp3_unmap_dmabuf(struct mtk_mdp3_map *m)
{
	if (IS_ERR_OR_NULL(m))
		return;
	dma_buf_unmap_attachment_unlocked(m->att, m->sgt, DMA_BIDIRECTIONAL);
	dma_buf_detach(m->att->dmabuf, m->att);
	kfree(m);
}
EXPORT_SYMBOL_GPL(mtk_mdp3_unmap_dmabuf);

static void mdp_kapi_unmap(struct mdp_kapi_map *m)
{
	while (m->n--)
		if (m->att[m->n]) {
			dma_buf_unmap_attachment_unlocked(m->att[m->n], m->sgt[m->n],
							  DMA_BIDIRECTIONAL);
			dma_buf_detach(m->att[m->n]->dmabuf, m->att[m->n]);
		}
}

/*
 * The IOVA of each plane for MDP3: a plane the caller mapped already
 * (mtk_mdp3_map_dmabuf) is used as is; any other is mapped for this
 * conversion only. A plane must be one contiguous IOVA range.
 */
static int mdp_kapi_map(struct mdp_dev *mdp, const struct mtk_mdp3_frame *f,
			struct mdp_kapi_map *m)
{
	struct device *dev = &mdp->pdev->dev;
	unsigned int i;
	int ret;

	m->n = 0;
	for (i = 0; i < f->fmt.num_planes; i++) {
		struct dma_buf_attachment *att;
		struct sg_table *sgt;

		m->att[i] = NULL;
		m->n++;
		if (f->map[i]) {
			m->iova[i] = f->map[i]->iova + f->offset[i];
			continue;
		}
		att = dma_buf_attach(f->dbuf[i], dev);
		if (IS_ERR(att)) {
			m->n--;
			ret = PTR_ERR(att);
			goto err;
		}
		sgt = dma_buf_map_attachment_unlocked(att, DMA_BIDIRECTIONAL);
		if (IS_ERR(sgt)) {
			dma_buf_detach(f->dbuf[i], att);
			m->n--;
			ret = PTR_ERR(sgt);
			goto err;
		}
		m->att[i] = att;
		m->sgt[i] = sgt;
		if (sgt->nents != 1) {
			ret = -EINVAL;
			goto err;
		}
		m->iova[i] = sg_dma_address(sgt->sgl) + f->offset[i];
	}
	return 0;
err:
	mdp_kapi_unmap(m);
	return ret;
}

int mtk_mdp3_convert(struct mdp_dev *mdp, const struct mtk_mdp3_frame *src,
		     const struct v4l2_rect *crop,
		     const struct mtk_mdp3_frame *dst,
		     const struct mtk_mdp3_fg *fg)
{
	struct mdp_kapi_map sm, dm;
	int ret;

	ret = mdp_kapi_map(mdp, src, &sm);
	if (ret)
		return ret;
	ret = mdp_kapi_map(mdp, dst, &dm);
	if (!ret) {
		ret = mdp_kapi_run(mdp, &src->fmt, sm.iova, crop, &dst->fmt, dm.iova, fg);
		mdp_kapi_unmap(&dm);
	}
	mdp_kapi_unmap(&sm);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_mdp3_convert);

static bool mdp_kapi_all_mapped(const struct mtk_mdp3_frame *f)
{
	unsigned int i;

	for (i = 0; i < f->fmt.num_planes; i++)
		if (!f->map[i])
			return false;
	return true;
}

int mtk_mdp3_convert_async(struct mdp_dev *mdp, const struct mtk_mdp3_frame *src,
			   const struct v4l2_rect *crop,
			   const struct mtk_mdp3_frame *dst,
			   const struct mtk_mdp3_fg *fg,
			   void (*done)(void *priv, int ret), void *priv)
{
	struct mdp_kapi_map sm, dm;
	int ret;

	/* nothing may be unmapped before the job completes */
	if (!mdp_kapi_all_mapped(src) || !mdp_kapi_all_mapped(dst))
		return -EINVAL;
	ret = mdp_kapi_map(mdp, src, &sm);
	if (!ret)
		ret = mdp_kapi_map(mdp, dst, &dm);
	if (ret)
		return ret;
	return mdp_kapi_submit(mdp, &src->fmt, sm.iova, crop, &dst->fmt, dm.iova,
			       fg, done, priv);
}
EXPORT_SYMBOL_GPL(mtk_mdp3_convert_async);

struct mdp_dev *mtk_mdp3_attach(struct device *consumer)
{
	struct mdp_dev *mdp = mdp_find_main_dev();
	int ret;

	if (!mdp)
		return ERR_PTR(-EPROBE_DEFER);
	mutex_lock(&mdp->m2m_lock);
	ret = mdp_vpu_get_locked(mdp);
	if (!ret)
		mdp->kapi_users++;
	mutex_unlock(&mdp->m2m_lock);
	if (ret) {
		put_device(&mdp->pdev->dev);
		return ERR_PTR(ret);
	}
	dev_dbg(consumer, "attached to MDP3 %s\n", dev_name(&mdp->pdev->dev));
	return mdp;
}
EXPORT_SYMBOL_GPL(mtk_mdp3_attach);

void mtk_mdp3_detach(struct mdp_dev *mdp)
{
	mutex_lock(&mdp->m2m_lock);
	mdp->kapi_users--;
	mdp_vpu_put_locked(mdp);
	mutex_unlock(&mdp->m2m_lock);
	put_device(&mdp->pdev->dev);
}
EXPORT_SYMBOL_GPL(mtk_mdp3_detach);

/*
 * Self-test (debugfs mtk-mdp3-kapi/selftest): write "W H" (W a multiple of
 * 64). An MM21 source of W x ALIGN(H, 32) is filled with a position pattern,
 * converted to NV12M through mdp_kapi_run() with a W x H crop, and every
 * visible byte is checked; read the file for the verdict.
 */
static char mdp_kapi_result[160] = "not run\n";

static u8 mdp_kapi_y(u32 x, u32 y)
{
	return (x * 7 + y * 13 + (x >> 4) * 3) & 0xff;
}

static u8 mdp_kapi_c(u32 xb, u32 yc)
{
	return (xb & 1) ? ((xb * 3 + yc * 17 + 128) & 0xff) :
			  ((xb * 5 + yc * 11) & 0xff);
}

static int mdp_kapi_selftest(struct mdp_dev *mdp, u32 w, u32 h)
{
	struct device *dev = &mdp->pdev->dev;
	struct v4l2_pix_format_mplane spix = {}, dpix = {};
	u32 ch = ALIGN(h, 32), aw = ALIGN(w, 64), x, y, bad = 0, first = ~0u;
	void *sva[2] = {}, *dva[2] = {};
	dma_addr_t sio[VIDEO_MAX_PLANES] = {}, dio[VIDEO_MAX_PLANES] = {};
	size_t ssz[2], dsz[2];
	struct v4l2_rect crop = { 0, 0, w, h };
	int ret, i;

	spix.pixelformat = V4L2_PIX_FMT_MM21;
	spix.width = w;
	spix.height = ch;
	dpix.pixelformat = V4L2_PIX_FMT_NV12M;
	dpix.width = w;
	dpix.height = h;
	ret = mtk_mdp3_try_fmt(mdp, &spix, false);
	if (!ret)
		ret = mtk_mdp3_try_fmt(mdp, &dpix, true);
	if (ret || spix.num_planes != 2 || dpix.num_planes != 2 || w % 64)
		return ret ?: -EINVAL;

	for (i = 0; i < 2; i++) {
		ssz[i] = spix.plane_fmt[i].sizeimage;
		dsz[i] = dpix.plane_fmt[i].sizeimage;
		sva[i] = dma_alloc_coherent(dev, ssz[i], &sio[i], GFP_KERNEL);
		dva[i] = dma_alloc_coherent(dev, dsz[i], &dio[i], GFP_KERNEL);
		if (!sva[i] || !dva[i]) {
			ret = -ENOMEM;
			goto out;
		}
		memset(dva[i], 0x5a, dsz[i]);
	}
	/* MM21: 16x32 luma tiles, 16x16 interleaved-chroma tiles, row-major */
	aw = spix.plane_fmt[0].bytesperline;
	for (y = 0; y < ch; y++)
		for (x = 0; x < w; x++)
			((u8 *)sva[0])[(y / 32) * aw * 32 + (x / 16) * 512 +
				       (y % 32) * 16 + (x % 16)] = mdp_kapi_y(x, y);
	aw = spix.plane_fmt[1].bytesperline;
	for (y = 0; y < ch / 2; y++)
		for (x = 0; x < w; x++)
			((u8 *)sva[1])[(y / 16) * aw * 16 + (x / 16) * 256 +
				       (y % 16) * 16 + (x % 16)] = mdp_kapi_c(x, y);

	ret = mdp_kapi_run(mdp, &spix, sio, &crop, &dpix, dio, NULL);
	if (ret)
		goto out;
	for (y = 0; y < h; y++)
		for (x = 0; x < w; x++)
			if (((u8 *)dva[0])[y * dpix.plane_fmt[0].bytesperline + x] !=
			    mdp_kapi_y(x, y)) {
				bad++;
				first = min(first, y * w + x);
			}
	for (y = 0; y < h / 2; y++)
		for (x = 0; x < w; x++)
			if (((u8 *)dva[1])[y * dpix.plane_fmt[1].bytesperline + x] !=
			    mdp_kapi_c(x, y))
				bad++;
out:
	snprintf(mdp_kapi_result, sizeof(mdp_kapi_result),
		 "%ux%u ret=%d mismatched=%u first_y_mismatch=%d %s\n", w, h, ret,
		 bad, first == ~0u ? -1 : (int)first,
		 (!ret && !bad) ? "PASS" : "FAIL");
	dev_info(dev, "kapi selftest: %s", mdp_kapi_result);
	for (i = 0; i < 2; i++) {
		if (sva[i])
			dma_free_coherent(dev, ssz[i], sva[i], sio[i]);
		if (dva[i])
			dma_free_coherent(dev, dsz[i], dva[i], dio[i]);
	}
	return ret;
}

static ssize_t mdp_kapi_selftest_write(struct file *file, const char __user *ubuf,
				       size_t len, loff_t *ppos)
{
	struct mdp_dev *mdp = file->private_data;
	char buf[32];
	u32 w, h;
	int ret;

	if (len >= sizeof(buf) || copy_from_user(buf, ubuf, len))
		return -EINVAL;
	buf[len] = 0;
	if (sscanf(buf, "%u %u", &w, &h) != 2)
		return -EINVAL;
	mutex_lock(&mdp->m2m_lock);
	ret = mdp_vpu_get_locked(mdp);
	mutex_unlock(&mdp->m2m_lock);
	if (ret)
		return ret;
	mdp_kapi_selftest(mdp, w, h);
	mutex_lock(&mdp->m2m_lock);
	mdp_vpu_put_locked(mdp);
	mutex_unlock(&mdp->m2m_lock);
	return len;
}

static ssize_t mdp_kapi_selftest_read(struct file *file, char __user *ubuf,
				      size_t len, loff_t *ppos)
{
	return simple_read_from_buffer(ubuf, len, ppos, mdp_kapi_result,
				       strlen(mdp_kapi_result));
}

static const struct file_operations mdp_kapi_selftest_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mdp_kapi_selftest_write,
	.read = mdp_kapi_selftest_read,
};

/*
 * Film-grain probe (debugfs mtk-mdp3-kapi/fgprobe), for measuring the FG
 * engine's table formats, which no document describes. One write() of a
 * struct mdp_fgprobe_req followed by the four tables back to back runs one
 * MM21 -> NV12M conversion of a generated input with that grain state; the
 * visible output (Y, then interleaved CbCr) is then in fgprobe_out and the
 * outcome in fgprobe ("ret=... fg_programmed=...").
 */
#define MDP_FGPROBE_MAGIC	0x42504746	/* "FGPB" */

struct mdp_fgprobe_req {
	u32 magic;
	u32 w, h;		/* w a multiple of 64 */
	u32 pattern;		/* 0: flat; 1: Y = x & 0xff; 2: Y = y & 0xff */
	u32 y_val, cb_val, cr_val;
	u32 use_fg;		/* 0: plain conversion (relay) */
	u32 ctrl_0, pic_info[2], pps[4];
	u32 trig_after;
	u32 ops_flags, num_ops;	/* num_ops struct mtk_mdp3_fg_op follow */
	u32 tbl_size[MTK_MDP3_FG_TBLS];
} __packed;

static char mdp_fgprobe_result[2048] = "not run\n";

/*
 * After the job: the registers of every FG engine that has tables, read with
 * its clock (and the MDP power domain) held for the read only.
 */
static int mdp_fgprobe_regs(struct mdp_dev *mdp, char *buf, size_t sz)
{
	static const u16 regs[] = {
		0x0, 0x4, 0x8, 0x14, 0x18, 0x1c, 0x20, 0x24, 0x30, 0x34, 0x38,
		0x3c, 0x40, 0x44, 0x50, 0x54, 0x58, 0x400, 0x404, 0x408, 0x40c,
		0x410, 0x414, 0x418, 0x41c,
	};
	struct device *dev = &mdp->pdev->dev;
	int n = 0, i, j;

	if (pm_runtime_resume_and_get(dev) < 0)
		return scnprintf(buf, sz, "regs: no power\n");
	for (i = 0; i < ARRAY_SIZE(mdp->comp); i++) {
		struct mdp_comp *comp = mdp->comp[i];

		if (!comp || comp->type != MDP_COMP_TYPE_FG || !comp->fg_tbl)
			continue;
		if (mdp_comp_clock_on(dev, comp))
			continue;
		n += scnprintf(buf + n, sz - n, "FG id=%d %pa:", comp->public_id,
			       &comp->reg_base);
		for (j = 0; j < ARRAY_SIZE(regs); j++)
			n += scnprintf(buf + n, sz - n, " %x=%08x", regs[j],
				       readl(comp->regs + regs[j]));
		n += scnprintf(buf + n, sz - n, "\n");
		mdp_comp_clock_off(dev, comp);
	}
	pm_runtime_put(dev);
	return n;
}
static struct debugfs_blob_wrapper mdp_fgprobe_blob;

static u8 mdp_fgprobe_y(const struct mdp_fgprobe_req *r, u32 x, u32 y)
{
	return r->pattern == 1 ? x & 0xff : r->pattern == 2 ? y & 0xff : r->y_val;
}

/*
 * The probe's source and destination formats: mdp_fgprobe_src10 = 0 MM21,
 * 1 MT2110T, 2 MT2110R (10-bit sample = probe value << 2 | a low-bit
 * pattern); mdp_fgprobe_p010 writes P010 instead of NV12M.
 */
static int mdp_fgprobe_src10;
module_param(mdp_fgprobe_src10, int, 0644);
MODULE_PARM_DESC(mdp_fgprobe_src10, "fgprobe source: 0 MM21, 1 MT2110T, 2 MT2110R");
static bool mdp_fgprobe_p010;
module_param(mdp_fgprobe_p010, bool, 0644);
MODULE_PARM_DESC(mdp_fgprobe_p010, "fgprobe destination: P010 instead of NV12M");

/*
 * One sample of an MT2110 plane: tiles of 16 x th, 80-byte 16x4 partitions,
 * 16 bytes of low bits then 64 of high bits. MT2110T: the low bits of
 * column c, row r are byte c, bits 2r; MT2110R: byte 4r + c/4, bits 2(c%4).
 */
static void mdp_fgprobe_mt2110_put(u8 *p, u32 bpl, u32 th, u32 x, u32 y,
				   u16 v, bool raster)
{
	u8 *part = p + (y / th) * bpl * th + (x / 16) * (th * 20) +
		   ((y % th) / 4) * 80;
	u32 r = y % 4, c = x % 16;
	u32 b = raster ? 4 * r + c / 4 : c, s = raster ? 2 * (c % 4) : 2 * r;

	part[16 + r * 16 + c] = v >> 2;
	part[b] = (part[b] & ~(3 << s)) | ((v & 3) << s);
}

static int mdp_fgprobe_run(struct mdp_dev *mdp, const struct mdp_fgprobe_req *r,
			   const struct mtk_mdp3_fg_op *ops, const u8 *tbls)
{
	struct device *dev = &mdp->pdev->dev;
	struct v4l2_pix_format_mplane spix = {}, dpix = {};
	u32 w = r->w, h = r->h, ch = ALIGN(h, 32), x, y, bpl;
	void *sva[2] = {}, *dva[2] = {};
	dma_addr_t sio[VIDEO_MAX_PLANES] = {}, dio[VIDEO_MAX_PLANES] = {};
	size_t ssz[2] = {}, dsz[2] = {};
	struct v4l2_rect crop = { 0, 0, w, h };
	struct mtk_mdp3_fg fg = {};
	u32 before = mdp->fg_programmed;
	u32 bps = mdp_fgprobe_p010 ? 2 : 1;	/* bytes a written sample */
	int src10 = mdp_fgprobe_src10;
	u8 *out;
	int ret, i;

	if (!w || !h || w % 64 || w > 1280 || h > 720)	/* single pipe */
		return -EINVAL;
	spix.pixelformat = src10 == 2 ? V4L2_PIX_FMT_MT2110R :
			   src10 ? V4L2_PIX_FMT_MT2110T : V4L2_PIX_FMT_MM21;
	spix.width = w;
	spix.height = ch;
	dpix.pixelformat = mdp_fgprobe_p010 ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12M;
	dpix.width = w;
	dpix.height = h;
	ret = mtk_mdp3_try_fmt(mdp, &spix, false);
	if (!ret)
		ret = mtk_mdp3_try_fmt(mdp, &dpix, true);
	if (ret)
		return ret;

	for (i = 0; i < 2; i++) {
		ssz[i] = spix.plane_fmt[i].sizeimage;
		sva[i] = dma_alloc_coherent(dev, ssz[i], &sio[i], GFP_KERNEL);
		if (!sva[i]) {
			ret = -ENOMEM;
			goto out;
		}
	}
	for (i = 0; i < dpix.num_planes; i++) {
		dsz[i] = dpix.plane_fmt[i].sizeimage;
		dva[i] = dma_alloc_coherent(dev, dsz[i], &dio[i], GFP_KERNEL);
		if (!dva[i]) {
			ret = -ENOMEM;
			goto out;
		}
		memset(dva[i], 0x5a, dsz[i]);
	}
	if (src10) {
		for (y = 0; y < ch; y++)
			for (x = 0; x < w; x++)
				mdp_fgprobe_mt2110_put(sva[0], spix.plane_fmt[0].bytesperline,
						       32, x, y,
						       (mdp_fgprobe_y(r, x, y) << 2) |
						       ((x + y) & 3), src10 == 2);
		for (y = 0; y < ch / 2; y++)
			for (x = 0; x < w; x++)
				mdp_fgprobe_mt2110_put(sva[1], spix.plane_fmt[1].bytesperline,
						       16, x, y,
						       (((x & 1) ? r->cr_val : r->cb_val) << 2) |
						       ((x / 2 + y) & 3), src10 == 2);
		goto filled;
	}
	bpl = spix.plane_fmt[0].bytesperline;
	for (y = 0; y < ch; y++)
		for (x = 0; x < w; x++)
			((u8 *)sva[0])[(y / 32) * bpl * 32 + (x / 16) * 512 +
				       (y % 32) * 16 + (x % 16)] = mdp_fgprobe_y(r, x, y);
	bpl = spix.plane_fmt[1].bytesperline;
	for (y = 0; y < ch / 2; y++)
		for (x = 0; x < w; x++)
			((u8 *)sva[1])[(y / 16) * bpl * 16 + (x / 16) * 256 +
				       (y % 16) * 16 + (x % 16)] =
				(x & 1) ? r->cr_val : r->cb_val;

filled:
	fg.ctrl_0 = r->ctrl_0;
	fg.pic_info[0] = r->pic_info[0];
	fg.pic_info[1] = r->pic_info[1];
	for (i = 0; i < 4; i++)
		fg.pps[i] = r->pps[i];
	fg.trig_after = r->trig_after;
	fg.ops_flags = r->ops_flags;
	fg.num_ops = r->num_ops;
	fg.ops = ops;
	for (i = 0; i < MTK_MDP3_FG_TBLS; i++) {
		fg.tbl[i] = r->tbl_size[i] ? tbls : NULL;
		fg.tbl_size[i] = r->tbl_size[i];
		tbls += r->tbl_size[i];
	}
	ret = mdp_kapi_run(mdp, &spix, sio, &crop, &dpix, dio,
			   r->use_fg ? &fg : NULL);
	if (ret)
		goto out;

	out = vmalloc((w * h + w * h / 2) * bps);
	if (!out) {
		ret = -ENOMEM;
		goto out;
	}
	{
		/* P010 is one buffer, CbCr after h rows of Y */
		u32 ybpl = dpix.plane_fmt[0].bytesperline;
		const u8 *cplane = dpix.num_planes > 1 ? dva[1] : (u8 *)dva[0] + ybpl * h;
		u32 cbpl = dpix.num_planes > 1 ? dpix.plane_fmt[1].bytesperline : ybpl;

		for (y = 0; y < h; y++)
			memcpy(out + y * w * bps, (u8 *)dva[0] + y * ybpl, w * bps);
		for (y = 0; y < h / 2; y++)
			memcpy(out + (w * h + y * w) * bps, cplane + y * cbpl, w * bps);
	}
	vfree(mdp_fgprobe_blob.data);
	mdp_fgprobe_blob.data = out;
	mdp_fgprobe_blob.size = (w * h + w * h / 2) * bps;
out:
	i = scnprintf(mdp_fgprobe_result, sizeof(mdp_fgprobe_result),
		      "ret=%d fg_programmed=%u w=%u h=%u\n", ret,
		      mdp->fg_programmed - before, w, h);
	mdp_fgprobe_regs(mdp, mdp_fgprobe_result + i, sizeof(mdp_fgprobe_result) - i);
	for (i = 0; i < 2; i++) {
		if (sva[i])
			dma_free_coherent(dev, ssz[i], sva[i], sio[i]);
		if (dva[i])
			dma_free_coherent(dev, dsz[i], dva[i], dio[i]);
	}
	return ret;
}

static ssize_t mdp_fgprobe_write(struct file *file, const char __user *ubuf,
				 size_t len, loff_t *ppos)
{
	struct mdp_dev *mdp = file->private_data;
	struct mdp_fgprobe_req *r;
	size_t need = sizeof(*r);
	void *buf;
	int ret, i;

	if (*ppos || len < sizeof(*r) ||
	    len > sizeof(*r) + MTK_MDP3_FG_OPS_MAX * sizeof(struct mtk_mdp3_fg_op) +
		  4 * MTK_MDP3_FG_TBL_MAX)
		return -EINVAL;
	buf = memdup_user(ubuf, len);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	r = buf;
	if (r->num_ops > MTK_MDP3_FG_OPS_MAX) {
		kfree(buf);
		return -EINVAL;
	}
	need += r->num_ops * sizeof(struct mtk_mdp3_fg_op);
	for (i = 0; i < MTK_MDP3_FG_TBLS; i++) {
		if (r->tbl_size[i] > MTK_MDP3_FG_TBL_MAX) {
			kfree(buf);
			return -EINVAL;
		}
		need += r->tbl_size[i];
	}
	if (r->magic != MDP_FGPROBE_MAGIC || len != need) {
		kfree(buf);
		return -EINVAL;
	}
	mutex_lock(&mdp->m2m_lock);
	ret = mdp_vpu_get_locked(mdp);
	mutex_unlock(&mdp->m2m_lock);
	if (!ret) {
		const struct mtk_mdp3_fg_op *ops = (void *)((u8 *)buf + sizeof(*r));

		mdp_fgprobe_run(mdp, r, ops, (const u8 *)(ops + r->num_ops));
		mutex_lock(&mdp->m2m_lock);
		mdp_vpu_put_locked(mdp);
		mutex_unlock(&mdp->m2m_lock);
	}
	kfree(buf);
	return ret ?: len;
}

static ssize_t mdp_fgprobe_read(struct file *file, char __user *ubuf,
				size_t len, loff_t *ppos)
{
	return simple_read_from_buffer(ubuf, len, ppos, mdp_fgprobe_result,
				       strlen(mdp_fgprobe_result));
}

static const struct file_operations mdp_fgprobe_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = mdp_fgprobe_write,
	.read = mdp_fgprobe_read,
};

void mdp_kapi_debugfs_init(struct mdp_dev *mdp)
{
	mdp->kapi_dbg = debugfs_create_dir("mtk-mdp3-kapi", NULL);
	debugfs_create_file("selftest", 0600, mdp->kapi_dbg, mdp,
			    &mdp_kapi_selftest_fops);
	debugfs_create_file("fgprobe", 0600, mdp->kapi_dbg, mdp,
			    &mdp_fgprobe_fops);
	debugfs_create_blob("fgprobe_out", 0400, mdp->kapi_dbg,
			    &mdp_fgprobe_blob);
}
