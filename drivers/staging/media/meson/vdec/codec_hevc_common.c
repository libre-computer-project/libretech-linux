// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2018 Maxime Jourdan <mjourdan@baylibre.com>
 */

#include <linux/dma-mapping.h>
#include <linux/export.h>
#include <linux/gfp.h>
#include <linux/moduleparam.h>
#include <linux/slab.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "codec_hevc_common.h"
#include "vdec_helpers.h"
#include "hevc_regs.h"

/* MMU_COMPRESS_HEADER_SIZE + MMU_MAP_SIZE moved to codec_hevc_common.h
 * so codec_hevc.c's pre-alloc path uses the same constants.  MMU map
 * holds one u32 PFN per FBC body page.  Sized for 8K@8-bit
 * (8192x4320 ~= 14K pages); previous 0x4800 (4608 entries, 18 KB)
 * overflowed at 6K (8128 pages) and produced "MMU map overflow"
 * errors during the cma-opt-sg validation.  64 KB covers up to
 * 16384 pages = roughly 9K@8-bit, with headroom for 10-bit framings.
 */

/*
 * Scatter-gather FBC body allocation.  When true, FBC body pages are
 * allocated individually via alloc_page + dma_map_page instead of a
 * single contiguous dma_alloc_coherent per capture buffer.  The HEVC
 * MMU translates via mmu_map so the hardware doesn't require
 * contiguity.  Removes the contiguous-CMA bottleneck that blocks 6K+
 * on fragmented / small-CMA boards (VP9-006).  See cma-opt-sg-plan.md.
 *
 * Default ON post Engagement B cross-platform validation (GXL VP9-006
 * sequential regression + G12B/SM1 5K/6K/8K matrix all pass).  Kept
 * as a module param so an operator can flip back to contiguous via
 * meson_vdec_core.fbc_sg=N for forensics if a regression appears.
 * Engagement C will remove the param + legacy contig path entirely.
 */
bool codec_hevc_fbc_sg = true;
module_param_named(fbc_sg, codec_hevc_fbc_sg, bool, 0644);
MODULE_PARM_DESC(fbc_sg,
	"Use scatter-gather alloc for FBC body (cma-opt-sg; default on)");
EXPORT_SYMBOL_GPL(codec_hevc_fbc_sg);

/*
 * When true (default), a config-only HEVC access unit (VPS/SPS/PPS/SEI, no VCL
 * slice) does NOT enqueue a decode-order timestamp in esparser -- see
 * codec_hevc_is_config_only() and the fix comment in esparser_queue().  Exposed
 * as a module param purely so the on-board A/B measurement can restore the
 * buggy baseline (skip_config_ts=0) to demonstrate the off-by-one; leave it on.
 */
bool hevc_skip_config_ts = true;
module_param_named(skip_config_ts, hevc_skip_config_ts, bool, 0644);
MODULE_PARM_DESC(skip_config_ts,
	"HEVC: drop the decode-order ts of a config-only AU (no VCL); default on");
EXPORT_SYMBOL_GPL(hevc_skip_config_ts);

/*
 * Does this coded HEVC access unit contain NO VCL slice?
 *
 * Android CCodec feeds a parameter-set AU (VPS/SPS/PPS/SEI) as its own
 * FLAG_CODEC_CONFIG OUTPUT buffer; it decodes no picture.  Scan the Annex-B
 * NAL stream: an HEVC NAL header is the two bytes after a 00 00 01 start
 * code, and nal_unit_type = (byte0 >> 1) & 0x3f.  Types 0..31 are VCL
 * (slices, incl. IDR 19/20 and CRA 21); 32..63 are non-VCL (VPS 32, SPS 33,
 * PPS 34, AUD 35, SEI 39/40, ...).  Return true only if the buffer holds no
 * VCL NAL, i.e. it will not produce a decoded picture.
 *
 * A 4-byte start code (00 00 00 01) is matched at its trailing 00 00 01, so
 * both start-code widths are handled.  Returns early on the first VCL NAL.
 */
bool codec_hevc_is_config_only(const u8 *data, u32 size)
{
	u32 i;

	/* Need at least a 3-byte start code + the 2-byte NAL header. */
	if (!data || size < 5)
		return false;

	for (i = 0; i + 3 < size; i++) {
		if (data[i] != 0 || data[i + 1] != 0 || data[i + 2] != 1)
			continue;

		if (((data[i + 3] >> 1) & 0x3f) <= 31)
			return false;	/* VCL slice -> a real picture */

		i += 2;			/* skip the start code just matched */
	}

	return true;			/* no VCL NAL -> config-only AU */
}
EXPORT_SYMBOL_GPL(codec_hevc_is_config_only);

/*
 * Does this coded HEVC access unit start a new coded video sequence, i.e. is
 * its first VCL NAL an IDR (19, 20) or a BLA (16-18)?  Same Annex-B walk as
 * codec_hevc_is_config_only().  The esparser asks when it queues the buffer,
 * before the firmware has parsed it.
 */
bool codec_hevc_au_starts_cvs(const u8 *data, u32 size)
{
	u32 i;
	u8 type;

	if (!data || size < 5)
		return false;

	for (i = 0; i + 3 < size; i++) {
		if (data[i] != 0 || data[i + 1] != 0 || data[i + 2] != 1)
			continue;

		type = (data[i + 3] >> 1) & 0x3f;
		if (type <= 31)		/* first VCL NAL decides */
			return type >= 16 && type <= 20;

		i += 2;
	}

	return false;
}
EXPORT_SYMBOL_GPL(codec_hevc_au_starts_cvs);

const u16 vdec_hevc_parser_cmd[] = {
	0x0401,	0x8401,	0x0800,	0x0402,
	0x9002,	0x1423,	0x8CC3,	0x1423,
	0x8804,	0x9825,	0x0800,	0x04FE,
	0x8406,	0x8411,	0x1800,	0x8408,
	0x8409,	0x8C2A,	0x9C2B,	0x1C00,
	0x840F,	0x8407,	0x8000,	0x8408,
	0x2000,	0xA800,	0x8410,	0x04DE,
	0x840C,	0x840D,	0xAC00,	0xA000,
	0x08C0,	0x08E0,	0xA40E,	0xFC00,
	0x7C00
};
EXPORT_SYMBOL_GPL(vdec_hevc_parser_cmd);

/* Configure decode head read mode */
void codec_hevc_setup_decode_head(struct amvdec_session *sess, int is_10bit)
{
	struct amvdec_core *core = sess->core;
	u32 cw = max(sess->width, sess->coded_width);
	u32 ch = max(sess->height, sess->coded_height);
	u32 width_64 = ALIGN(cw, 64) / 64;
	u32 height_32 = ALIGN(ch, 32) / 32;
	/* BSP mem_saving_mode: 8-bit FBC uses 3200 bytes per 64x32 block,
	 * 10-bit uses 4096.  SAO_CTRL5 BIT(9) enables mem_saving_mode for
	 * 8-bit, so BODY_LENGTH must match the compressed block size the
	 * hardware actually writes.  Buffers are allocated at 4096/block
	 * (the maximum), so 8-bit wastes ~20% but is always large enough.
	 */
	u32 body_size = (is_10bit ? 4096 : 3200) * width_64 * height_32;
	u32 head_size = amvdec_am21c_head_size(cw, ch);
	int use_mmu = codec_hevc_use_mmu(core->platform->revision,
					 sess->pixfmt_cap, is_10bit);

	if (!use_mmu && !codec_hevc_use_fbc(sess->pixfmt_cap, is_10bit)) {
		/* Enable 2-plane reference read mode */
		amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL1, BIT(31));
		return;
	}

	if (use_mmu) {
		/* MMU mode: compressed decode via page-table translation */
		amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL1, BIT(4));
		amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL2, 0);
		/* Enable MMU in SAO (BSP init_decode_head_hw) */
		amvdec_write_dos_bits(core, HEVC_SAO_CTRL9, BIT(0));
	} else {
		amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL1, 0);
		if (core->platform->revision < VDEC_REVISION_SM1)
			amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL2,
					 body_size / 32);
	}

	amvdec_write_dos(core, HEVC_CM_BODY_LENGTH, body_size);
	amvdec_write_dos(core, HEVC_CM_HEADER_OFFSET, body_size);
	amvdec_write_dos(core, HEVC_CM_HEADER_LENGTH, head_size);
}
EXPORT_SYMBOL_GPL(codec_hevc_setup_decode_head);

static void codec_hevc_setup_buffers_gxbb(struct amvdec_session *sess,
					  struct codec_hevc_common *comm,
					  int is_10bit)
{
	struct amvdec_core *core = sess->core;
	struct v4l2_m2m_buffer *buf;
	u32 buf_num = v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx);
	dma_addr_t buf_y_paddr = 0;
	dma_addr_t buf_uv_paddr = 0;
	u32 idx = 0;
	u32 val;
	int i;

	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR, 0);

	v4l2_m2m_for_each_dst_buf(sess->m2m_ctx, buf) {
		struct vb2_buffer *vb = &buf->vb.vb2_buf;

		idx = vb->index;

		if (codec_hevc_use_downsample(sess->pixfmt_cap, is_10bit))
			buf_y_paddr = comm->fbc_buffer_paddr[idx];
		else
			buf_y_paddr = vb2_dma_contig_plane_dma_addr(vb, 0);

		if (codec_hevc_use_fbc(sess->pixfmt_cap, is_10bit)) {
			val = buf_y_paddr | (idx << 8) | 1;
			amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CMD_ADDR,
					 val);
		} else {
			if (vb->num_planes > 1)
				buf_uv_paddr = vb2_dma_contig_plane_dma_addr(vb, 1);
			else
				buf_uv_paddr = buf_y_paddr + amvdec_get_output_size(sess);
			val = buf_y_paddr | ((idx * 2) << 8) | 1;
			amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CMD_ADDR,
					 val);
			val = buf_uv_paddr | ((idx * 2 + 1) << 8) | 1;
			amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CMD_ADDR,
					 val);
		}
	}

	if (codec_hevc_use_fbc(sess->pixfmt_cap, is_10bit))
		val = buf_y_paddr | (idx << 8) | 1;
	else
		val = buf_y_paddr | ((idx * 2) << 8) | 1;

	/* Fill the remaining unused slots with the last buffer's Y addr */
	for (i = buf_num; i < MAX_REF_PIC_NUM; ++i)
		amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CMD_ADDR, val);

	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR, 1);
	amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR, 1);
	for (i = 0; i < 32; ++i)
		amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR, 0);
}

static void codec_hevc_setup_buffers_gxl(struct amvdec_session *sess,
					 struct codec_hevc_common *comm,
					 int is_10bit)
{
	struct amvdec_core *core = sess->core;
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(sess->m2m_ctx);
	u32 revision = core->platform->revision;
	u32 pixfmt_cap = sess->pixfmt_cap;
	int i;

	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR,
			 ANC2AXI_CONF_AUTO_INC);

	/*
	 * MMU mode: an entry is the slot's own MMU header.  Take the slots from
	 * the pool: this runs for every picture, and a client may free and
	 * allocate its CAPTURE buffers under a running decode (HEVC
	 * capture_detach).  A picture set up in between then got a table with
	 * entries missing and the ones behind them shifted.
	 */
	if (codec_hevc_use_mmu(revision, pixfmt_cap, is_10bit)) {
		for (i = 0; i < MAX_REF_PIC_NUM && comm->mmu_header_vaddr[i]; ++i)
			amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_DATA,
					 comm->mmu_header_paddr[i] >> 5);
		goto table_done;
	}

	/* Iterate over ALL allocated capture buffers, not just queued ones.
	 * The firmware references frames by their ANC2AXI table index,
	 * which must correspond to the vb2 buffer index. If we only fill
	 * entries for queued buffers, reference frames that have been
	 * dequeued to userspace will have wrong ANC2AXI entries, causing
	 * inter-frame reference corruption (P-frames referencing wrong data).
	 */
	for (i = 0; i < vb2_get_num_buffers(q); ++i) {
		struct vb2_buffer *vb = vb2_get_buffer(q, i);
		dma_addr_t buf_y_paddr = 0;
		dma_addr_t buf_uv_paddr = 0;

		if (!vb)
			continue;

		if (codec_hevc_use_downsample(pixfmt_cap, is_10bit))
			buf_y_paddr = comm->fbc_buffer_paddr[i];
		else
			buf_y_paddr = vb2_dma_contig_plane_dma_addr(vb, 0);

		amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_DATA,
				 buf_y_paddr >> 5);

		if (!codec_hevc_use_fbc(pixfmt_cap, is_10bit)) {
			if (vb->num_planes > 1)
				buf_uv_paddr = vb2_dma_contig_plane_dma_addr(vb, 1);
			else
				buf_uv_paddr = buf_y_paddr + amvdec_get_output_size(sess);
			amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_DATA,
					 buf_uv_paddr >> 5);
		}
	}

table_done:
	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR, 1);
	amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR, 1);
	for (i = 0; i < 32; ++i)
		amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR, 0);
}

/*
 * Free one scatter-gather FBC body buffer: dma_unmap + free each page,
 * then release the bookkeeping arrays.  Idempotent via the NULL checks
 * so it's safe to call on partially-allocated state during unwind.
 */
static void codec_hevc_free_fbc_sg_one(struct device *dev,
				       struct codec_hevc_fbc_sg *sg)
{
	u32 i;

	if (!sg->pages)
		return;

	for (i = 0; i < sg->nb_pages; ++i) {
		if (sg->page_paddr && sg->page_paddr[i])
			dma_unmap_page(dev, sg->page_paddr[i], PAGE_SIZE,
				       DMA_BIDIRECTIONAL);
		if (sg->pages[i])
			__free_page(sg->pages[i]);
	}
	kfree(sg->page_paddr);
	kfree(sg->pages);
	sg->page_paddr = NULL;
	sg->pages = NULL;
	sg->nb_pages = 0;
}

static int codec_hevc_alloc_fbc_sg_one(struct device *dev,
				       struct codec_hevc_fbc_sg *sg,
				       u32 nb_pages)
{
	u32 i;

	sg->pages = kcalloc(nb_pages, sizeof(*sg->pages), GFP_KERNEL);
	if (!sg->pages)
		return -ENOMEM;

	sg->page_paddr = kcalloc(nb_pages, sizeof(*sg->page_paddr),
				 GFP_KERNEL);
	if (!sg->page_paddr) {
		kfree(sg->pages);
		sg->pages = NULL;
		return -ENOMEM;
	}

	for (i = 0; i < nb_pages; ++i) {
		sg->pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!sg->pages[i])
			goto unwind;

		sg->page_paddr[i] = dma_map_page(dev, sg->pages[i], 0,
						 PAGE_SIZE,
						 DMA_BIDIRECTIONAL);
		if (dma_mapping_error(dev, sg->page_paddr[i])) {
			__free_page(sg->pages[i]);
			sg->pages[i] = NULL;
			sg->page_paddr[i] = 0;
			goto unwind;
		}
	}
	sg->nb_pages = nb_pages;
	return 0;

unwind:
	sg->nb_pages = i;  /* free what we did allocate */
	codec_hevc_free_fbc_sg_one(dev, sg);
	return -ENOMEM;
}

void codec_hevc_free_fbc_buffers(struct amvdec_session *sess,
				 struct codec_hevc_common *comm)
{
	struct device *dev = sess->core->dev;
	int i;

	/*
	 * Free contig path buffers (NULL when sg mode was used) at the size
	 * they were allocated with: after a source change sess holds the new
	 * resolution.
	 */
	for (i = 0; i < MAX_REF_PIC_NUM; ++i) {
		if (comm->fbc_buffer_vaddr[i]) {
			dma_free_coherent(dev, comm->fbc_buffer_size,
					  comm->fbc_buffer_vaddr[i],
					  comm->fbc_buffer_paddr[i]);
			comm->fbc_buffer_vaddr[i] = NULL;
		}
		comm->fbc_buffer_paddr[i] = 0;
	}

	/* Free sg path buffers (NULL when contig mode was used). */
	for (i = 0; i < MAX_REF_PIC_NUM; ++i)
		codec_hevc_free_fbc_sg_one(dev, &comm->fbc_sg[i]);

	/* Free the M2 internal NV12 decode pool (NULL unless NV12+MMU). */
	for (i = 0; i < MAX_REF_PIC_NUM; ++i) {
		if (comm->nv12_internal_vaddr[i]) {
			if (comm->nv12_internal_cached)
				dma_free_noncoherent(dev, comm->nv12_internal_size,
						     comm->nv12_internal_vaddr[i],
						     comm->nv12_internal_paddr[i],
						     DMA_FROM_DEVICE);
			else
				dma_free_coherent(dev, comm->nv12_internal_size,
						  comm->nv12_internal_vaddr[i],
						  comm->nv12_internal_paddr[i]);
			comm->nv12_internal_vaddr[i] = NULL;
		}
	}
}
EXPORT_SYMBOL_GPL(codec_hevc_free_fbc_buffers);

/*
 * Number of internal decode-pool slots to allocate (FBC body, MMU header,
 * and the M2 NV12 shadow buffer).  These pools are indexed by BUFFER INDEX:
 * for VP9 and the non-M2 HEVC paths that index is the vb2 CAPTURE buffer
 * index; for the HEVC M2 shadow-copy path (codec_hevc.c) it is an internal
 * decode SLOT in [0, dpb_size) that is decoupled from the vb2 index.
 *
 * The pools were previously allocated by iterating v4l2_m2m_for_each_dst_buf()
 * -- i.e. only the CAPTURE buffers that happen to be QUEUED at setup_buffers()
 * time.  On the MMAP path userspace QBUFs every CAPTURE buffer (in index order)
 * before STREAMON, so that set is dense [0, num_dst_bufs) and every decode slot
 * has a backing buffer.  The Android CCodec / v4l2_codec2 surface path instead
 * STREAMONs CAPTURE with ZERO buffers queued and then QBUFs Surface graphic
 * blocks incrementally AND out of index order (the same divergence H.264
 * commit 23eb61ae fixes) -- so at setup only a sparse subset is queued, the
 * pools end up populated at scattered indices, and an M2 decode slot in
 * [0, dpb_size) can map to an UNALLOCATED (NULL / paddr 0) backing buffer.
 * The firmware then DMAs the FBC body through a page table pointing at physical
 * page 0 and the frame can never be staged to a vb2 (nv12_internal[slot] NULL),
 * so its slot is never recycled and the pool exhausts after a few pictures
 * ("HEVC: no free decode slot").
 *
 * Allocate densely over the full allocated CAPTURE buffer count instead, so
 * every index in [0, num_dst_bufs) -- and hence every M2 slot in
 * [0, dpb_size) <= [0, num_dst_bufs) -- has a backing buffer regardless of QBUF
 * order or timing.  Identity on MMAP (all buffers are queued anyway).  Bounded
 * by MAX_REF_PIC_NUM (the pool array size).
 */
static u32 codec_hevc_pool_slots(struct amvdec_session *sess)
{
	u32 n = sess->num_dst_bufs;

	if (!n)
		n = v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx);
	return min_t(u32, n, MAX_REF_PIC_NUM);
}

static int codec_hevc_alloc_fbc_buffers(struct amvdec_session *sess,
					struct codec_hevc_common *comm)
{
	struct device *dev = sess->core->dev;
	u32 am21_size = amvdec_am21c_size(max(sess->width, sess->coded_width),
					  max(sess->height, sess->coded_height),
					  comm->is_10bit);

	/* FBC-output capture: the vb2 capture buffer IS the FBC body
	 * (sized at queue_setup to amvdec_am21c_size).  Driver doesn't
	 * allocate its own FBC storage; codec_hevc_fill_mmu_map and
	 * codec_vp9_set_sao both pick up the vb2 dma_addr directly
	 * through the non-NV12 branches they already have.
	 */
	if (codec_hevc_is_fbc_output(sess->pixfmt_cap))
		return 0;

	/* Already allocated (setup_buffers is called from both
	 * resume and setup_decode on every frame).  Check either
	 * storage since they're mutually exclusive by param.
	 */
	if (comm->fbc_buffer_vaddr[0] || comm->fbc_sg[0].pages)
		return 0;

	if (codec_hevc_fbc_sg) {
		/* Scatter-gather: per-page alloc_page + dma_map_page.
		 * Eliminates the contiguous-CMA requirement.  See
		 * cma-opt-sg-plan.md.
		 */
		u32 nb_pages = DIV_ROUND_UP(am21_size, PAGE_SIZE);
		u32 slots = codec_hevc_pool_slots(sess);
		u32 idx;
		int ret;

		for (idx = 0; idx < slots; idx++) {
			ret = codec_hevc_alloc_fbc_sg_one(dev,
							  &comm->fbc_sg[idx],
							  nb_pages);
			if (ret) {
				codec_hevc_free_fbc_buffers(sess, comm);
				return ret;
			}
		}
		return 0;
	}

	/* Contiguous legacy path. */
	{
		u32 slots = codec_hevc_pool_slots(sess);
		u32 idx;

		comm->fbc_buffer_size = am21_size;
		for (idx = 0; idx < slots; idx++) {
			dma_addr_t paddr;
			/* Large and contiguous: fail with -ENOMEM, no splat. */
			void *vaddr = dma_alloc_coherent(dev, am21_size, &paddr,
							 GFP_KERNEL | __GFP_NOWARN);
			if (!vaddr) {
				codec_hevc_free_fbc_buffers(sess, comm);
				return -ENOMEM;
			}

			comm->fbc_buffer_vaddr[idx] = vaddr;
			comm->fbc_buffer_paddr[idx] = paddr;
		}
	}

	return 0;
}

void codec_hevc_free_mmu_headers(struct amvdec_session *sess,
				 struct codec_hevc_common *comm)
{
	struct device *dev = sess->core->dev;
	int i;

	for (i = 0; i < MAX_REF_PIC_NUM; ++i) {
		if (comm->mmu_header_vaddr[i]) {
			dma_free_coherent(dev, MMU_COMPRESS_HEADER_SIZE,
					  comm->mmu_header_vaddr[i],
					  comm->mmu_header_paddr[i]);
			comm->mmu_header_vaddr[i] = NULL;
		}
		/* codec_hevc_fill_mmu_map() takes 0 for "no header" */
		comm->mmu_header_paddr[i] = 0;
	}

	if (comm->mmu_map_vaddr) {
		dma_free_coherent(dev, MMU_MAP_SIZE,
				  comm->mmu_map_vaddr,
				  comm->mmu_map_paddr);
		comm->mmu_map_vaddr = NULL;
	}
}
EXPORT_SYMBOL_GPL(codec_hevc_free_mmu_headers);

static int codec_hevc_alloc_mmu_headers(struct amvdec_session *sess,
					struct codec_hevc_common *comm)
{
	struct device *dev = sess->core->dev;
	u32 slots = codec_hevc_pool_slots(sess);
	u32 idx;

	/* Already allocated (setup_buffers is called from both
	 * resume and setup_decode on every frame).  Must NOT
	 * reallocate -- the hardware writes FBC translation data
	 * into the per-frame MMU headers during decode.  If we
	 * allocate new headers, the ANC2AXI table points to fresh
	 * (zeroed) headers instead of the ones populated by
	 * previous frame decodes, causing reference corruption.
	 * Check mmu_header_vaddr[0] (not mmu_map_vaddr) because
	 * the MMU map may be pre-allocated in codec_hevc_start()
	 * for GXL before capture buffers exist.
	 */
	if (comm->mmu_header_vaddr[0])
		return 0;

	if (!comm->mmu_map_vaddr) {
		comm->mmu_map_vaddr = dma_alloc_coherent(dev, MMU_MAP_SIZE,
							 &comm->mmu_map_paddr,
							 GFP_KERNEL);
		if (!comm->mmu_map_vaddr)
			return -ENOMEM;
	}

	for (idx = 0; idx < slots; idx++) {
		dma_addr_t paddr;
		void *vaddr = dma_alloc_coherent(dev, MMU_COMPRESS_HEADER_SIZE,
						 &paddr, GFP_KERNEL);
		if (!vaddr) {
			codec_hevc_free_mmu_headers(sess, comm);
			return -ENOMEM;
		}

		comm->mmu_header_vaddr[idx] = vaddr;
		comm->mmu_header_paddr[idx] = paddr;
	}

	return 0;
}

/*
 * M2 shadow-copy: allocate the driver-owned internal NV12 decode pool, one
 * buffer per decode slot (indexed like the FBC buffers, by vb2 index 0..dpb-1).
 * The SAO double-write target points here instead of at the vb2 capture buffer,
 * so the decode slot is decoupled from the userspace vb2 buffer and a
 * buffer-holding downstream consumer can't starve the decode pool
 * (KI-061/KI-115 capture-exhaustion deadlock).  Only the NV12-output + MMU
 * (G12A+) path uses this; FBC-output and GXL non-MMU keep the vb2 decode target.
 */
static int codec_hevc_alloc_nv12_internal(struct amvdec_session *sess,
					  struct codec_hevc_common *comm)
{
	struct device *dev = sess->core->dev;
	u32 slots = codec_hevc_pool_slots(sess);
	u32 sz = amvdec_get_output_size(sess);
	u32 idx;

	sz = sz + sz / 2;  /* NV12 payload: Y + UV (= Y/2) */

	if (comm->nv12_internal_vaddr[0])
		return 0;

	comm->nv12_internal_size = sz;
	/*
	 * Cacheable (non-coherent) on G12A+: the CPU only reads a slot, once per
	 * picture, to copy it into the vb2 (codec_hevc_stage_output(), which
	 * invalidates it first).  A coherent slot is mapped uncached on these
	 * SoCs, and that copy then ran at uncached read speed: 3.0-3.2 ms for
	 * one 512x512 picture, as long as the picture took to decode twice over.
	 * GXL keeps coherent slots: measured on G12B and SM1 only.
	 */
	comm->nv12_internal_cached =
		sess->core->platform->revision >= VDEC_REVISION_G12A;
	for (idx = 0; idx < slots; idx++) {
		dma_addr_t paddr;
		/*
		 * One NV12 frame per slot, contiguous. When CMA cannot hold it
		 * the DMA layer falls back to the buddy allocator at an order
		 * above MAX_PAGE_ORDER, which WARNs; the -ENOMEM below is the
		 * real report.
		 */
		void *vaddr = comm->nv12_internal_cached ?
			dma_alloc_noncoherent(dev, sz, &paddr, DMA_FROM_DEVICE,
					      GFP_KERNEL | __GFP_NOWARN) :
			dma_alloc_coherent(dev, sz, &paddr,
					   GFP_KERNEL | __GFP_NOWARN);

		if (!vaddr) {
			codec_hevc_free_fbc_buffers(sess, comm);
			return -ENOMEM;
		}
		/* no CPU line of the slot may be written back over the decode */
		if (comm->nv12_internal_cached)
			dma_sync_single_for_device(dev, paddr, sz,
						   DMA_FROM_DEVICE);
		comm->nv12_internal_vaddr[idx] = vaddr;
		comm->nv12_internal_paddr[idx] = paddr;
	}
	return 0;
}

static_assert(VDEC_HEVC_MAX_BLOCKS * MMU_COMPRESS_HEADER_PER_BLOCK <=
	      MMU_COMPRESS_HEADER_SIZE);

/*
 * Pages of one compressed frame, or -E2BIG if the MMU map has no room for it,
 * or the header buffer has none. amvdec_src_change() has refused such a
 * stream already; this is the last look before the engine writes.
 */
static int codec_hevc_mmu_pages(struct amvdec_session *sess,
				struct codec_hevc_common *comm)
{
	u32 cw = max(sess->width, sess->coded_width);
	u32 ch = max(sess->height, sess->coded_height);
	u32 nb_pages = amvdec_am21c_size(cw, ch, comm->is_10bit) / PAGE_SIZE;
	u32 max_pages = MMU_MAP_SIZE / sizeof(u32);

	if (ch > amvdec_max_other_side(sess->fmt_out, cw)) {
		dev_err(sess->core->dev,
			"%ux%u has more than %u blocks of 64x64: not decoded\n",
			cw, ch, VDEC_HEVC_MAX_BLOCKS);
		return -E2BIG;
	}

	if (nb_pages > max_pages) {
		dev_err(sess->core->dev,
			"%ux%u (%u bit) needs %u pages, the MMU map holds %u: not decoded\n",
			cw, ch, comm->is_10bit ? 10 : 8,
			nb_pages, max_pages);
		return -E2BIG;
	}

	return nb_pages;
}

int codec_hevc_setup_buffers(struct amvdec_session *sess,
			     struct codec_hevc_common *comm,
			     int is_10bit)
{
	struct amvdec_core *core = sess->core;
	int ret;

	/* Remember bit depth for free/fill paths (see comm->is_10bit) */
	comm->is_10bit = !!is_10bit;

	/* before anything is allocated for a picture that cannot be decoded */
	if (codec_hevc_use_mmu(core->platform->revision,
			       sess->pixfmt_cap, is_10bit)) {
		ret = codec_hevc_mmu_pages(sess, comm);
		if (ret < 0)
			return ret;
	}

	if (codec_hevc_use_downsample(sess->pixfmt_cap, is_10bit) ||
	    codec_hevc_use_mmu(core->platform->revision,
			       sess->pixfmt_cap, is_10bit)) {
		ret = codec_hevc_alloc_fbc_buffers(sess, comm);
		if (ret)
			return ret;
	}

	if (codec_hevc_use_mmu(core->platform->revision,
			       sess->pixfmt_cap, is_10bit)) {
		ret = codec_hevc_alloc_mmu_headers(sess, comm);
		if (ret) {
			codec_hevc_free_fbc_buffers(sess, comm);
			return ret;
		}
	}

	/*
	 * M2 shadow-copy decode pool: NV12 and YUV420M output on the MMU path
	 * (every platform).  YUV420M has to take it: the engine writes NV12 only.
	 */
	if (codec_hevc_m2_format(sess->pixfmt_cap) &&
	    codec_hevc_use_mmu(core->platform->revision,
			       sess->pixfmt_cap, is_10bit)) {
		ret = codec_hevc_alloc_nv12_internal(sess, comm);
		if (ret) {
			codec_hevc_free_fbc_buffers(sess, comm);
			return ret;
		}
	}

	if (core->platform->revision == VDEC_REVISION_GXBB)
		codec_hevc_setup_buffers_gxbb(sess, comm, is_10bit);
	else
		codec_hevc_setup_buffers_gxl(sess, comm, is_10bit);

	return 0;
}
EXPORT_SYMBOL_GPL(codec_hevc_setup_buffers);

/*
 * Write the frame buffer table (HEVCD_MPP_ANC2AXI) for the CAPTURE buffers
 * codec_hevc_setup_buffers() set up, again: for a codec that resets the
 * HEVC core between firmware runs (VP9 frame-based).
 */
void codec_hevc_write_buffer_table(struct amvdec_session *sess,
				   struct codec_hevc_common *comm)
{
	if (sess->core->platform->revision == VDEC_REVISION_GXBB)
		codec_hevc_setup_buffers_gxbb(sess, comm, comm->is_10bit);
	else
		codec_hevc_setup_buffers_gxl(sess, comm, comm->is_10bit);
}
EXPORT_SYMBOL_GPL(codec_hevc_write_buffer_table);

/*
 * Map the compressed frame of one decode slot.  The engine writes wherever the
 * map points, so an error means that the picture must not be started.
 */
int codec_hevc_fill_mmu_map(struct amvdec_session *sess,
			    struct codec_hevc_common *comm,
			    int index, struct vb2_buffer *vb)
{
	u32 max_pages = MMU_MAP_SIZE / sizeof(u32);
	u32 *mmu_map = comm->mmu_map_vaddr;
	struct codec_hevc_fbc_sg *sg = &comm->fbc_sg[index];
	u32 first_page, have_pages;
	u32 page = 0;
	int nb_pages;
	u32 i;

	if (!mmu_map) {
		dev_err(sess->core->dev, "MMU map not allocated\n");
		return -EINVAL;
	}

	nb_pages = codec_hevc_mmu_pages(sess, comm);
	if (nb_pages < 0)
		return nb_pages;

	/* the engine writes a header for each picture, to address 0 without it */
	if (!comm->mmu_header_paddr[index]) {
		dev_err(sess->core->dev,
			"MMU map: slot %d has no header: not decoded\n", index);
		return -EINVAL;
	}

	/*
	 * Three cases, by where the FBC body lives:
	 * 1. The driver's sg pages (every pixel format but FBC output; the
	 *    default allocator): write their scattered PFNs.  The HEVC MMU
	 *    translates each FBC virtual page through mmu_map.
	 * 2. The driver's contiguous buffer (the legacy allocator): write
	 *    sequential PFNs from fbc_buffer_paddr.
	 * 3. FBC output (MESON_FBC*_SCATTER): the vb2 CAPTURE buffer is the
	 *    body, sized for it at queue_setup.
	 * Only FBC output may map the vb2 buffer.  A YUV420M (or any non-NV12)
	 * CAPTURE buffer is not body storage: mapping it made the engine write
	 * a 1080p body's 800 pages from each buffer's start, where the buffers
	 * sit 768 pages apart, so past the last one into kernel memory
	 * (KI-206).
	 */
	if (!codec_hevc_is_fbc_output(sess->pixfmt_cap) && sg->pages) {
		dev_dbg(sess->core->dev,
			"MMU map sg: idx=%d nb_pages=%d sg_nb=%u map_paddr=0x%08llx\n",
			index, nb_pages, sg->nb_pages,
			(u64)comm->mmu_map_paddr);

		have_pages = sg->nb_pages;
		if (have_pages < nb_pages)
			goto too_small;

		for (i = 0; i < nb_pages; ++i) {
			page = sg->page_paddr[i] >> PAGE_SHIFT;
			mmu_map[i] = page;
		}
		goto fill_rest;
	}

	if (codec_hevc_is_fbc_output(sess->pixfmt_cap) && vb) {
		first_page = vb2_dma_contig_plane_dma_addr(vb, 0) >> PAGE_SHIFT;
		have_pages = vb2_plane_size(vb, 0) / PAGE_SIZE;
	} else if (!codec_hevc_is_fbc_output(sess->pixfmt_cap) &&
		   comm->fbc_buffer_paddr[index]) {
		first_page = comm->fbc_buffer_paddr[index] >> PAGE_SHIFT;
		have_pages = comm->fbc_buffer_size / PAGE_SIZE;
	} else {
		/* the map still has the previous picture's pages, a reference */
		dev_err(sess->core->dev,
			"MMU map: slot %d has no FBC body storage (pixfmt %p4cc): not decoded\n",
			index, &sess->pixfmt_cap);
		return -EINVAL;
	}

	if (have_pages < nb_pages)
		goto too_small;

	dev_dbg(sess->core->dev,
		"MMU map: idx=%d first_page=0x%x nb_pages=%d fbc_paddr=0x%08llx map_paddr=0x%08llx\n",
		 index, first_page, nb_pages,
		 (u64)comm->fbc_buffer_paddr[index],
		 (u64)comm->mmu_map_paddr);

	for (i = 0; i < nb_pages; ++i) {
		page = first_page + i;
		mmu_map[i] = page;
	}

fill_rest:
	/*
	 * No entry of an earlier, larger picture, whose pages may be freed.  Do
	 * not read the map here: it is uncached, and this runs per picture.
	 */
	for (; i < max_pages; ++i)
		mmu_map[i] = page;

	/* the engine reads the map; it is started by a relaxed write */
	wmb();
	return 0;

too_small:
	dev_err(sess->core->dev,
		"MMU map: slot %d has %u pages, %ux%u needs %d: not decoded\n",
		index, have_pages, sess->width, sess->height, nb_pages);
	return -EINVAL;
}
EXPORT_SYMBOL_GPL(codec_hevc_fill_mmu_map);
