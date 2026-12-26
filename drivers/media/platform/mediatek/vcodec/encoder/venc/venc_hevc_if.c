// SPDX-License-Identifier: GPL-2.0
/*
 * HEVC encoder interface for the MT8195 open SCP firmware.
 *
 * An HEVC instance reaches the SCP on the H.264 encoder IPI: its INIT is the
 * 32-byte common INIT carrying codec_type V4L2_PIX_FMT_HEVC, and a firmware
 * that encodes HEVC acks it with venc_abi_version 2 and the VSI address. The
 * driver writes VPS/SPS/PPS itself (venc_hevc_hdr.c); the firmware programs
 * the VENC for each picture and the hardware writes the slice header and
 * data. Main from 8-bit NV12, and Main 10 from P010 when the firmware acks
 * VENC_HEVC_CAP_MAIN10; I (IDR) and P pictures.
 */

#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/slab.h>

#include "../mtk_vcodec_enc_drv.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../mtk_vcodec_enc.h"
#include "../mtk_vcodec_enc_pm.h"
#include "../venc_drv_base.h"
#include "../venc_ipi_msg.h"
#include "../venc_vpu_if.h"
#include "venc_hevc_hdr.h"

#define VENC_PIC_BITSTREAM_BYTE_CNT 0x0098
#define HEVC_BS_MODE_FRAME 2
#define HEVC_HDR_ALIGN 128

enum venc_hevc_frame_type {
	VENC_HEVC_IDR_FRM,
	VENC_HEVC_I_FRM,
	VENC_HEVC_P_FRM,
};

/* the firmware's work-buffer table (cherry_venc_hevc.c) */
enum venc_hevc_vpu_work_buf {
	VENC_HEVC_WB_RC_INFO0,
	VENC_HEVC_WB_RC_INFO1,
	VENC_HEVC_WB_RC_STAT,
	VENC_HEVC_WB_RC_CODE,
	VENC_HEVC_WB_REC0_LUMA,
	VENC_HEVC_WB_REC0_CHROMA,
	VENC_HEVC_WB_REC1_LUMA,
	VENC_HEVC_WB_REC1_CHROMA,
	VENC_HEVC_WB_MV0,
	VENC_HEVC_WB_MV1,
	VENC_HEVC_WB_UFO0,
	VENC_HEVC_WB_UFO1,
	VENC_HEVC_WB_COL0,
	VENC_HEVC_WB_COL1,
	VENC_HEVC_WB_MAX,
};

struct venc_hevc_vpu_config {
	u32 input_fourcc;
	u32 bitrate;
	u32 pic_w;
	u32 pic_h;
	u32 buf_w;
	u32 buf_h;
	u32 gop_size;
	u32 intra_period;
	u32 framerate;
	u32 profile;
	u32 level;	/* general_level_idc, as written in the VPS and SPS */
	u32 wfd;
};

struct venc_hevc_vpu_buf {
	u32 iova;
	u32 vpua;
	u32 size;
};

struct venc_hevc_vsi {
	struct venc_hevc_vpu_config config;
	struct venc_hevc_vpu_buf work_bufs[VENC_HEVC_WB_MAX];
};

struct venc_hevc_inst {
	void __iomem *hw_base;
	struct mtk_vcodec_mem work_bufs[VENC_HEVC_WB_MAX];
	bool work_buf_allocated;
	unsigned int frm_cnt;
	unsigned int last_bs_size;	/* the previous frame's bytes, for the SCP's rate control */
	unsigned int prepend_hdr;
	struct venc_hevc_hdr_params hdr;
	struct venc_vpu_inst vpu_inst;
	struct venc_hevc_vsi *vsi;
	struct mtk_vcodec_enc_ctx *ctx;
};

static void hevc_enc_free_work_buf(struct venc_hevc_inst *inst)
{
	int i;

	for (i = 0; i < VENC_HEVC_WB_MAX; i++)
		if (inst->work_bufs[i].va)
			mtk_vcodec_mem_free(inst->ctx, &inst->work_bufs[i]);
}

static int hevc_enc_alloc_work_buf(struct venc_hevc_inst *inst)
{
	struct venc_hevc_vpu_buf *wb = inst->vsi->work_bufs;
	struct mtk_vcodec_fw *fw = inst->ctx->dev->fw_handler;
	int i, ret;

	for (i = 0; i < VENC_HEVC_WB_MAX; i++) {
		inst->work_bufs[i].size = wb[i].size;
		ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->work_bufs[i]);
		if (ret) {
			mtk_venc_err(inst->ctx, "cannot allocate buf %d", i);
			hevc_enc_free_work_buf(inst);
			return ret;
		}
		/* the RC program is in the firmware's memory: copy it in */
		if (i == VENC_HEVC_WB_RC_CODE) {
			void *src = mtk_vcodec_fw_map_dm_addr(fw, wb[i].vpua);

			if (IS_ERR_OR_NULL(src)) {
				mtk_venc_err(inst->ctx, "bad RC_CODE address 0x%x", wb[i].vpua);
				hevc_enc_free_work_buf(inst);
				return -EINVAL;
			}
			memcpy(inst->work_bufs[i].va, src, wb[i].size);
		}
		wb[i].iova = inst->work_bufs[i].dma_addr;
		mtk_venc_debug(inst->ctx, "work_buf[%d] iova=%pad size=%zu", i,
			       &inst->work_bufs[i].dma_addr, inst->work_bufs[i].size);
	}
	return 0;
}

static unsigned int hevc_enc_wait_venc_done(struct venc_hevc_inst *inst)
{
	struct mtk_vcodec_enc_ctx *ctx = inst->ctx;

	if (!mtk_vcodec_wait_for_done_ctx(ctx, MTK_INST_IRQ_RECEIVED, WAIT_INTR_TIMEOUT_MS, 0))
		return ctx->irq_status;
	return 0;
}

static int hevc_frame_type(unsigned int frm_cnt, unsigned int gop_size, unsigned int intra_period)
{
	unsigned int period = intra_period ? intra_period : gop_size;

	if (frm_cnt == 0 || (period && frm_cnt % period == 0))
		return VENC_HEVC_IDR_FRM;
	return VENC_HEVC_P_FRM;
}

static int hevc_encode_header(struct venc_hevc_inst *inst, struct mtk_vcodec_mem *bs_buf,
			      unsigned int *bs_size)
{
	int n = venc_hevc_write_headers(&inst->hdr, bs_buf->va, bs_buf->size);

	if (n < 0) {
		mtk_venc_err(inst->ctx, "bitstream buffer too small for the headers");
		return -ENOSPC;
	}
	*bs_size = n;
	return 0;
}

static int hevc_encode_frame(struct venc_hevc_inst *inst, struct venc_frm_buf *frm_buf,
			     struct mtk_vcodec_mem *bs_buf, unsigned int *bs_size)
{
	struct mtk_vcodec_enc_ctx *ctx = inst->ctx;
	struct venc_frame_info frame_info;
	unsigned int irq_status;
	int ret;

	frame_info.frm_count = inst->frm_cnt;
	frame_info.skip_frm_count = 0;
	frame_info.frm_type = hevc_frame_type(inst->frm_cnt, inst->vsi->config.gop_size,
					      inst->vsi->config.intra_period);
	frame_info.prev_bs_size = inst->frm_cnt ? inst->last_bs_size : 0;
	ret = vpu_enc_encode(&inst->vpu_inst, HEVC_BS_MODE_FRAME, frm_buf, bs_buf, &frame_info);
	if (ret)
		return ret;

	irq_status = hevc_enc_wait_venc_done(inst);
	if (irq_status != MTK_VENC_IRQ_STATUS_FRM) {
		mtk_venc_err(ctx, "irq_status=%d failed", irq_status);
		return -EIO;
	}
	*bs_size = readl(inst->hw_base + VENC_PIC_BITSTREAM_BYTE_CNT);
	inst->last_bs_size = *bs_size;
	++inst->frm_cnt;
	mtk_venc_debug(ctx, "frm %d bs_size %d key_frm %d", inst->frm_cnt, *bs_size,
		       inst->vpu_inst.is_key_frm);
	return 0;
}

static int hevc_enc_init(struct mtk_vcodec_enc_ctx *ctx)
{
	struct venc_hevc_inst *inst;
	int ret;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	inst->vpu_inst.ctx = ctx;
	inst->vpu_inst.id = SCP_IPI_VENC_H264;
	inst->vpu_inst.hevc = 1;
	inst->hw_base = mtk_vcodec_get_reg_addr(inst->ctx->dev->reg_base, VENC_SYS);

	ret = vpu_enc_init(&inst->vpu_inst);
	if (ret) {
		kfree(inst);
		return ret;
	}
	inst->vsi = inst->vpu_inst.vsi;
	ctx->drv_handle = inst;
	return 0;
}

static int hevc_enc_encode(void *handle, enum venc_start_opt opt, struct venc_frm_buf *frm_buf,
			   struct mtk_vcodec_mem *bs_buf, struct venc_done_result *result)
{
	struct venc_hevc_inst *inst = handle;
	struct mtk_vcodec_enc_ctx *ctx = inst->ctx;
	struct mtk_vcodec_mem frm_bs;
	unsigned int hdr_size = 0, frm_size;
	int ret = 0;

	enable_irq(ctx->dev->enc_irq);

	switch (opt) {
	case VENC_START_OPT_ENCODE_SEQUENCE_HEADER:
		ret = hevc_encode_header(inst, bs_buf, &hdr_size);
		if (ret)
			break;
		result->bs_size = hdr_size;
		result->is_key_frm = false;
		break;

	case VENC_START_OPT_ENCODE_FRAME:
		frm_bs = *bs_buf;
		if (inst->prepend_hdr) {
			unsigned int pad;

			ret = hevc_encode_header(inst, bs_buf, &hdr_size);
			if (ret)
				break;
			/* the VENC writes from a 128-byte boundary: zero bytes
			 * (Annex B trailing_zero_8bits) fill the gap */
			pad = ALIGN(hdr_size, HEVC_HDR_ALIGN) - hdr_size;
			memset(bs_buf->va + hdr_size, 0, pad);
			hdr_size += pad;
			frm_bs.va = bs_buf->va + hdr_size;
			frm_bs.dma_addr = bs_buf->dma_addr + hdr_size;
			frm_bs.size = bs_buf->size - hdr_size;
		}
		ret = hevc_encode_frame(inst, frm_buf, &frm_bs, &frm_size);
		if (ret)
			break;
		result->bs_size = hdr_size + frm_size;
		result->is_key_frm = inst->vpu_inst.is_key_frm;
		inst->prepend_hdr = 0;
		break;

	default:
		mtk_venc_err(ctx, "venc_start_opt %d not supported", opt);
		ret = -EINVAL;
		break;
	}

	disable_irq(ctx->dev->enc_irq);
	return ret;
}

static void hevc_enc_set_vsi_configs(struct venc_hevc_inst *inst, struct venc_enc_param *enc_prm)
{
	struct venc_hevc_vpu_config *c = &inst->vsi->config;
	struct venc_hevc_hdr_params *h = &inst->hdr;
	bool main10 = enc_prm->input_yuv_fmt == VENC_YUV_FORMAT_P010;

	c->input_fourcc = enc_prm->input_yuv_fmt;
	c->bitrate = enc_prm->bitrate;
	c->pic_w = enc_prm->width;
	c->pic_h = enc_prm->height;
	c->buf_w = enc_prm->buf_width;
	c->buf_h = enc_prm->buf_height;
	c->gop_size = enc_prm->gop_size;
	c->framerate = enc_prm->frm_rate;
	c->intra_period = enc_prm->intra_period;
	/* vpud's profile enum: 1 Main, 2 Main 10; the bit depth follows the
	 * input format */
	c->profile = main10 ? 2 : 1;
	c->level = venc_hevc_level_for_size(enc_prm->width, enc_prm->height, 0);
	c->wfd = 0;

	/* the parameter sets carry what the firmware programs; the VUI colour
	 * description is vpud's default for the size (BT.601 below 720 lines,
	 * BT.709 from 720) */
	memset(h, 0, sizeof(*h));
	h->width = enc_prm->width;
	h->height = enc_prm->height;
	h->level_idc = c->level;
	h->bit_depth = main10 ? 10 : 8;
	h->fps = enc_prm->frm_rate;
	h->video_format = 5;
	if (enc_prm->height >= 720) {
		h->colour_primaries = 1;
		h->transfer_characteristics = 1;
		h->matrix_coefficients = 1;
	} else {
		h->colour_primaries = 5;
		h->transfer_characteristics = 6;
		h->matrix_coefficients = 5;
	}
}

static int hevc_enc_set_param(void *handle, enum venc_set_param_type type,
			      struct venc_enc_param *enc_prm)
{
	struct venc_hevc_inst *inst = handle;
	int ret = 0;

	switch (type) {
	case VENC_SET_PARAM_ENC:
		if (enc_prm->input_yuv_fmt != VENC_YUV_FORMAT_NV12 &&
		    !(enc_prm->input_yuv_fmt == VENC_YUV_FORMAT_P010 &&
		      (inst->vpu_inst.hevc_caps & VENC_HEVC_CAP_MAIN10))) {
			mtk_venc_err(inst->ctx, "HEVC encode takes NV12%s only",
				     inst->vpu_inst.hevc_caps & VENC_HEVC_CAP_MAIN10 ? " or P010" : "");
			return -EINVAL;
		}
		hevc_enc_set_vsi_configs(inst, enc_prm);
		ret = vpu_enc_set_param(&inst->vpu_inst, type, enc_prm);
		if (ret)
			break;
		if (inst->work_buf_allocated) {
			hevc_enc_free_work_buf(inst);
			inst->work_buf_allocated = false;
		}
		ret = hevc_enc_alloc_work_buf(inst);
		if (ret)
			break;
		inst->work_buf_allocated = true;
		break;
	case VENC_SET_PARAM_PREPEND_HEADER:
		inst->prepend_hdr = 1;
		break;
	case VENC_SET_PARAM_FORCE_INTRA:
	case VENC_SET_PARAM_GOP_SIZE:
	case VENC_SET_PARAM_INTRA_PERIOD:
		inst->frm_cnt = 0;
		fallthrough;
	default:
		ret = vpu_enc_set_param(&inst->vpu_inst, type, enc_prm);
		break;
	}
	return ret;
}

static int hevc_enc_deinit(void *handle)
{
	struct venc_hevc_inst *inst = handle;
	int ret = vpu_enc_deinit(&inst->vpu_inst);

	if (inst->work_buf_allocated)
		hevc_enc_free_work_buf(inst);
	kfree(inst);
	return ret;
}

unsigned int venc_hevc_caps(struct mtk_vcodec_enc_ctx *ctx)
{
	struct venc_hevc_inst *inst = ctx->drv_handle;

	return inst ? inst->vpu_inst.hevc_caps : 0;
}

const struct venc_common_if venc_hevc_if = {
	.init = hevc_enc_init,
	.encode = hevc_enc_encode,
	.set_param = hevc_enc_set_param,
	.deinit = hevc_enc_deinit,
};
