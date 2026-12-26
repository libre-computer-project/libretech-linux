// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT8186 SCP MDP ABI conversion.
 *
 * The MT8186 scp.img speaks an older, narrower form of the MDP shared
 * memory ABI than either layout the driver has (u8 counters, u16 sizes,
 * 24-byte crop, 45-byte subframe, 14 subframes). Every MT8186 engine's
 * data is a subset of the MT8195 structure for that engine, so the driver
 * runs MT8186 as an MT8195-class platform and converts at the SCP boundary:
 * the frame parameter on the way out, the computed config on the way back.
 */

#include <linux/bits.h>
#include <linux/build_bug.h>
#include <linux/errno.h>
#include <linux/stddef.h>
#include <linux/string.h>
#include "mtk-mdp3-comp.h"
#include "mtk-mdp3-scp8186.h"

static_assert(sizeof(struct img_ipi_frameparam_8186) == 510);
static_assert(offsetof(struct img_ipi_frameparam_8186, config_data) == 486);
static_assert(offsetof(struct img_ipi_frameparam_8186, inputs) == 28);
static_assert(offsetof(struct img_ipi_frameparam_8186, outputs) == 166);
static_assert(sizeof(struct img_input_8186) == 46);
static_assert(sizeof(struct img_output_8186) == 72);
static_assert(sizeof(struct img_comp_frame_8186) == 37);
static_assert(sizeof(struct img_comp_subfrm_8186) == 45);
static_assert(offsetof(struct img_compparam_8186, subfrms) == 65);
static_assert(offsetof(struct img_compparam_8186, num_subfrms) == 695);
static_assert(offsetof(struct img_compparam_8186, rdma) == 699);
static_assert(sizeof(struct img_compparam_8186) == 1155);
static_assert(offsetof(struct img_config_8186, ctrls) == 23104);
static_assert(sizeof(struct img_config_8186) == 29884);
static_assert(2 * sizeof(struct img_config_8186) == IMG_CONFIG_8186_FW_SYNC);
static_assert(sizeof(struct img_mmsys_ctrl_8186) == sizeof(struct img_mmsys_ctrl));
static_assert(IMG_MAX_SUBFRAMES_8186 <= IMG_MAX_SUBFRAMES_8195);

static void pack_buffer(const struct img_image_buffer *b,
			struct img_image_buffer_8186 *w)
{
	int i;

	w->format.width = b->format.width;
	w->format.height = b->format.height;
	w->format.colorformat = b->format.colorformat;
	w->format.ycbcr_prof = b->format.ycbcr_prof;
	for (i = 0; i < IMG_MAX_PLANES_8186; i++) {
		w->format.plane_fmt[i].size = b->format.plane_fmt[i].size;
		w->format.plane_fmt[i].stride = b->format.plane_fmt[i].stride;
		w->iova[i] = b->iova[i];
	}
	w->usage = b->usage;
}

static void pack_crop(const struct img_crop *c, struct img_crop_8186 *w)
{
	w->left = c->left;
	w->top = c->top;
	w->width = c->width;
	w->height = c->height;
	w->left_subpix = c->left_subpix;
	w->top_subpix = c->top_subpix;
	w->width_subpix = c->width_subpix;
	w->height_subpix = c->height_subpix;
}

void mdp_scp8186_pack_frame(const struct img_ipi_frameparam *p,
			    struct img_ipi_frameparam_8186 *w)
{
	int i;

	memset(w, 0, sizeof(*w));
	w->index = p->index;
	w->frame_no = p->frame_no;
	w->timestamp.tv_sec = p->timestamp.tv_sec;
	w->timestamp.tv_usec = p->timestamp.tv_usec;
	w->type = p->type;
	w->state = p->state;
	w->num_inputs = p->num_inputs;
	w->num_outputs = p->num_outputs;
	w->drv_data = p->drv_data;
	for (i = 0; i < IMG_MAX_HW_INPUTS_8186; i++) {
		pack_buffer(&p->inputs[i].buffer, &w->inputs[i].buffer);
		w->inputs[i].flags = p->inputs[i].flags;
	}
	for (i = 0; i < IMG_MAX_HW_OUTPUTS_8186; i++) {
		pack_buffer(&p->outputs[i].buffer, &w->outputs[i].buffer);
		pack_crop(&p->outputs[i].crop, &w->outputs[i].crop);
		w->outputs[i].rotation = p->outputs[i].rotation;
		w->outputs[i].flags = p->outputs[i].flags;
	}
	w->tuning_data.present = p->tuning_data.present;
	w->tuning_data.pa = p->tuning_data.pa;
	w->tuning_data.iova = p->tuning_data.iova;
	w->subfrm_data.va = p->subfrm_data.va;
	w->subfrm_data.pa = p->subfrm_data.pa;
	w->subfrm_data.iova = p->subfrm_data.iova;
	w->config_data.va = p->config_data.va;
	w->config_data.pa = p->config_data.pa;
	w->self_data.va = p->self_data.va;
	w->self_data.pa = p->self_data.pa;
}

/* The firmware writes its status back to the u8 at byte 17 (0x18942). */
u8 mdp_scp8186_frame_state(const void *wire)
{
	return ((const struct img_ipi_frameparam_8186 *)wire)->state;
}

static void unpack_crop(const struct img_crop_8186 *w, struct img_crop *c)
{
	c->left = w->left;
	c->top = w->top;
	c->width = w->width;
	c->height = w->height;
	c->left_subpix = w->left_subpix;
	c->top_subpix = w->top_subpix;
	c->width_subpix = w->width_subpix;
	c->height_subpix = w->height_subpix;
}

static void unpack_region(const struct img_region_8186 *w, struct img_region *r)
{
	r->left = w->left;
	r->right = w->right;
	r->top = w->top;
	r->bottom = w->bottom;
}

static void unpack_offset(const struct img_offset_8186 *w, struct img_offset *o)
{
	o->left = w->left;
	o->top = w->top;
	o->left_subpix = w->left_subpix;
	o->top_subpix = w->top_subpix;
}

/*
 * For a 32-bit RGB source going to a 32-bit RGB destination the firmware sets
 * RDMA_SRC_CON bit 25, which keeps the pixels' alpha. In that mode a format 2
 * source (B, G, R, A in memory) reaches WROT with R and B traded, and the RDMA
 * swap bit does not change that, so flip WROT's byte-swap bit instead.
 */
#define RDMA_SRC_CON_FORMAT		GENMASK(3, 0)
#define RDMA_SRC_CON_FORMAT_BGRA	2
#define RDMA_SRC_CON_KEEP_ALPHA		BIT(25)
#define WROT_CONTROL_SWAP		BIT(8)

static bool rdma_trades_r_and_b(u32 src_ctrl)
{
	return (src_ctrl & RDMA_SRC_CON_KEEP_ALPHA) &&
	       (src_ctrl & RDMA_SRC_CON_FORMAT) == RDMA_SRC_CON_FORMAT_BGRA;
}

static int unpack_engine(int type, const struct img_compparam_8186 *w,
			 struct img_compparam_8195 *n, u32 nsub)
{
	u32 i;
	int k;

	switch (type) {
	case MDP_COMP_TYPE_RDMA:
		n->rdma.src_ctrl = w->rdma.src_ctrl;
		n->rdma.comp_ctrl = w->rdma.comp_ctrl;
		n->rdma.control = w->rdma.control;
		for (k = 0; k < IMG_MAX_PLANES; k++) {
			n->rdma.iova[k] = w->rdma.iova[k];
			n->rdma.iova_end[k] = w->rdma.iova_end[k];
		}
		n->rdma.mf_bkgd = w->rdma.mf_bkgd;
		n->rdma.mf_bkgd_in_pxl = w->rdma.mf_bkgd_in_pxl;
		n->rdma.sf_bkgd = w->rdma.sf_bkgd;
		n->rdma.ufo_dec_y = w->rdma.ufo_dec_y;
		n->rdma.ufo_dec_c = w->rdma.ufo_dec_c;
		n->rdma.transform = w->rdma.transform;
		for (i = 0; i < nsub; i++) {
			const struct mdp_rdma_subfrm_8186 *s = &w->rdma.subfrms[i];

			for (k = 0; k < IMG_MAX_PLANES; k++)
				n->rdma.subfrms[i].offset[k] = s->offset[k];
			n->rdma.subfrms[i].offset_0_p = s->offset_0_p;
			n->rdma.subfrms[i].src = s->src;
			n->rdma.subfrms[i].clip = s->clip;
			n->rdma.subfrms[i].clip_ofst = s->clip_ofst;
		}
		return 0;
	case MDP_COMP_TYPE_RSZ:
		n->rsz.coeff_step_x = w->rsz.coeff_step_x;
		n->rsz.coeff_step_y = w->rsz.coeff_step_y;
		n->rsz.control1 = w->rsz.control1;
		n->rsz.control2 = w->rsz.control2;
		for (i = 0; i < nsub; i++) {
			n->rsz.subfrms[i].control2 = w->rsz.subfrms[i].control2;
			n->rsz.subfrms[i].src = w->rsz.subfrms[i].src;
			n->rsz.subfrms[i].clip = w->rsz.subfrms[i].clip;
		}
		return 0;
	case MDP_COMP_TYPE_WROT:
		for (k = 0; k < IMG_MAX_PLANES; k++) {
			n->wrot.iova[k] = w->wrot.iova[k];
			n->wrot.stride[k] = w->wrot.stride[k];
		}
		n->wrot.control = w->wrot.control;
		n->wrot.mat_ctrl = w->wrot.mat_ctrl;
		n->wrot.fifo_test = w->wrot.fifo_test;
		n->wrot.filter = w->wrot.filter;
		for (i = 0; i < nsub; i++) {
			const struct mdp_wrot_subfrm_8186 *s = &w->wrot.subfrms[i];

			for (k = 0; k < IMG_MAX_PLANES; k++)
				n->wrot.subfrms[i].offset[k] = s->offset[k];
			n->wrot.subfrms[i].src = s->src;
			n->wrot.subfrms[i].clip = s->clip;
			n->wrot.subfrms[i].clip_ofst = s->clip_ofst;
			n->wrot.subfrms[i].main_buf = s->main_buf;
		}
		return 0;
	case MDP_COMP_TYPE_TDSHP:
		n->tdshp.cfg = w->tdshp.cfg;
		for (i = 0; i < nsub; i++) {
			n->tdshp.subfrms[i].src = w->tdshp.subfrms[i].src;
			n->tdshp.subfrms[i].clip = w->tdshp.subfrms[i].clip;
			n->tdshp.subfrms[i].clip_ofst = w->tdshp.subfrms[i].clip_ofst;
			n->tdshp.subfrms[i].hist_cfg_0 = w->tdshp.subfrms[i].hist_cfg_0;
			n->tdshp.subfrms[i].hist_cfg_1 = w->tdshp.subfrms[i].hist_cfg_1;
		}
		return 0;
	case MDP_COMP_TYPE_HDR:
		n->hdr.top = w->hdr.top;
		n->hdr.relay = w->hdr.relay;
		for (i = 0; i < nsub; i++) {
			const struct mdp_hdr_subfrm_8186 *s = &w->hdr.subfrms[i];

			n->hdr.subfrms[i].win_size = s->win_size;
			n->hdr.subfrms[i].src = s->src;
			n->hdr.subfrms[i].clip_ofst0 = s->clip_ofst0;
			n->hdr.subfrms[i].clip_ofst1 = s->clip_ofst1;
			n->hdr.subfrms[i].hist_ctrl_0 = s->hist_ctrl_0;
			n->hdr.subfrms[i].hist_ctrl_1 = s->hist_ctrl_1;
			n->hdr.subfrms[i].hdr_top = s->hdr_top;
			n->hdr.subfrms[i].hist_addr = s->hist_addr;
		}
		return 0;
	case MDP_COMP_TYPE_AAL:
		n->aal.cfg_main = w->aal.cfg_main;
		n->aal.cfg = w->aal.cfg;
		for (i = 0; i < nsub; i++) {
			n->aal.subfrms[i].src = w->aal.subfrms[i].src;
			n->aal.subfrms[i].clip = w->aal.subfrms[i].clip;
			n->aal.subfrms[i].clip_ofst = w->aal.subfrms[i].clip_ofst;
		}
		return 0;
	case MDP_COMP_TYPE_COLOR:
		n->color.start = w->color.start;
		for (i = 0; i < nsub; i++) {
			n->color.subfrms[i].in_hsize = w->color.subfrms[i].in_hsize;
			n->color.subfrms[i].in_vsize = w->color.subfrms[i].in_vsize;
		}
		return 0;
	case MDP_COMP_TYPE_PATH:
	case MDP_COMP_TYPE_DUMMY:
		return 0;	/* no engine data */
	default:
		return -EINVAL;
	}
}

int mdp_scp8186_unpack_config(const struct img_config_8186 *w,
			      struct img_config_8195 *n,
			      mdp_scp8186_type_fn type_of, void *ctx)
{
	u32 c, i, k, ncomp = w->num_components, nsub = w->num_subfrms;
	struct img_compparam_8195 *wrot = NULL;
	bool swap_rb = false;

	if (ncomp > IMG_MAX_COMPONENTS_8186 || nsub > IMG_MAX_SUBFRAMES_8186)
		return -EINVAL;

	memset(n, 0, sizeof(*n));
	for (c = 0; c < ncomp; c++) {
		const struct img_compparam_8186 *wc = &w->components[c];
		struct img_compparam_8195 *nc = &n->components[c];
		u32 csub = wc->num_subfrms;
		int type, ret;

		if (csub > IMG_MAX_SUBFRAMES_8186)
			return -EINVAL;
		nc->type = wc->type;
		nc->id = wc->id;
		nc->input = wc->input;
		for (k = 0; k < IMG_MAX_HW_OUTPUTS; k++)
			nc->outputs[k] = wc->outputs[k];
		nc->num_outputs = wc->num_outputs;
		nc->frame.output_disable = wc->frame.flags & BIT(0);
		nc->frame.bypass = !!(wc->frame.flags & BIT(1));
		nc->frame.in_width = wc->frame.in_width;
		nc->frame.in_height = wc->frame.in_height;
		nc->frame.out_width = wc->frame.out_width;
		nc->frame.out_height = wc->frame.out_height;
		unpack_crop(&wc->frame.crop, &nc->frame.crop);
		nc->frame.in_total_width = wc->frame.in_total_width;
		nc->frame.out_total_width = wc->frame.out_total_width;
		for (i = 0; i < csub; i++) {
			const struct img_comp_subfrm_8186 *ws = &wc->subfrms[i];
			struct img_comp_subfrm_8195 *ns = &nc->subfrms[i];

			ns->tile_disable = ws->tile_disable & BIT(0);
			unpack_region(&ws->in, &ns->in);
			unpack_region(&ws->out, &ns->out);
			unpack_offset(&ws->luma, &ns->luma);
			unpack_offset(&ws->chroma, &ns->chroma);
			ns->out_vertical = ws->out_vertical;
			ns->out_horizontal = ws->out_horizontal;
		}
		nc->num_subfrms = csub;

		type = type_of(ctx, wc->type);
		if (type < 0)
			return -EINVAL;
		ret = unpack_engine(type, wc, nc, csub);
		if (ret)
			return ret;
		if (type == MDP_COMP_TYPE_RDMA)
			swap_rb = rdma_trades_r_and_b(wc->rdma.src_ctrl);
		else if (type == MDP_COMP_TYPE_WROT)
			wrot = nc;
	}
	if (swap_rb && wrot)
		wrot->wrot.control ^= WROT_CONTROL_SWAP;
	n->num_components = ncomp;
	for (i = 0; i < nsub; i++)
		memcpy(&n->ctrls[i], &w->ctrls[i], sizeof(n->ctrls[i]));
	n->num_subfrms = nsub;
	return 0;
}
