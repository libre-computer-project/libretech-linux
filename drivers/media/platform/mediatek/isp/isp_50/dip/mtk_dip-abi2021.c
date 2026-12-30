// SPDX-License-Identifier: GPL-2.0-only
/* Conversion to and from the 2021 SCP message layout, see mtk_dip-abi2021.h */

#include <dt-bindings/gce/mt8183-gce.h>
#include <linux/build_bug.h>
#include <linux/slab.h>
#include <linux/string.h>
#include "mtk_dip-abi2021.h"

#define NSUB	IMG_MAX_SUBFRAMES_8183

/* Component ids the image uses for the blocks that carry data of their own */
enum {
	ABI2021_COMP_WPEI = 0,
	ABI2021_COMP_WPEI2 = 2,
	ABI2021_COMP_IMGI = 4,
	ABI2021_COMP_RDMA0 = 11,
	ABI2021_COMP_RSZ0 = 14,
	ABI2021_COMP_RSZ1 = 15,
	ABI2021_COMP_WROT0 = 20,
	ABI2021_COMP_WDMA = 21,
};

struct abi2021_output {
	struct img_output o;
	u64 pqid;
} __packed;

struct abi2021_frame {
	u32 index;
	u32 frame_no;
	struct img_timeval timestamp;
	u32 type;
	u32 state;
	u32 num_inputs;
	u32 num_outputs;
	u64 drv_data;
	struct img_input inputs[IMG_MAX_HW_INPUTS];
	struct abi2021_output outputs[IMG_MAX_HW_OUTPUTS];
	struct tuning_addr tuning_data;
	struct img_addr subfrm_data;
	struct img_sw_addr config_data;
	struct img_sw_addr self_data;
	u32 frame_change;
} __packed;

struct abi2021_comp_frame {
	u32 output_disable;
	u32 bypass;
	u32 in_width;
	u32 in_height;
	u32 out_width;
	u32 out_height;
	struct img_crop crop;
	u32 in_total_width;
	u32 out_total_width;
} __packed;

struct abi2021_region {
	s32 left;
	s32 right;
	s32 top;
	s32 bottom;
} __packed;

struct abi2021_offset {
	s32 left;
	s32 top;
	u32 left_subpix;
	u32 top_subpix;
} __packed;

struct abi2021_comp_subfrm {
	u32 tile_disable;
	struct abi2021_region in;
	struct abi2021_region out;
	struct abi2021_offset luma;
	struct abi2021_offset chroma;
	s32 out_vertical;
	s32 out_horizontal;
} __packed;

struct abi2021_rdma {
	u32 src_ctrl;
	u32 comp_ctrl;
	u32 control;
	u32 iova[IMG_MAX_PLANES];
	u32 iova_end[IMG_MAX_PLANES];
	u32 mf_bkgd;
	u32 mf_bkgd_in_pxl;
	u32 sf_bkgd;
	u32 ufo_dec_y;
	u32 ufo_dec_c;
	u32 transform;
	u32 dmabuf[10];
	struct {
		u32 offset[IMG_MAX_PLANES];
		u32 offset_0_p;
		u32 src;
		u32 clip;
		u32 clip_ofst;
		u32 in_tile_xleft;
		u32 in_tile_ytop;
	} __packed subfrms[NSUB];
} __packed;

struct abi2021_rsz {
	u32 coeff_step_x;
	u32 coeff_step_y;
	u32 control1;
	u32 control2;
	u32 mt8195[11];
	struct {
		u32 control2;
		u32 src;
		u32 clip;
		u32 mt8195[9];
	} __packed subfrms[NSUB];
} __packed;

struct abi2021_wrot {
	u32 iova[IMG_MAX_PLANES];
	u32 control;
	u32 stride[IMG_MAX_PLANES];
	u32 mat_ctrl;
	u32 fifo_test;
	u32 filter;
	u32 mt8195[8];
	struct mdp_wrot_subfrm_8183 subfrms[NSUB];
} __packed;

struct abi2021_comp {
	u32 type;
	u32 id;
	u32 input;
	u32 outputs[IMG_MAX_HW_OUTPUTS];
	u32 num_outputs;
	struct abi2021_comp_frame frame;
	struct abi2021_comp_subfrm subfrms[NSUB];
	u32 num_subfrms;
	union {
		struct abi2021_rdma rdma;
		struct abi2021_rsz rsz;
		struct abi2021_wrot wrot;
		struct mdp_wdma_data_8183 wdma;
		struct isp_data_8183 isp;
	};
} __packed;

struct abi2021_config {
	struct abi2021_comp components[IMG_MAX_COMPONENTS];
	u32 num_components;
	struct img_mmsys_ctrl ctrls[NSUB];
	u32 num_subfrms;
} __packed;

/* Offsets the image's own code uses */
static_assert(sizeof(struct abi2021_frame) == DIP_ABI2021_FRAME_SZ);
static_assert(offsetof(struct abi2021_frame, tuning_data) == 636);
static_assert(offsetof(struct abi2021_frame, subfrm_data) == 652);
static_assert(offsetof(struct abi2021_frame, config_data) == 668);
static_assert(sizeof(struct abi2021_comp) == 1896);
static_assert(offsetof(struct abi2021_config, num_components) == 37920);
static_assert(sizeof(struct abi2021_config) == DIP_ABI2021_CONFIG_SZ);

#define FRAME_HEAD	offsetof(struct img_ipi_frameparam, outputs)
static_assert(offsetof(struct abi2021_frame, outputs) == FRAME_HEAD);

void mtk_dip_abi2021_put_frame(void *dst, const struct img_ipi_frameparam *src)
{
	struct abi2021_frame *d = dst;
	int i;

	memset(d, 0, sizeof(*d));
	memcpy(d, src, FRAME_HEAD);
	for (i = 0; i < IMG_MAX_HW_OUTPUTS; i++)
		d->outputs[i].o = src->outputs[i];
	d->tuning_data = src->tuning_data;
	d->subfrm_data = src->subfrm_data;
	d->config_data = src->config_data;
	d->self_data = src->self_data;
}

void mtk_dip_abi2021_get_frame(struct img_ipi_frameparam *dst, const void *src)
{
	const struct abi2021_frame *s = src;
	int i;

	memcpy(dst, s, FRAME_HEAD);
	for (i = 0; i < IMG_MAX_HW_OUTPUTS; i++)
		dst->outputs[i] = s->outputs[i].o;
	dst->tuning_data = s->tuning_data;
	dst->subfrm_data = s->subfrm_data;
	dst->config_data = s->config_data;
	dst->self_data = s->self_data;
}

static void convert_region(struct img_region *d, const struct abi2021_region *s)
{
	d->left = s->left;
	d->right = s->right;
	d->top = s->top;
	d->bottom = s->bottom;
}

static void convert_offset(struct img_offset *d, const struct abi2021_offset *s)
{
	d->left = s->left;
	d->top = s->top;
	d->left_subpix = s->left_subpix;
	d->top_subpix = s->top_subpix;
}

static void convert_rdma(struct mdp_rdma_data_8183 *d, const struct abi2021_rdma *s)
{
	int i, p;

	d->src_ctrl = s->src_ctrl;
	d->control = s->control;
	for (p = 0; p < IMG_MAX_PLANES; p++) {
		d->iova[p] = s->iova[p];
		d->iova_end[p] = s->iova_end[p];
	}
	d->mf_bkgd = s->mf_bkgd;
	d->mf_bkgd_in_pxl = s->mf_bkgd_in_pxl;
	d->sf_bkgd = s->sf_bkgd;
	d->ufo_dec_y = s->ufo_dec_y;
	d->ufo_dec_c = s->ufo_dec_c;
	d->transform = s->transform;
	for (i = 0; i < NSUB; i++) {
		for (p = 0; p < IMG_MAX_PLANES; p++)
			d->subfrms[i].offset[p] = s->subfrms[i].offset[p];
		d->subfrms[i].offset_0_p = s->subfrms[i].offset_0_p;
		d->subfrms[i].src = s->subfrms[i].src;
		d->subfrms[i].clip = s->subfrms[i].clip;
		d->subfrms[i].clip_ofst = s->subfrms[i].clip_ofst;
	}
}

static void convert_rsz(struct mdp_rsz_data_8183 *d, const struct abi2021_rsz *s)
{
	int i;

	d->coeff_step_x = s->coeff_step_x;
	d->coeff_step_y = s->coeff_step_y;
	d->control1 = s->control1;
	d->control2 = s->control2;
	for (i = 0; i < NSUB; i++) {
		d->subfrms[i].control2 = s->subfrms[i].control2;
		d->subfrms[i].src = s->subfrms[i].src;
		d->subfrms[i].clip = s->subfrms[i].clip;
	}
}

static void convert_wrot(struct mdp_wrot_data_8183 *d, const struct abi2021_wrot *s)
{
	int p;

	for (p = 0; p < IMG_MAX_PLANES; p++) {
		d->iova[p] = s->iova[p];
		d->stride[p] = s->stride[p];
	}
	d->control = s->control;
	d->mat_ctrl = s->mat_ctrl;
	d->fifo_test = s->fifo_test;
	d->filter = s->filter;
	memcpy(d->subfrms, s->subfrms, sizeof(d->subfrms));
}

static void convert_comp(struct img_compparam_8183 *d, const struct abi2021_comp *s)
{
	int i;

	d->type = s->type;
	d->id = s->id;
	d->input = s->input;
	for (i = 0; i < IMG_MAX_HW_OUTPUTS; i++)
		d->outputs[i] = s->outputs[i];
	d->num_outputs = s->num_outputs;
	d->frame.output_disable = !!s->frame.output_disable;
	d->frame.bypass = !!s->frame.bypass;
	d->frame.in_width = s->frame.in_width;
	d->frame.in_height = s->frame.in_height;
	d->frame.out_width = s->frame.out_width;
	d->frame.out_height = s->frame.out_height;
	d->frame.crop = s->frame.crop;
	d->frame.in_total_width = s->frame.in_total_width;
	d->frame.out_total_width = s->frame.out_total_width;
	for (i = 0; i < NSUB; i++) {
		d->subfrms[i].tile_disable = !!s->subfrms[i].tile_disable;
		convert_region(&d->subfrms[i].in, &s->subfrms[i].in);
		convert_region(&d->subfrms[i].out, &s->subfrms[i].out);
		convert_offset(&d->subfrms[i].luma, &s->subfrms[i].luma);
		convert_offset(&d->subfrms[i].chroma, &s->subfrms[i].chroma);
		d->subfrms[i].out_vertical = s->subfrms[i].out_vertical;
		d->subfrms[i].out_horizontal = s->subfrms[i].out_horizontal;
	}
	d->num_subfrms = s->num_subfrms;

	switch (s->type) {
	case ABI2021_COMP_RDMA0:
		convert_rdma(&d->rdma, &s->rdma);
		break;
	case ABI2021_COMP_RSZ0:
	case ABI2021_COMP_RSZ1:
		convert_rsz(&d->rsz, &s->rsz);
		break;
	case ABI2021_COMP_WROT0:
		convert_wrot(&d->wrot, &s->wrot);
		break;
	case ABI2021_COMP_WDMA:
		d->wdma = s->wdma;
		break;
	case ABI2021_COMP_WPEI:
	case ABI2021_COMP_WPEI2:
	case ABI2021_COMP_IMGI:
		d->isp = s->isp;
		break;
	}
}

/* Rewrite the config the image left in @buf to the layout MDP3 reads. */
int mtk_dip_abi2021_convert_config(void *buf)
{
	struct img_config_8183 *d = buf;
	struct abi2021_config *s;
	int i, j, ret = 0;

	BUILD_BUG_ON(sizeof(*d) > sizeof(*s));

	s = kvmemdup(buf, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	if (!s->num_components || s->num_components > IMG_MAX_COMPONENTS ||
	    !s->num_subfrms || s->num_subfrms > NSUB) {
		ret = -EINVAL;
		goto out;
	}

	memset(d, 0, sizeof(*d));
	for (i = 0; i < s->num_components; i++)
		convert_comp(&d->components[i], &s->components[i]);
	d->num_components = s->num_components;
	for (i = 0; i < s->num_subfrms; i++) {
		d->ctrls[i] = s->ctrls[i];
		/* The image leaves 0 here; all its routing registers are in MMSYS */
		for (j = 0; j < ARRAY_SIZE(d->ctrls[i].sets); j++)
			d->ctrls[i].sets[j].subsys_id = SUBSYS_1400XXXX;
	}
	d->num_subfrms = s->num_subfrms;
out:
	kvfree(s);
	return ret;
}
