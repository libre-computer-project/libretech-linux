/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * In-kernel MDP3 frame conversion, for drivers that post-process their own
 * buffers (the stateless decoder's linear capture and AV1 film grain).
 */

#ifndef __MTK_MDP3_KAPI_H__
#define __MTK_MDP3_KAPI_H__

#include <linux/dma-buf.h>
#include <linux/err.h>
#include <linux/kconfig.h>
#include <linux/videodev2.h>

struct device;
struct mdp_dev;
struct mtk_mdp3_map;

/**
 * struct mtk_mdp3_frame - one image for mtk_mdp3_convert()
 * @fmt:	format, as returned by mtk_mdp3_try_fmt()
 * @dbuf:	one dma-buf per memory plane (@fmt.num_planes of them)
 * @map:	optional: the plane's dma-buf already mapped with
 *		mtk_mdp3_map_dmabuf(), used instead of mapping it per conversion
 * @offset:	byte offset of the plane within its dma-buf
 */
struct mtk_mdp3_frame {
	struct v4l2_pix_format_mplane fmt;
	struct dma_buf *dbuf[VIDEO_MAX_PLANES];
	struct mtk_mdp3_map *map[VIDEO_MAX_PLANES];
	u32 offset[VIDEO_MAX_PLANES];
};

/* Film-grain tables, in the order of the engine's base registers. */
enum {
	MTK_MDP3_FG_LUMA,
	MTK_MDP3_FG_CB,
	MTK_MDP3_FG_CR,
	MTK_MDP3_FG_LUT,
	MTK_MDP3_FG_TBLS,
};
#define MTK_MDP3_FG_TBL_MAX	0x4000

/**
 * struct mtk_mdp3_fg - film grain for the conversion's FG stage
 * @ctrl_0:	FG_CTRL_0 (RELAY_MODE, bit 0, clear to apply grain)
 * @pic_info:	PIC_INFO_0 (IS_420, BIT_DEPTH, ...), PIC_INFO_1 (size)
 * @pps:	PPS_0..PPS_3 (seed, overlap, multipliers, points, shift)
 * @tbl:	the luma / Cb / Cr grain templates and the scaling LUT
 * @tbl_size:	their sizes, at most MTK_MDP3_FG_TBL_MAX each
 * @trig_after:	if non-zero, written to TRIGGER (then cleared) after the
 *		table load -- for measuring the start sequence (probe only)
 *
 * Register values are raw: the field layout is the engine's (MT8395
 * register map, MDP_FG).
 */
/* Probe only: one raw FG register operation (see struct mtk_mdp3_fg.ops). */
struct mtk_mdp3_fg_op {
	u16 off;	/* register offset in the FG block */
	u16 op;		/* MTK_MDP3_FG_OP_* */
	u32 val;
	u32 mask;
} __packed;

enum {
	MTK_MDP3_FG_OP_WRITE,		/* off = val */
	MTK_MDP3_FG_OP_WRITE_MASK,	/* off = val under mask */
	MTK_MDP3_FG_OP_POLL,		/* wait until (off & mask) == val */
	MTK_MDP3_FG_OP_TBL,		/* off = table[mask] iova + val */
};

#define MTK_MDP3_FG_OPS_MAX	32
#define MTK_MDP3_FG_OPS_BEFORE	BIT(0)	/* run the ops before the sequence */
#define MTK_MDP3_FG_OPS_ONLY	BIT(1)	/* run the ops instead of it */

struct mtk_mdp3_fg {
	u32 ctrl_0;
	u32 pic_info[2];
	u32 pps[4];
	u32 trig_after;
	/* probe only: raw register operations around the standard sequence */
	u32 ops_flags;
	u32 num_ops;
	const struct mtk_mdp3_fg_op *ops;
	const void *tbl[MTK_MDP3_FG_TBLS];
	u32 tbl_size[MTK_MDP3_FG_TBLS];
};

#if IS_REACHABLE(CONFIG_VIDEO_MEDIATEK_MDP3)

/* Map a dma-buf for MDP3 once, for buffers converted repeatedly. */
struct mtk_mdp3_map *mtk_mdp3_map_dmabuf(struct mdp_dev *mdp, struct dma_buf *dbuf);
void mtk_mdp3_unmap_dmabuf(struct mtk_mdp3_map *m);

/* The SoC's MDP3, with a reference that keeps it able to run jobs. */
struct mdp_dev *mtk_mdp3_attach(struct device *consumer);
void mtk_mdp3_detach(struct mdp_dev *mdp);

/*
 * Adjust @pix the way the MDP3 m2m node would for this direction (@capture:
 * the converted output; otherwise the source). 0, or -EINVAL for a format
 * MDP3 does not take.
 */
int mtk_mdp3_try_fmt(struct mdp_dev *mdp, struct v4l2_pix_format_mplane *pix,
		     bool capture);

/*
 * Convert @src (cropped to @crop) into all of @dst and wait for it, applying
 * film grain if @fg is non-NULL. Sleeps; serialized with the MDP3 m2m node.
 * 0, or a negative error.
 */
int mtk_mdp3_convert(struct mdp_dev *mdp, const struct mtk_mdp3_frame *src,
		     const struct v4l2_rect *crop,
		     const struct mtk_mdp3_frame *dst,
		     const struct mtk_mdp3_fg *fg);

/*
 * The same without waiting: every plane of @src and @dst must be mapped
 * (struct mtk_mdp3_frame.map). 0: submitted, and @done(@priv, ret) runs
 * exactly once when the conversion completes, from a workqueue; the FG
 * tables are copied before this returns. Negative: nothing submitted and
 * @done is not called. Sleeps while the previous job is in flight, so
 * conversions complete in submission order.
 */
int mtk_mdp3_convert_async(struct mdp_dev *mdp, const struct mtk_mdp3_frame *src,
			   const struct v4l2_rect *crop,
			   const struct mtk_mdp3_frame *dst,
			   const struct mtk_mdp3_fg *fg,
			   void (*done)(void *priv, int ret), void *priv);

struct img_config;
struct img_ipi_frameparam;

/*
 * Run a program built by the SCP's DIP service. @config is the caller's buffer
 * of @config_size bytes. @config and @param stay valid
 * until @done(@priv, ret), which runs once, from a workqueue. Negative: nothing
 * was submitted and @done is not called. Sleeps while a job is in flight.
 */
int mtk_mdp3_run_config(struct mdp_dev *mdp, struct img_config *config,
			size_t config_size, struct img_ipi_frameparam *param,
			void (*done)(void *priv, int ret), void *priv);

#else

static inline struct mtk_mdp3_map *mtk_mdp3_map_dmabuf(struct mdp_dev *mdp,
							struct dma_buf *dbuf)
{
	return ERR_PTR(-ENODEV);
}

static inline void mtk_mdp3_unmap_dmabuf(struct mtk_mdp3_map *m) {}

static inline struct mdp_dev *mtk_mdp3_attach(struct device *consumer)
{
	return ERR_PTR(-ENODEV);
}

static inline void mtk_mdp3_detach(struct mdp_dev *mdp) {}

static inline int mtk_mdp3_try_fmt(struct mdp_dev *mdp,
				   struct v4l2_pix_format_mplane *pix, bool capture)
{
	return -ENODEV;
}

static inline int mtk_mdp3_convert(struct mdp_dev *mdp,
				   const struct mtk_mdp3_frame *src,
				   const struct v4l2_rect *crop,
				   const struct mtk_mdp3_frame *dst,
				   const struct mtk_mdp3_fg *fg)
{
	return -ENODEV;
}

static inline int mtk_mdp3_convert_async(struct mdp_dev *mdp,
					 const struct mtk_mdp3_frame *src,
					 const struct v4l2_rect *crop,
					 const struct mtk_mdp3_frame *dst,
					 const struct mtk_mdp3_fg *fg,
					 void (*done)(void *priv, int ret), void *priv)
{
	return -ENODEV;
}

#endif

#endif /* __MTK_MDP3_KAPI_H__ */
