/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022 MediaTek Inc.
 * Author: Ping-Hsun Wu <ping-hsun.wu@mediatek.com>
 */

#ifndef __MTK_MDP3_CMDQ_H__
#define __MTK_MDP3_CMDQ_H__

#include <linux/platform_device.h>
#include <linux/videodev2.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include "mtk-img-ipi.h"

/* Per-context WROT programmable color-correction matrix (CCM), sourced from the
 * V4L2_CID_MTK_MDP_CCM control on the m2m ctx. @en gates the ext-matrix override
 * in config_wrot_frame; when false the WROT uses its built-in CSC (production
 * byte-identical). @coef are the nine 3x3 coeffs c00..c22 as raw signed
 * fixed-point (Q12: 4096 = 1.0), masked 0x1fff before packing into
 * VIDO_MAT_RMY..BMV. @preadd/@postadd are the already-packed VIDO_MAT_PRE/POSTADD
 * words (three signed 9-bit offsets at <<0/<<10/<<20). Carried by value in the
 * cmd so config_wrot_frame is per-job (not a global module param). */
struct mdp_ccm_cfg {
	bool	en;
	s32	coef[9];
	u32	preadd;
	u32	postadd;
};

struct mtk_mdp3_fg;
struct mdp_cmdq_reuse_set;

/* Step-0 GCE dispatch bench stamp slot (mtk-mdp3-cmdq.c, mdp_step0_*). NULL in
 * every production cmd, so the shipping completion path pays one NULL test. */
struct mdp_step0_slot;

struct mdp_cmdq_param {
	struct img_config *config;
	/* Size of @config when the caller owns it; 0: it is mdp->vpu.config. */
	size_t config_size;
	struct img_ipi_frameparam *param;
	const struct v4l2_rect *composes[IMG_MAX_HW_OUTPUTS];
	/* Per-context CCM (WROT ext-matrix); NULL/!en => built-in CSC. */
	const struct mdp_ccm_cfg *ccm;
	/* Per-context RSZ coeff-table select (mt8195); -1 => driver default. */
	int rsz_table;
	/* True iff this job was computed kernel-direct (mdp_vpu_process). The RSZ
	 * coeff-table override applies only when true (never on the SCP path). */
	bool rsz_kd;
	/* Film grain for the FG stage (in-kernel jobs only); NULL => relay. */
	const struct mtk_mdp3_fg *fg;

	void (*cmdq_cb)(struct cmdq_cb_data data);
	void *cb_data;
	void *mdp_ctx;

	/* mdp_kd_pktreuse: if non-NULL and reuse is eligible, mdp_cmdq_prepare
	 * marks the built (single-pp) cmd for reuse, records the src/dst iova
	 * patch slots, and stashes the cmd pointer here for the caller to cache. */
	struct mdp_cmdq_cmd **reuse_slot;

	/* mdp_kd_pktreuse_detile: the multi-packet (mt8183 detile) counterpart of
	 * @reuse_slot. mdp_cmdq_send_detile marks every built cmd reusable -- only if
	 * EVERY address-register write of EVERY packet was classifiable -- and
	 * collects the packets here for the m2m ctx to cache. Left NULL when nothing
	 * is cacheable, which is the fail-closed default. */
	struct mdp_cmdq_reuse_set **reuse_set;

	/* Imported (VB2_MEMORY_DMABUF) SOURCE plane dma_bufs, BORROWED from the src
	 * vb2_buffer by mdp_m2m_device_run. mdp_cmdq_prepare takes a get_dma_buf()
	 * ref on each into the job's cmd, held for the whole async job, so a
	 * concurrent context cannot unmap/recycle the imported RDMA source mapping
	 * while the in-flight SVPP2 MDP_RDMA still reads the baked iova
	 * (use-after-unmap iommu-fault fix). src_dbuf_n==0 for MMAP sources
	 * (vb2-allocated, persistent mapping -- nothing to pin). */
	struct dma_buf *src_dbuf[IMG_MAX_PLANES];
	u8 src_dbuf_n;
};

/* The plane addresses a cached packet's recorded writes are relative to. */
struct mdp_patch_base {
	u32	src[IMG_MAX_PLANES];
	u32	dst[IMG_MAX_PLANES];
};

/*
 * How long mbox_flush() may wait for a GCE thread that is not in a wait, before
 * the mailbox stops it. The job is already past its own timeout, and the wait is
 * a busy one. 0 would mean no limit.
 */
#define MDP_FLUSH_US	2000

struct mdp_cmdq_cmd {
	struct work_struct auto_release_work;
	struct cmdq_pkt pkt;
	s32 *event;
	struct mdp_dev *mdp;
	/* Only valid inside mdp_handle_cmdq_callback: the CMDQ mailbox passes a
	 * cmdq_cb_data on its own stack. Use sta (copied there) afterwards. */
	struct cmdq_cb_data *data;
	int sta;
	void (*user_cmdq_cb)(struct cmdq_cb_data data);
	void *user_cb_data;
	struct mdp_comp *comps;
	/* Step-0 bench only: per-packet arch-counter/CPU stamp slot, set by
	 * mdp_step0_run_arm() and read by mdp_handle_cmdq_callback() and by
	 * mdp_step0_release_work(). NULL for every production job. */
	struct mdp_step0_slot *step0;
	/* Step-0 bench only: the bench's own release work, queued by
	 * mdp_handle_cmdq_callback() so the callback -> work hop stays measurable
	 * without mdp_auto_release_work() freeing a packet the bench still owns.
	 * The production path never queues this and uses auto_release_work. */
	struct work_struct step0_work;
	/* Step-0 bench only: the release work runs once per packet. A packet can be
	 * delivered twice -- the GCE's EOP and mbox_flush()'s re-injection of
	 * rx_callback for a busy packet both reach mdp_handle_cmdq_callback() -- and
	 * since the work now frees the packet (mdp_comp_clocks_off, cmdq_pkt_destroy,
	 * kfree), the second delivery must be a no-op rather than a second free. The
	 * production path never reads this. */
	bool step0_released;
	void *mdp_ctx;
	/* Per-job CCM snapshot (copied from mdp_cmdq_param.ccm at prepare time, so
	 * config_wrot_frame can program the WROT ext-matrix per-context). */
	struct mdp_ccm_cfg ccm;
	/* Per-job RSZ coeff-table snapshot (copied from mdp_cmdq_param.rsz_table at
	 * prepare time, so config_rsz_frame can override the table per-context).
	 * -1 => driver default. */
	int rsz_table;
	/* KERNEL-DIRECT gate for the RSZ table override (see mdp_cmdq_param.rsz_kd). */
	bool rsz_kd;
	/* mdp_cmdq_param.fg, valid until the job completes (the caller waits) */
	const struct mtk_mdp3_fg *fg;
	/* the RDMA clip width of the subframe being configured (mdp_path_config_subfrm) */
	u32 rdma_tile_w;
	u8 num_comps;
	u8 pp_idx;

	/* Packet-reuse fast-path (mdp_kd_pktreuse). When @reuse is set the
	 * completion callback keeps this cmd (pkt + comps) alive instead of
	 * destroying it, so a subsequent same-geometry device_run can patch only
	 * the src/dst plane iovas in place and re-submit, skipping the img_config
	 * compute + the whole GCE-packet rebuild. */
	bool reuse;
	/* Address-register writes found in this packet, recorded by
	 * mdp_cmdq_record_patch() at build time: byte offset of the instruction's
	 * value word in pkt.va_base, tagged with the buffer it points into. Dynamic
	 * (a 14-subframe detile chunk has ~12 of them, and the old fixed 8-slot table
	 * silently truncated -- which is what corrupted frames 2..N of the first
	 * multi-chunk reuse experiment). kvfree()'d at every cmd-destroy site. */
	struct mdp_pkt_patch *patch;
	u32 patch_n;
	struct mdp_patch_base base;	/* plane iovas baked in the packet right now */

	/* OWNED get_dma_buf() refs on the imported SOURCE plane dma_bufs, pinning
	 * the imported RDMA source mapping for the whole async job (SVPP2
	 * use-after-unmap iommu-fault fix). Acquired in mdp_cmdq_prepare (before the
	 * packet goes live on the GCE, so no completion race); dropped exactly once
	 * per cmd at every cmd-destroy site via mdp_cmd_put_src_dbufs(). Never held
	 * by a reuse-cached cmd -- the pin is gated on the non-cacheable full-build
	 * path (a cached cmd outlives one job and its source changes each reuse). */
	struct dma_buf *src_dbuf[IMG_MAX_PLANES];
	u8 src_dbuf_n;
	void *twod_hw;
};

/* One patchable address write inside a cached GCE packet. */
#define MDP_PATCH_SRC	0	/* RDMA source plane base/end */
#define MDP_PATCH_DST	1	/* WROT / WDMA destination plane base */

struct mdp_pkt_patch {
	u32	off;		/* byte offset of the value word in pkt.va_base */
	u8	tag;		/* MDP_PATCH_SRC / MDP_PATCH_DST */
	u8	plane;		/* the plane it moves with; 0 for a contiguous buffer */
};

/* A whole multi-packet (detile) job cached for reuse: the packets in submit
 * order, plus what the build was keyed on so a stale cache can be refused. */
struct mdp_cmdq_reuse_set {
	struct mdp_cmdq_cmd	**cmds;
	u32			npkts;
	u32			nchunks;
	u32			chunks_per_pkt;	/* mdp_kd_chunks_per_pkt at build */
	/* true once the patched packets have been proven byte-identical to a
	 * freshly rebuilt packet list (mdp_kd_pktreuse_verify). */
	bool			verified;
	/* The bytes the CACHING job itself built, one copy per packet, taken before
	 * any patch was applied. The honest verification compares a patched packet
	 * against golden + this submission's expected deltas, so a mismatch says the
	 * PATCH is wrong; comparing two builds instead conflates "wrong patch" with
	 * "the second build took another branch" (which is what the first board round
	 * hit: 130 identical -EBADMSG lines and 0 refuse lines). */
	void			**golden;
	size_t			*gsz;
	/* false for a scratch (never submitted) list: its packets still hold the
	 * mtk_mutex_prepare() taken at build and must be dropped with
	 * mdp_detile_destroy_cmd(), not mdp_cmdq_reuse_free(). */
	bool			live;
};

extern bool mdp_kd_pktreuse;
extern bool mdp_kd_pktreuse_detile;
extern bool mdp_kd_pktreuse_verify;

struct dma_buf;
struct mdp_dev;
struct mdp_vpu_dev;
struct img_image_buffer;
struct img_ipi_frameparam;

/* True if each plane of the buffer starts where the one before it ends. */
bool mdp_buffer_planes_contig(const struct img_image_buffer *b);

/* Per-job GCE (cmdq) watchdog delayed-work handler (see mdp_dev.timeout_work).
 * On a wedged packet it mbox_flush()es the stuck GCE thread so the normal
 * completion path self-recovers and close() unblocks. */
void mdp_gce_timeout_work(struct work_struct *work);

int mdp_cmdq_send(struct mdp_dev *mdp, struct mdp_cmdq_param *param);
/* Packet-reuse fast-path: patch the src/dst iovas of a previously-built cmd and
 * re-submit it, skipping mdp_vpu_process + the packet rebuild. */
int mdp_cmdq_reuse(struct mdp_dev *mdp, struct mdp_cmdq_cmd *cmd,
		   struct img_ipi_frameparam *fp);
/* Free a cmd cached for reuse (invalidate on geometry change / streamoff). */
void mdp_cmdq_reuse_free(struct mdp_cmdq_cmd *cmd);
/* Async multi-job submit for the mt8183 kernel-direct detile: nchunks packets,
 * one GCE-chained batch, one pm ref, one job_count, buf_done on the last. */
int mdp_cmdq_send_detile(struct mdp_dev *mdp, struct mdp_cmdq_param *param,
			 u32 nchunks,
			 void (*recompute_chunk)(struct mdp_vpu_dev *vpu,
						 struct img_ipi_frameparam *p,
						 u32 chunk_idx));
/* Multi-packet (detile) reuse: patch the plane iovas of every cached packet of a
 * same-geometry job and re-submit the whole list to the single GCE thread,
 * skipping mdp_vpu_process + all nchunks packet builds. @recompute_chunk is
 * needed only to build the verification arm (mdp_kd_pktreuse_verify). Returns 0
 * on submit; on error the caller must drop the cache (mdp_cmdq_reuse_set_free()),
 * which waits out any packet already live on the GCE. */
int mdp_cmdq_reuse_detile(struct mdp_dev *mdp, struct mdp_cmdq_reuse_set *set,
			  struct mdp_cmdq_param *param,
			  void (*recompute_chunk)(struct mdp_vpu_dev *vpu,
						  struct img_ipi_frameparam *p,
						  u32 chunk_idx));
/* Free a cached (or scratch) multi-packet reuse list and its packets. */
void mdp_cmdq_reuse_set_free(struct mdp_dev *mdp, struct mdp_cmdq_reuse_set *set);

/* Cancel the default-off step-0 GCE dispatch bench's run (mtk-mdp3-cmdq.c). Called
 * from mdp_remove() before anything it reads can go away: the run lives on a
 * workqueue and takes no module reference of its own, so an rmmod during an arm
 * would otherwise free the module's text from under a running worker. Harmless on
 * a never-kicked module -- cancel_work_sync() on an unqueued work item returns. */
void mdp_cmdq_step0_shutdown(void);

#endif  /* __MTK_MDP3_CMDQ_H__ */
