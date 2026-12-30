// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022 MediaTek Inc.
 * Author: Ping-Hsun Wu <ping-hsun.wu@mediatek.com>
 */

#include <linux/debugfs.h>
#include <linux/dma-buf.h>
#include <linux/fs.h>
#include <linux/mutex.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mailbox_controller.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include "mtk-mdp3-cfg.h"
#include "mtk-mdp3-cmdq.h"
#include "mtk-mdp3-comp.h"
#include "mtk-mdp3-core.h"
#include "mtk-mdp3-m2m.h"
#include "mtk-img-ipi.h"
#include "mdp_reg_rsz.h"
#include "mdp_reg_rdma.h"
#include "mdp_reg_wrot.h"
#include "mdp_reg_wdma.h"

#include <linux/mailbox_client.h>
#include <linux/hardirq.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/slab.h>
#if IS_ENABLED(CONFIG_ARM_ARCH_TIMER)
/* Two readers, and the reason for each: arch_timer_read_counter() is the patched
 * arch-counter reader, an exported function pointer declared in
 * include/clocksource/arm_arch_timer.h:90 under CONFIG_ARM_ARCH_TIMER -- the bare
 * arch_counter_get_cntpct() is static inside drivers/clocksource/arm_arch_timer.c
 * (:107) and is NOT reachable from a module. For the scale, arch_timer_get_rate()
 * (:885) is the natural call but is not among the three symbols that file exports
 * (:138 arch_timer_read_counter, :311 timer_unstable_counter_workaround, :1276
 * kvm_arch_ptp_get_crosststamp), so the rate comes from the arch header's static
 * inline over CNTFRQ_EL0 instead, which needs no export. */
#include <clocksource/arm_arch_timer.h>
#include <asm/arch_timer.h>
#endif

#define MDP_PATH_MAX_COMPS	IMG_MAX_COMPONENTS

/*
 * Per-job GCE (cmdq) watchdog bound. Every MDP m2m op finishes in <10 ms; 500 ms
 * is a deliberately generous ceiling so it never trips a healthy job, only a
 * genuinely wedged one (a SOF/EOF GCE event that never arrives). On expiry the
 * watchdog WARM_RESETs the stuck GCE thread so the job self-recovers instead of
 * D-state-blocking close() forever.
 */
#define MDP_GCE_TIMEOUT_MS	500

/* Diag override for the per-job GCE watchdog bound (ms). 0 = use MDP_GCE_TIMEOUT_MS.
 * Bump this (e.g. 30000) to HOLD a wedged kernel-direct MDP job's GCE thread parked
 * at its WFE long enough to probe the stuck engine state over /dev/mem before the
 * watchdog WARM_RESETs the thread. Reset to 0/500 after probing. */
static int mdp_kd_gce_timeout_ms;
module_param(mdp_kd_gce_timeout_ms, int, 0644);
MODULE_PARM_DESC(mdp_kd_gce_timeout_ms,
		 "override per-job GCE watchdog bound in ms to hold a wedged job (0=default 500)");

/* kernel-direct GCE-exec debug gate (defined in mtk-mdp3-vpu.c) */
bool mdp_kd_debug_on(void);
bool mdp_kd_debug_raw(void);	/* un-ratelimited knob read */

/* ----------------------------------------------------------------------
 * Step-0 GCE dispatch bench -- see mdp_step0_run_arm() below for what it
 * measures and how it is gated. The slot it stamps is declared here because the
 * completion path dereferences it; every production cmd has step0 == NULL.
 * ----------------------------------------------------------------------
 */
struct mdp_step0_slot {
	u64	t_send;		/* arch counter at the instant of mbox_send_message */
	u64	t_cb;		/* arch counter inside the mailbox rx_callback */
	u64	t_work;		/* arch counter when the release work started */
	u32	cb_cpu;
	u32	work_cpu;
	bool	got_cb;
	bool	got_work;
	bool	cb_in_irq;	/* did the completion path run in hard IRQ? */
	int	sta;
};

static inline u64 mdp_step0_now(void)
{
#if IS_ENABLED(CONFIG_ARM_ARCH_TIMER)
	return arch_timer_read_counter();
#else
	/* A non-ARM (COMPILE_TEST) build has no arch counter here; ns instead of
	 * ticks, and mdp_step0_cntfrq() says so by returning 1e9. */
	return ktime_get();
#endif
}

static u64 mdp_step0_cntfrq(void)
{
#if IS_ENABLED(CONFIG_ARM_ARCH_TIMER)
	return arch_timer_get_cntfrq();
#else
	return 1000000000ULL;
#endif
}

/* ticks -> ns; the bench's deltas are microseconds, so the multiply cannot
 * overflow a u64 (it would need ~18 s of counter ticks at 1 GHz). */
static u64 mdp_step0_ns(u64 ticks)
{
	u64 frq = mdp_step0_cntfrq();

	if (!frq || ticks > U64_MAX / 1000000000ULL)
		return 0;
	return div_u64(ticks * 1000000000ULL, frq);
}

/*
 * MDPKD-CFGHEX snapshot: lossless byte-image of the last mdp_path_config
 * img_config_8195 (MT8195), captured under mdp_kd_debug. Exposed read-only via
 * debugfs (mtk-mdp3/cfg8195_snapshot) so userspace reads the EXACT ~62 KB struct
 * image with no printk-ring loss, for a byte-for-byte SCP-vs-kernel-direct diff.
 * Sized to the full struct (no #include of mdp_sm headers needed for the size --
 * IMG cfg union is the largest; 64 KB is a safe ceiling, asserted at fill time).
 */
#define MDP_CFGHEX_MAX 65536
/*
 * cfg8195_snapshot = the LEGACY last-configured-pipe buffer (backward compat:
 * a single-pipe job or the last half of a dual job). For a >1920 DUAL_BITBLT job
 * mdp_path_config fires once PER PIXEL-PIPE and both fires overwrite this one
 * buffer, so only ONE pipe survived -- which blocked the dual-pipe xform/rotate
 * RE (the pp0 config was clobbered by pp1). The per-pipe buffers below keep BOTH
 * pp0 and pp1 (indexed by cmd->pp_idx), exposed as cfg8195_snapshot_pp0 / _pp1,
 * so a >1920 SCP oracle capture (mdp_kernel_direct=0) yields a byte-accurate
 * config for EACH half. All three are debug-only (mdp_kd_debug).
 */
static u8 mdp_cfghex_snap[MDP_CFGHEX_MAX];		/* legacy: last pipe */
static size_t mdp_cfghex_len;
static u32 mdp_cfghex_seq;
#define MDP_CFGHEX_PP 2
static u8 mdp_cfghex_snap_pp[MDP_CFGHEX_PP][MDP_CFGHEX_MAX];	/* per-pipe */
static size_t mdp_cfghex_len_pp[MDP_CFGHEX_PP];
static u32 mdp_cfghex_seq_pp[MDP_CFGHEX_PP];
/*
 * MUST be a mutex, not a spinlock: the read path calls simple_read_from_buffer
 * -> copy_to_user, which may fault/sleep and is ILLEGAL under a spinlock (it
 * EFAULTs -- "Bad address" -- with preemption disabled). Both the writer
 * (mdp_path_config) and the reader run in process context, so a mutex is safe.
 */
static DEFINE_MUTEX(mdp_cfghex_lock);
static struct dentry *mdp_cfghex_dir;

/* debugfs slot descriptor (i_private): which snapshot buffer this file reads. */
struct mdp_cfghex_slot {
	const u8 *buf;
	const size_t *len;
};
static const struct mdp_cfghex_slot mdp_cfghex_slot_legacy = {
	mdp_cfghex_snap, &mdp_cfghex_len };
static const struct mdp_cfghex_slot mdp_cfghex_slot_pp0 = {
	mdp_cfghex_snap_pp[0], &mdp_cfghex_len_pp[0] };
static const struct mdp_cfghex_slot mdp_cfghex_slot_pp1 = {
	mdp_cfghex_snap_pp[1], &mdp_cfghex_len_pp[1] };
/* The img_ipi_frameparam of the last snapshotted config (same lock, same gate). */
static u8 mdp_param_snap[sizeof(struct img_ipi_frameparam)];
static size_t mdp_param_len;
static const struct mdp_cfghex_slot mdp_cfghex_slot_param = {
	mdp_param_snap, &mdp_param_len };

static ssize_t mdp_cfghex_read(struct file *f, char __user *buf, size_t len,
			       loff_t *ppos)
{
	const struct mdp_cfghex_slot *slot = file_inode(f)->i_private;
	ssize_t ret;

	if (!slot)
		slot = &mdp_cfghex_slot_legacy;
	mutex_lock(&mdp_cfghex_lock);
	ret = simple_read_from_buffer(buf, len, ppos, slot->buf, *slot->len);
	mutex_unlock(&mdp_cfghex_lock);
	return ret;
}

static const struct file_operations mdp_cfghex_fops = {
	.owner = THIS_MODULE,
	.read = mdp_cfghex_read,
	.llseek = default_llseek,
};

/*
 * Lazily create the debugfs tree on the first CFGHEX fire. The mtk_mdp3
 * platform driver owns the real module_init/exit (so an independent
 * late_initcall would never run in a modular build), hence one-time lazy
 * creation under the snapshot lock. Not torn down on module unload -- this is a
 * WIP-DIAG; the dir persists until reboot, fine since the module is not reloaded
 * mid-session.
 */
static void mdp_cfghex_debugfs_ensure(void)
{
	if (mdp_cfghex_dir)
		return;
	mdp_cfghex_dir = debugfs_create_dir("mtk-mdp3", NULL);
	debugfs_create_file("cfg8195_snapshot", 0444, mdp_cfghex_dir,
			    (void *)&mdp_cfghex_slot_legacy, &mdp_cfghex_fops);
	debugfs_create_u32("cfg8195_seq", 0444, mdp_cfghex_dir, &mdp_cfghex_seq);
	/* Per-pixel-pipe snapshots (both survive a >1920 DUAL_BITBLT job). */
	debugfs_create_file("cfg8195_snapshot_pp0", 0444, mdp_cfghex_dir,
			    (void *)&mdp_cfghex_slot_pp0, &mdp_cfghex_fops);
	debugfs_create_file("cfg8195_snapshot_pp1", 0444, mdp_cfghex_dir,
			    (void *)&mdp_cfghex_slot_pp1, &mdp_cfghex_fops);
	debugfs_create_u32("cfg8195_seq_pp0", 0444, mdp_cfghex_dir,
			   &mdp_cfghex_seq_pp[0]);
	debugfs_create_u32("cfg8195_seq_pp1", 0444, mdp_cfghex_dir,
			   &mdp_cfghex_seq_pp[1]);
	debugfs_create_file("frameparam_snapshot", 0444, mdp_cfghex_dir,
			    (void *)&mdp_cfghex_slot_param, &mdp_cfghex_fops);
}

struct mdp_path {
	struct mdp_dev		*mdp_dev;
	struct mdp_comp_ctx	comps[MDP_PATH_MAX_COMPS];
	u32			num_comps;
	const struct img_config	*config;
	const struct img_ipi_frameparam *param;
	const struct v4l2_rect	*composes[IMG_MAX_HW_OUTPUTS];
	struct v4l2_rect	bounds[IMG_MAX_HW_OUTPUTS];
};

#define has_op(ctx, op) \
	((ctx)->comp->ops && (ctx)->comp->ops->op)
 #define call_op(ctx, op, ...) \
	(has_op(ctx, op) ? (ctx)->comp->ops->op(ctx, ##__VA_ARGS__) : 0)

static bool is_output_disabled(int p_id, const struct img_compparam *param, u32 count)
{
	u32 num = 0;
	bool dis_output = false;
	bool dis_tile = false;

	if (CFG_CHECK(MT8183, p_id)) {
		num = CFG_COMP(MT8183, param, num_subfrms);
		dis_output = CFG_COMP(MT8183, param, frame.output_disable);
		dis_tile = CFG_COMP(MT8183, param, frame.output_disable);
	} else if (CFG_CHECK(MT8195, p_id)) {
		num = CFG_COMP(MT8195, param, num_subfrms);
		dis_output = CFG_COMP(MT8195, param, frame.output_disable);
		dis_tile = CFG_COMP(MT8195, param, frame.output_disable);
	}

	return (count < num) ? (dis_output || dis_tile) : true;
}

static struct mtk_mutex *__get_mutex(const struct mdp_dev *mdp_dev,
				     const struct mdp_pipe_info *p)
{
	return mdp_dev->mm_subsys[p->sub_id].mdp_mutex[p->mutex_id];
}

static u8 __get_pp_num(enum mdp_stream_type type)
{
	switch (type) {
	case MDP_STREAM_TYPE_DUAL_BITBLT:
		return MDP_PP_USED_2;
	default:
		return MDP_PP_USED_1;
	}
}

static enum mdp_pipe_id __get_pipe(const struct mdp_dev *mdp_dev,
				   enum mtk_mdp_comp_id id)
{
	enum mdp_pipe_id pipe_id;

	switch (id) {
	case MDP_COMP_RDMA0:
		pipe_id = MDP_PIPE_RDMA0;
		break;
	case MDP_COMP_ISP_IMGI:
		pipe_id = MDP_PIPE_IMGI;
		break;
	case MDP_COMP_WPEI:
		pipe_id = MDP_PIPE_WPEI;
		break;
	case MDP_COMP_WPEI2:
		pipe_id = MDP_PIPE_WPEI2;
		break;
	case MDP_COMP_RDMA1:
		pipe_id = MDP_PIPE_RDMA1;
		break;
	case MDP_COMP_RDMA2:
		pipe_id = MDP_PIPE_RDMA2;
		break;
	case MDP_COMP_RDMA3:
		pipe_id = MDP_PIPE_RDMA3;
		break;
	default:
		/* Avoid exceptions when operating MUTEX */
		pipe_id = MDP_PIPE_RDMA0;
		dev_err(&mdp_dev->pdev->dev, "Unknown pipeline id %d", id);
		break;
	}

	return pipe_id;
}

static struct img_config *__get_config_offset(struct mdp_dev *mdp,
					      struct mdp_cmdq_param *param,
					      u8 pp_idx)
{
	const int p_id = mdp->mdp_data->mdp_plat_id;
	struct device *dev = &mdp->pdev->dev;
	void *cfg_c, *cfg_n;
	void *base = param->config_size ? param->config : mdp->vpu.config;
	long bound = param->config_size ?: mdp->vpu.config_size;
	long end;

	if (pp_idx >= mdp->mdp_data->pp_used)
		goto err_param;

	if (CFG_CHECK(MT8183, p_id)) {
		cfg_c = CFG_OFST(MT8183, param->config, pp_idx);
		cfg_n = CFG_OFST(MT8183, param->config, pp_idx + 1);
	} else if (CFG_CHECK(MT8195, p_id)) {
		cfg_c = CFG_OFST(MT8195, param->config, pp_idx);
		cfg_n = CFG_OFST(MT8195, param->config, pp_idx + 1);
	} else {
		goto err_param;
	}

	end = (long)cfg_n - (long)base;
	if (end > bound) {
		dev_err(dev, "config end %ld OOB %ld\n", end, bound);
		cfg_c = ERR_PTR(-EFAULT);
	}

	return (struct img_config *)cfg_c;

err_param:
	cfg_c = ERR_PTR(-EINVAL);
	return (struct img_config *)cfg_c;
}

static int mdp_path_subfrm_require(const struct mdp_path *path,
				   struct mdp_cmdq_cmd *cmd,
				   struct mdp_pipe_info *p, u32 count)
{
	const int p_id = path->mdp_dev->mdp_data->mdp_plat_id;
	const struct mdp_comp_ctx *ctx;
	const struct mtk_mdp_driver_data *data = path->mdp_dev->mdp_data;
	struct mtk_mutex *mutex;
	int id, index;
	u32 num_comp = 0;

	if (CFG_CHECK(MT8183, p_id))
		num_comp = CFG_GET(MT8183, path->config, num_components);
	else if (CFG_CHECK(MT8195, p_id))
		num_comp = CFG_GET(MT8195, path->config, num_components);

	/* Decide which mutex to use based on the current pipeline */
	index = __get_pipe(path->mdp_dev, path->comps[0].comp->public_id);
	memcpy(p, &data->pipe_info[index], sizeof(struct mdp_pipe_info));
	mutex = __get_mutex(path->mdp_dev, p);

	/* Set mutex mod */
	for (index = 0; index < num_comp; index++) {
		s32 inner_id = MDP_COMP_NONE;
		const u32 *mutex_idx;
		const struct mdp_comp_blend *b;

		if (CFG_CHECK(MT8183, p_id))
			inner_id = CFG_GET(MT8183, path->config, components[index].type);
		else if (CFG_CHECK(MT8195, p_id))
			inner_id = CFG_GET(MT8195, path->config, components[index].type);

		if (mdp_cfg_comp_is_dummy(path->mdp_dev, inner_id))
			continue;

		ctx = &path->comps[index];
		if (is_output_disabled(p_id, ctx->param, count))
			continue;

		mutex_idx = data->mdp_mutex_table_idx;
		id = ctx->comp->public_id;
		mtk_mutex_write_mod(mutex, mutex_idx[id], false);

		b = &data->comp_data[id].blend;
		if (b && b->aid_mod)
			mtk_mutex_write_mod(mutex, mutex_idx[b->b_id], false);
	}

	mtk_mutex_write_sof(mutex, MUTEX_SOF_IDX_SINGLE_MODE);

	return 0;
}

static int mdp_path_subfrm_run(const struct mdp_path *path,
			       struct mdp_cmdq_cmd *cmd,
			       struct mdp_pipe_info *p, u32 count)
{
	const int p_id = path->mdp_dev->mdp_data->mdp_plat_id;
	const struct mdp_comp_ctx *ctx;
	struct device *dev = &path->mdp_dev->pdev->dev;
	struct mtk_mutex *mutex;
	int index;
	u32 num_comp = 0;
	s32 event;
	s32 inner_id = MDP_COMP_NONE;

	if (-1 == p->mutex_id) {
		dev_err(dev, "Incorrect mutex id");
		return -EINVAL;
	}

	if (CFG_CHECK(MT8183, p_id))
		num_comp = CFG_GET(MT8183, path->config, num_components);
	else if (CFG_CHECK(MT8195, p_id))
		num_comp = CFG_GET(MT8195, path->config, num_components);

	/* Wait WROT SRAM shared to DISP RDMA */
	/* Clear SOF event for each engine */
	for (index = 0; index < num_comp; index++) {
		if (CFG_CHECK(MT8183, p_id))
			inner_id = CFG_GET(MT8183, path->config, components[index].type);
		else if (CFG_CHECK(MT8195, p_id))
			inner_id = CFG_GET(MT8195, path->config, components[index].type);

		if (mdp_cfg_comp_is_dummy(path->mdp_dev, inner_id))
			continue;
		ctx = &path->comps[index];
		if (is_output_disabled(p_id, ctx->param, count))
			continue;
		event = ctx->comp->gce_event[MDP_GCE_EVENT_SOF];
		if (event != MDP_GCE_NO_EVENT)
			MM_REG_CLEAR(cmd, event);
	}

	/* Enable the mutex */
	mutex = __get_mutex(path->mdp_dev, p);
	if (mdp_kd_debug_on())
		dev_info(dev, "MDPKD-MSF count=%u MUTEX-EN id=%d (re-pulse SOF)\n",
			 count, p->mutex_id);
	mtk_mutex_enable_by_cmdq(mutex, (void *)&cmd->pkt);

	/* Wait SOF events and clear mutex modules (optional) */
	for (index = 0; index < num_comp; index++) {
		if (CFG_CHECK(MT8183, p_id))
			inner_id = CFG_GET(MT8183, path->config, components[index].type);
		else if (CFG_CHECK(MT8195, p_id))
			inner_id = CFG_GET(MT8195, path->config, components[index].type);

		if (mdp_cfg_comp_is_dummy(path->mdp_dev, inner_id))
			continue;
		ctx = &path->comps[index];
		if (is_output_disabled(p_id, ctx->param, count))
			continue;
		event = ctx->comp->gce_event[MDP_GCE_EVENT_SOF];
		if (event != MDP_GCE_NO_EVENT)
			MM_REG_WAIT(cmd, event);
	}

	return 0;
}

static int mdp_path_ctx_init(struct mdp_dev *mdp, struct mdp_path *path)
{
	const int p_id = mdp->mdp_data->mdp_plat_id;
	void *param = NULL;
	int index, ret;
	u32 num_comp = 0;

	if (CFG_CHECK(MT8183, p_id))
		num_comp = CFG_GET(MT8183, path->config, num_components);
	else if (CFG_CHECK(MT8195, p_id))
		num_comp = CFG_GET(MT8195, path->config, num_components);

	if (num_comp < 1)
		return -EINVAL;

	for (index = 0; index < num_comp; index++) {
		s32 inner_id = MDP_COMP_NONE;

		if (CFG_CHECK(MT8183, p_id))
			inner_id = CFG_GET(MT8183, path->config, components[index].type);
		else if (CFG_CHECK(MT8195, p_id))
			inner_id = CFG_GET(MT8195, path->config, components[index].type);

		if (mdp_cfg_comp_is_dummy(path->mdp_dev, inner_id))
			continue;
		if (CFG_CHECK(MT8183, p_id))
			param = (void *)CFG_ADDR(MT8183, path->config, components[index]);
		else if (CFG_CHECK(MT8195, p_id))
			param = (void *)CFG_ADDR(MT8195, path->config, components[index]);
		ret = mdp_comp_ctx_config(mdp, &path->comps[index],
					  param, path->param);
		if (ret)
			return ret;
	}

	return 0;
}

static int mdp_path_config_subfrm(struct mdp_cmdq_cmd *cmd,
				  struct mdp_path *path, u32 count)
{
	const int p_id = path->mdp_dev->mdp_data->mdp_plat_id;
	const struct img_mmsys_ctrl *ctrl = NULL;
	const struct img_mux *set;
	struct mdp_comp_ctx *ctx;
	struct mdp_pipe_info pipe;
	int index, ret;
	u32 num_comp = 0;
	s32 inner_id = MDP_COMP_NONE;

	if (CFG_CHECK(MT8183, p_id))
		num_comp = CFG_GET(MT8183, path->config, num_components);
	else if (CFG_CHECK(MT8195, p_id))
		num_comp = CFG_GET(MT8195, path->config, num_components);

	if (CFG_CHECK(MT8183, p_id))
		ctrl = CFG_ADDR(MT8183, path->config, ctrls[count]);
	else if (CFG_CHECK(MT8195, p_id))
		ctrl = CFG_ADDR(MT8195, path->config, ctrls[count]);

	/* Acquire components */
	ret = mdp_path_subfrm_require(path, cmd, &pipe, count);
	if (ret)
		return ret;
	/* Enable mux settings (by physical address where there is no subsys) */
	for (index = 0; index < ctrl->num_sets; index++) {
		set = &ctrl->sets[index];
		if (set->subsys_id == CMDQ_SUBSYS_INVALID)
			cmdq_pkt_write_pa(&cmd->pkt, set->subsys_id, set->reg,
					  set->reg, set->value);
		else
			cmdq_pkt_write_subsys(&cmd->pkt, set->subsys_id, set->reg,
					      set->reg, set->value);
	}
	/*
	 * The width this subframe's RDMA hands downstream (its clip, not its
	 * read: the second pipe of a dual job reads 976 columns and clips to
	 * 968), for an FG stage in grain mode, which counts exactly that many
	 * pixels a line and stalls short of a wider TILE_WIDTH
	 * (config_fg_subfrm derives the tile's left column from it). Taken
	 * here because the loop below configures the components last to first.
	 */
	cmd->rdma_tile_w = 0;
	if (CFG_CHECK(MT8195, p_id) && num_comp &&
	    path->comps[0].comp->type == MDP_COMP_TYPE_RDMA)
		cmd->rdma_tile_w = CFG_COMP(MT8195, path->comps[0].param,
					    rdma.subfrms[count].clip) & 0x1FFF;
	/* Config sub-frame information */
	for (index = (num_comp - 1); index >= 0; index--) {
		if (CFG_CHECK(MT8183, p_id))
			inner_id = CFG_GET(MT8183, path->config, components[index].type);
		else if (CFG_CHECK(MT8195, p_id))
			inner_id = CFG_GET(MT8195, path->config, components[index].type);

		if (mdp_cfg_comp_is_dummy(path->mdp_dev, inner_id))
			continue;
		ctx = &path->comps[index];
		if (is_output_disabled(p_id, ctx->param, count))
			continue;
		ret = call_op(ctx, config_subfrm, cmd, count);
		if (ret)
			return ret;
	}
	/* Run components */
	ret = mdp_path_subfrm_run(path, cmd, &pipe, count);
	if (ret)
		return ret;
	/* Wait components done */
	for (index = 0; index < num_comp; index++) {
		if (CFG_CHECK(MT8183, p_id))
			inner_id = CFG_GET(MT8183, path->config, components[index].type);
		else if (CFG_CHECK(MT8195, p_id))
			inner_id = CFG_GET(MT8195, path->config, components[index].type);

		if (mdp_cfg_comp_is_dummy(path->mdp_dev, inner_id))
			continue;
		ctx = &path->comps[index];
		if (is_output_disabled(p_id, ctx->param, count))
			continue;
		if (mdp_kd_debug_on())
			dev_info(&path->mdp_dev->pdev->dev,
				 "MDPKD-MSF count=%u WAIT-EOF comp[%d] pubid=%d SOF=%d EOF=%d\n",
				 count, index, ctx->comp->public_id,
				 ctx->comp->gce_event[MDP_GCE_EVENT_SOF],
				 ctx->comp->gce_event[MDP_GCE_EVENT_EOF]);
		ret = call_op(ctx, wait_comp_event, cmd);
		if (ret)
			return ret;
	}
	/* Advance to the next sub-frame */
	for (index = 0; index < num_comp; index++) {
		if (CFG_CHECK(MT8183, p_id))
			inner_id = CFG_GET(MT8183, path->config, components[index].type);
		else if (CFG_CHECK(MT8195, p_id))
			inner_id = CFG_GET(MT8195, path->config, components[index].type);

		if (mdp_cfg_comp_is_dummy(path->mdp_dev, inner_id))
			continue;
		ctx = &path->comps[index];
		ret = call_op(ctx, advance_subfrm, cmd, count);
		if (ret)
			return ret;
	}
	/* Disable mux settings */
	for (index = 0; index < ctrl->num_sets; index++) {
		set = &ctrl->sets[index];
		if (set->subsys_id == CMDQ_SUBSYS_INVALID)
			cmdq_pkt_write_pa(&cmd->pkt, set->subsys_id, set->reg,
					  set->reg, 0);
		else
			cmdq_pkt_write_subsys(&cmd->pkt, set->subsys_id, set->reg,
					      set->reg, 0);
	}

	return 0;
}

static int mdp_path_config(struct mdp_dev *mdp, struct mdp_cmdq_cmd *cmd,
			   struct mdp_path *path)
{
	const int p_id = mdp->mdp_data->mdp_plat_id;
	struct mdp_comp_ctx *ctx;
	int index, count, ret;
	u32 num_comp = 0;
	u32 num_sub = 0;
	s32 inner_id = MDP_COMP_NONE;

	if (CFG_CHECK(MT8183, p_id))
		num_comp = CFG_GET(MT8183, path->config, num_components);
	else if (CFG_CHECK(MT8195, p_id))
		num_comp = CFG_GET(MT8195, path->config, num_components);

	if (CFG_CHECK(MT8183, p_id))
		num_sub = CFG_GET(MT8183, path->config, num_subfrms);
	else if (CFG_CHECK(MT8195, p_id))
		num_sub = CFG_GET(MT8195, path->config, num_subfrms);

	/*
	 * MDPKD-CFGHEX: COMPLETE byte-image SNAPSHOT of the whole struct
	 * img_config_8195 (MT8195 only), gated on mdp_kd_debug. Both the SCP
	 * path (mdp_kernel_direct=0) and the kernel-direct path (=1) reach
	 * mdp_path_config with a fully-populated img_config. The whole struct is
	 * ~62 KB, far larger than the printk ring buffer, so a per-line dmesg
	 * dump LOSES the middle under load (verified: comps 9-16 dropped). Instead
	 * snapshot the EXACT bytes into a static buffer here and expose them via
	 * debugfs (mtk-mdp3/cfg8195_snapshot, binary, lossless) so userspace can
	 * read the complete image and diff the two paths byte-for-byte. If the two
	 * snapshots are byte-identical the difference is OUTSIDE img_config; if any
	 * byte differs that field is the true remaining bug. One BEGIN line still
	 * goes to dmesg as a fired/metadata marker.
	 */
	if (CFG_CHECK(MT8195, p_id) && mdp_kd_debug_raw()) {
		const struct img_config_8195 *c8 = &path->config->config_8195;
		struct device *d = &mdp->pdev->dev;
		size_t n = min(sizeof(*c8), (size_t)MDP_CFGHEX_MAX);
		u8 pp = cmd->pp_idx < MDP_CFGHEX_PP ? cmd->pp_idx : 0;

		mdp_cfghex_debugfs_ensure();	/* process context, idempotent */
		mutex_lock(&mdp_cfghex_lock);
		memcpy(mdp_cfghex_snap, c8, n);		/* legacy last-pipe */
		mdp_cfghex_len = n;
		mdp_cfghex_seq++;
		memcpy(mdp_cfghex_snap_pp[pp], c8, n);	/* this pixel pipe */
		mdp_cfghex_len_pp[pp] = n;
		mdp_cfghex_seq_pp[pp]++;
		/* The frame the config was computed for (frameparam_snapshot):
		 * with the config, the input/output pair a host model of a
		 * kernel-direct compute is checked against. */
		if (path->param) {
			memcpy(mdp_param_snap, path->param, sizeof(*path->param));
			mdp_param_len = sizeof(*path->param);
		}
		mutex_unlock(&mdp_cfghex_lock);

		if (mdp_kd_debug_on())
			dev_info(d,
			 "MDPKD-CFGHEX BEGIN seq=%u pp=%u sizeof(img_config_8195)=%zu snap_len=%zu num_components=%u num_subfrms=%u MAX_COMP=%d MAX_SUB=%d (snapshot -> debugfs mtk-mdp3/cfg8195_snapshot[_pp%u])\n",
			 mdp_cfghex_seq, pp, sizeof(*c8), n, c8->num_components,
			 c8->num_subfrms, IMG_MAX_COMPONENTS,
			 IMG_MAX_SUBFRAMES_8195, pp);
	}

	/* Config path frame */
	/* Reset components */
	for (index = 0; index < num_comp; index++) {
		if (CFG_CHECK(MT8183, p_id))
			inner_id = CFG_GET(MT8183, path->config, components[index].type);
		else if (CFG_CHECK(MT8195, p_id))
			inner_id = CFG_GET(MT8195, path->config, components[index].type);

		if (mdp_cfg_comp_is_dummy(path->mdp_dev, inner_id))
			continue;
		ctx = &path->comps[index];
		ret = call_op(ctx, init_comp, cmd);
		if (ret)
			return ret;
	}
	/* Config frame mode */
	for (index = 0; index < num_comp; index++) {
		const struct v4l2_rect *compose;
		u32 out = 0;

		ctx = &path->comps[index];
		if (CFG_CHECK(MT8183, p_id))
			inner_id = CFG_GET(MT8183, path->config, components[index].type);
		else if (CFG_CHECK(MT8195, p_id))
			inner_id = CFG_GET(MT8195, path->config, components[index].type);

		if (mdp_cfg_comp_is_dummy(path->mdp_dev, inner_id))
			continue;

		if (CFG_CHECK(MT8183, p_id))
			out = CFG_COMP(MT8183, ctx->param, outputs[0]);
		else if (CFG_CHECK(MT8195, p_id))
			out = CFG_COMP(MT8195, ctx->param, outputs[0]);

		compose = path->composes[out];
		ret = call_op(ctx, config_frame, cmd, compose);
		if (ret)
			return ret;
	}

	/* Config path sub-frames */
	for (count = 0; count < num_sub; count++) {
		ret = mdp_path_config_subfrm(cmd, path, count);
		if (ret)
			return ret;
	}
	/* Post processing information */
	for (index = 0; index < num_comp; index++) {
		if (CFG_CHECK(MT8183, p_id))
			inner_id = CFG_GET(MT8183, path->config, components[index].type);
		else if (CFG_CHECK(MT8195, p_id))
			inner_id = CFG_GET(MT8195, path->config, components[index].type);

		if (mdp_cfg_comp_is_dummy(path->mdp_dev, inner_id))
			continue;
		ctx = &path->comps[index];
		ret = call_op(ctx, post_process, cmd);
		if (ret)
			return ret;
	}
	return 0;
}

bool mdp_kd_debug_on(void);	/* exported from mtk-mdp3-vpu.c */

/* Runtime PRZ (RSZ) register READBACK -- gated by mdp_kd_debug. After the GCE
 * job completes the RSZ registers hold the last-latched frame/subframe values;
 * read them from the CPU and print, to diff what the HW ACTUALLY got against the
 * intended img_config (the MDPKD-8183-SCALE dump). A documented field that reads
 * back wrong/zero = a write that did not land; an undocumented reg (TAP_ADAPT /
 * IBSE / line-buffer at 0x40..0x5c) that the executor never writes is a candidate
 * for the missing setup behind the flat-vertical mt8183 scale artifact. Runs in
 * mdp_auto_release_work BEFORE mdp_comp_clocks_off(), while the RSZ clock is on;
 * only reads if RSZ0 is part of THIS job (clock guaranteed on). RSZ0 reg window
 * is 0x1000, so 0x00..0x5c is in range. */
/* Full RDMA/RSZ/WROT register-block dump for the rot270 effective-HW-state diff. The GCE
 * packet diff proved the in-job rot270 packet is identical to the standalone except buffer
 * addresses -- but masked writes (MASK+WRITE) leave bits dependent on the PRIOR state (the
 * scale chunk's leftovers vs a fresh engine), invisible to the packet. This dumps the
 * effective post-job register state so the two rot270 runs can be diffed register-by-
 * register. Keyed on the WROT CTRL so the rot270 job's block (CTRL=0x305007) is pickable.
 * mdp_kd_regdump default 0; needs mdp_kd_debug on (the readback's gate). */
static int mdp_kd_regdump;
module_param(mdp_kd_regdump, int, 0644);
MODULE_PARM_DESC(mdp_kd_regdump, "dump full RDMA/RSZ/WROT register blocks post-job (default 0)");

static void mdp_kd_dump_block(struct device *dev, const char *tag,
			      void __iomem *base, u32 len)
{
	u32 o;

	for (o = 0; o < len; o += 32)
		dev_info(dev, "REGB %s +%03x: %08x %08x %08x %08x %08x %08x %08x %08x\n",
			 tag, o, readl(base + o), readl(base + o + 4),
			 readl(base + o + 8), readl(base + o + 12),
			 readl(base + o + 16), readl(base + o + 20),
			 readl(base + o + 24), readl(base + o + 28));
}

/* Return a job-component's ioremapped regs if it is part of THIS job (clock
 * guaranteed on), else NULL. */
static void __iomem *mdp_kd_job_regs(struct mdp_cmdq_cmd *cmd, enum mtk_mdp_comp_id id)
{
	struct mdp_dev *mdp = cmd->mdp;
	u32 i;

	for (i = 0; i < cmd->num_comps; i++)
		if (cmd->comps[i].public_id == id)
			return mdp->comp[id] ? mdp->comp[id]->regs : NULL;
	return NULL;
}

static void mdp_kd_rsz_readback(struct mdp_cmdq_cmd *cmd)
{
	struct mdp_dev *mdp = cmd->mdp;
	void __iomem *r, *rd, *wr;

	if (!mdp_kd_debug_on())
		return;

	/* RDMA0 feed -- what the input DMA actually streamed (size/stride/offset).
	 * A height < the frame height = the active RSZ was starved of rows
	 * (flat-vertical suspect). */
	rd = mdp_kd_job_regs(cmd, MDP_COMP_RDMA0);
	wr = mdp_kd_job_regs(cmd, MDP_COMP_WROT0);
	r = mdp_kd_job_regs(cmd, MDP_COMP_RSZ0);
	if (mdp_kd_regdump) {
		struct device *d = &mdp->pdev->dev;

		dev_info(d, "REGDUMP START wrot_ctrl=%#x\n",
			 wr ? readl(wr + VIDO_CTRL) : 0);
		if (rd)
			mdp_kd_dump_block(d, "RDMA", rd, 0x200);
		if (r)
			mdp_kd_dump_block(d, "RSZ", r, 0x100);
		if (wr)
			mdp_kd_dump_block(d, "WROT", wr, 0x100);
		dev_info(d, "REGDUMP END\n");
	}

	if (rd)
		dev_info(&mdp->pdev->dev,
			 "MDPKD-RDMA-RB EN=%#x GMCIF=%#x SRC_CON=%#x BKGD_PXL=%#x SRC_SIZE=%#x CLIP=%#x OFST0=%#x\n",
			 readl(rd + MDP_RDMA_EN), readl(rd + MDP_RDMA_GMCIF_CON),
			 readl(rd + MDP_RDMA_SRC_CON), readl(rd + MDP_RDMA_MF_BKGD_SIZE_IN_PXL),
			 readl(rd + MDP_RDMA_MF_SRC_SIZE), readl(rd + MDP_RDMA_MF_CLIP_SIZE),
			 readl(rd + MDP_RDMA_SRC_OFFSET_0));

	/* WROT0 write -- VIDO_IN_SIZE is what the WROT received from the RSZ; if its
	 * height != the RSZ output height the resized rows never reached the WROT. */
	wr = mdp_kd_job_regs(cmd, MDP_COMP_WROT0);
	if (wr)
		dev_info(&mdp->pdev->dev,
			 "MDPKD-WROT-RB CTRL=%#x MAIN_BUF=%#x TAR=%#x IN_SIZE=%#x CROP_OFST=%#x OFST=%#x\n",
			 readl(wr + VIDO_CTRL), readl(wr + VIDO_MAIN_BUF_SIZE),
			 readl(wr + VIDO_TAR_SIZE), readl(wr + VIDO_IN_SIZE),
			 readl(wr + VIDO_CROP_OFST), readl(wr + VIDO_OFST_ADDR));

	r = mdp_kd_job_regs(cmd, MDP_COMP_RSZ0);
	if (!r)
		return;
	dev_info(&mdp->pdev->dev,
		 "MDPKD-RSZ-RB EN=%#x CTL1=%#x CTL2=%#x HCOEF=%#x VCOEF=%#x IN=%#x OUT=%#x\n",
		 readl(r + PRZ_ENABLE), readl(r + PRZ_CONTROL_1),
		 readl(r + PRZ_CONTROL_2), readl(r + PRZ_HORIZONTAL_COEFF_STEP),
		 readl(r + PRZ_VERTICAL_COEFF_STEP), readl(r + PRZ_INPUT_IMAGE),
		 readl(r + PRZ_OUTPUT_IMAGE));
	dev_info(&mdp->pdev->dev,
		 "MDPKD-RSZ-RB LHI=%#x LHS=%#x LVI=%#x LVS=%#x CHI=%#x CHS=%#x\n",
		 readl(r + PRZ_LUMA_HORIZONTAL_INTEGER_OFFSET),
		 readl(r + PRZ_LUMA_HORIZONTAL_SUBPIXEL_OFFSET),
		 readl(r + PRZ_LUMA_VERTICAL_INTEGER_OFFSET),
		 readl(r + PRZ_LUMA_VERTICAL_SUBPIXEL_OFFSET),
		 readl(r + PRZ_CHROMA_HORIZONTAL_INTEGER_OFFSET),
		 readl(r + PRZ_CHROMA_HORIZONTAL_SUBPIXEL_OFFSET));
	/* Undocumented tail (dpframework: 0x40 RSV/DEBUG_SEL, 0x44/0x48 DEBUG,
	 * 0x4c TAP_ADAPT, 0x50 IBSE_SOFTCLIP, 0x54/0x58/0x5c IBSE_YLEVEL). The
	 * executor writes NONE of these -- non-reset values here would be HW
	 * defaults; PRZ_DEBUG (0x44/0x48) may expose live line-buffer/pipe state. */
	dev_info(&mdp->pdev->dev,
		 "MDPKD-RSZ-RB tail[0x38..0x5c]=%#x %#x %#x %#x %#x %#x %#x %#x %#x %#x\n",
		 readl(r + 0x38), readl(r + 0x3c), readl(r + 0x40), readl(r + 0x44),
		 readl(r + 0x48), readl(r + 0x4c), readl(r + 0x50), readl(r + 0x54),
		 readl(r + 0x58), readl(r + 0x5c));

	/* --- progress/debug counters to localize a horizontal-downscale STALL ---
	 * Read post-GCE-timeout, clocks still on, engines NOT hard-reset (GCE only
	 * resets its thread), so these reflect the wedged pipe state. Offsets from
	 * the dpframework mt8183 hardware headers (not in the upstream reg defs):
	 *   RDMA MDP_RDMA_INTERRUPT_STATUS 0x18 (bit0 done / err bits)
	 *   WROT VIDO_DEBUG 0xd0
	 *   RSZ  PRZ_INT_FLAG 0x0c, PRZ_DEBUG_SEL 0x44 (mux) -> PRZ_DEBUG 0x48
	 * Sweeping PRZ_DEBUG_SEL 0..15 exposes the RSZ's internal H/V line+column
	 * counters: a counter stuck below the tile width/height pinpoints whether
	 * the RSZ stalled mid-row (horizontal) vs the WROT/RDMA handshake stalled. */
	if (rd)
		dev_info(&mdp->pdev->dev, "MDPKD-RDMA-DBG INT_STATUS=%#x\n",
			 readl(rd + 0x18));
	if (wr)
		dev_info(&mdp->pdev->dev, "MDPKD-WROT-DBG VIDO_DEBUG=%#x\n",
			 readl(wr + 0xd0));
	{
		int sel;
		u32 dbg[16];

		for (sel = 0; sel < 16; sel++) {
			writel(sel, r + 0x44);
			dbg[sel] = readl(r + 0x48);
		}
		dev_info(&mdp->pdev->dev,
			 "MDPKD-RSZ-DBG INT_FLAG=%#x DBG[0-7]=%#x %#x %#x %#x %#x %#x %#x %#x\n",
			 readl(r + 0x0c), dbg[0], dbg[1], dbg[2], dbg[3],
			 dbg[4], dbg[5], dbg[6], dbg[7]);
		dev_info(&mdp->pdev->dev,
			 "MDPKD-RSZ-DBG DBG[8-15]=%#x %#x %#x %#x %#x %#x %#x %#x\n",
			 dbg[8], dbg[9], dbg[10], dbg[11],
			 dbg[12], dbg[13], dbg[14], dbg[15]);
	}
}

/* mdp_kd_wakeearly (backlog #2, "completion wake-early"): signal the m2m job
 * done (mdp_m2m_job_finish -> wakes the DQBUF / next-frame waiter) and release
 * the per-job gate (job_count -> 0 + wake callback_wq) BEFORE the
 * mtk_mutex_unprepare + mdp_comp_clocks_off teardown, shaving that ~11 us off
 * the per-frame completion critical path (~12-14 % of a cheap crop's wall).
 *
 * SAFE against the reuse-cache use-after-free that made the naive reorder
 * unsafe: the deferred teardown runs entirely off a SNAPSHOT taken while cmd is
 * still pinned -- the comp public-ids (mapped to the device-persistent
 * mdp->comp[id], never freed) + the stable per-pipe mutex pointer -- so it never
 * dereferences cmd->comps, which a racing mdp_ctx_reuse_invalidate may kfree the
 * instant job_count hits 0. Clocks and the per-pipe mutex are both
 * clk-refcounted (mtk_mutex_prepare/unprepare == clk_prepare_enable/disable), so
 * a next frame's clocks_on/mutex_prepare that overlaps this deferred
 * clocks_off/unprepare simply nets out (the engine keeps its own ref while it
 * runs). Default on (board-validated bit-exact + measurably faster, else the
 * legacy teardown-before-wake order is restored with =0). */
bool mdp_kd_wakeearly = true;
module_param(mdp_kd_wakeearly, bool, 0644);
MODULE_PARM_DESC(mdp_kd_wakeearly,
		 "wake the m2m completion waiter before the mutex/clocks teardown (default 1)");

/* clocks_off addressed by comp public_id via the device-persistent mdp->comp[]
 * (not the freeable cmd->comps copy), so it is safe on the mdp_kd_wakeearly
 * deferred path after the cmd may have been freed. Mirrors mdp_comp_clocks_off's
 * aid_clk blend-companion handling. */
static void mdp_clocks_off_by_id(struct mdp_dev *mdp, const u8 *ids, int num)
{
	struct device *dev = &mdp->pdev->dev;
	int i;

	for (i = 0; i < num; i++) {
		enum mtk_mdp_comp_id id = ids[i];
		struct mdp_comp *comp = mdp->comp[id];
		const struct mdp_comp_blend *b;

		if (!comp || !comp->mdp_dev)
			continue;
		mdp_comp_clock_off(dev, comp);
		b = &mdp->mdp_data->comp_data[id].blend;
		if (b && b->aid_clk && mdp->comp[b->b_id])
			mdp_comp_clock_off(dev, mdp->comp[b->b_id]);
	}
}

/* Drop the get_dma_buf() refs the job held on its imported SOURCE plane dma_bufs
 * (the SVPP2 MDP_RDMA use-after-unmap pin acquired in mdp_cmdq_prepare). Called
 * exactly once per cmd, at every cmd-destroy site (completion callback, the
 * queue_work-failure teardown, reuse-cache free, detile error free). Idempotent:
 * clears each slot so a defensive double call is a no-op. */
static void mdp_cmd_put_src_dbufs(struct mdp_cmdq_cmd *cmd)
{
	u8 i;

	for (i = 0; i < cmd->src_dbuf_n && i < IMG_MAX_PLANES; i++) {
		if (cmd->src_dbuf[i]) {
			dma_buf_put(cmd->src_dbuf[i]);
			cmd->src_dbuf[i] = NULL;
		}
	}
	cmd->src_dbuf_n = 0;
}

static void mdp_auto_release_work(struct work_struct *work)
{
	struct mdp_cmdq_cmd *cmd;
	struct mdp_dev *mdp;
	struct mtk_mutex *mutex;
	enum mdp_pipe_id pipe_id;
	void (*user_cb)(struct cmdq_cb_data data);
	struct cmdq_cb_data user_cb_data;
	struct mdp_m2m_ctx *ctx;
	struct device *gce;
	bool reuse;
	bool wakeearly;
	u8 clk_ids[MDP_PATH_MAX_COMPS];
	int clk_num = 0;

	cmd = container_of(work, struct mdp_cmdq_cmd, auto_release_work);
	mdp = cmd->mdp;
	if (cmd->step0) {		/* step-0 bench packet; NULL for every real job */
		cmd->step0->t_work = mdp_step0_now();
		cmd->step0->work_cpu = raw_smp_processor_id();
		smp_store_release(&cmd->step0->got_work, true);
	}
	/* Snapshot before job_count drops below: once it is 0 and the job is
	 * finished, the m2m ctx may free this cached cmd at any time, so a reused
	 * cmd must not be read afterwards. */
	reuse = cmd->reuse;
	ctx = cmd->mdp_ctx;
	user_cb = cmd->user_cmdq_cb;
	user_cb_data.sta = cmd->sta;
	user_cb_data.pkt = &cmd->pkt;
	gce = mdp->cmdq_clt[cmd->pp_idx]->chan->mbox->dev;
	wakeearly = mdp_kd_wakeearly;

	mdp_kd_rsz_readback(cmd);	/* before clocks_off: RSZ clock still on */

	pipe_id = __get_pipe(mdp, cmd->comps[0].public_id);
	mutex = __get_mutex(mdp, &mdp->mdp_data->pipe_info[pipe_id]);

	if (wakeearly) {
		/* Snapshot the comp ids for the deferred (post-wake) clocks_off so
		 * it never touches the possibly-freed cmd->comps. */
		int i;

		clk_num = cmd->num_comps;
		for (i = 0; i < clk_num && i < MDP_PATH_MAX_COMPS; i++)
			clk_ids[i] = cmd->comps[i].public_id;
	} else {
		/* Legacy order: teardown before the wake (mdp_kd_wakeearly=0). */
		mtk_mutex_unprepare(mutex);
		mdp_comp_clocks_off(&mdp->pdev->dev, cmd->comps,
				    cmd->num_comps);
	}

	if (refcount_dec_and_test(&mdp->job_count)) {
		/* Job completed normally: disarm the GCE watchdog and claim the
		 * finalisation so a timer that may already be running bails out
		 * (atomic_xchg guard in mdp_gce_timeout_work). Non-sync cancel:
		 * a sync cancel here could deadlock against the watchdog work if
		 * it is mid-flight, and is unnecessary -- the job_done flag makes
		 * the loser of the race a no-op. The per-packet cleanup below
		 * (mutex/clocks/pkt-destroy/free) runs once per packet regardless;
		 * the watchdog never frees a packet itself, so no double-free. */
		cancel_delayed_work(&mdp->timeout_work);
		atomic_set(&mdp->job_done, 1);

		/* The last packet's status: -ECONNABORTED when the GCE watchdog
		 * flushed the job, which must reach userspace as an ERROR buffer
		 * (a timed-out job used to come back DONE with untouched output). */
		if (ctx)
			mdp_m2m_job_finish(ctx, user_cb_data.sta);

		if (user_cb)
			user_cb(user_cb_data);
		/* Release the GCE runtime-PM ref held by mdp_cmdq_send for the
		 * whole async job (paired get_sync there). Without this the GCE
		 * autosuspends mid-flight and long multi-engine (SVPP) jobs hang. */
		pm_runtime_mark_last_busy(gce);
		pm_runtime_put_autosuspend(gce);
		wake_up(&mdp->callback_wq);
	}

	if (wakeearly) {
		/* Deferred teardown off the snapshot -- no cmd->comps deref, so a
		 * racing invalidate that freed the cached cmd once job_count hit 0
		 * cannot be use-after-free'd. Refcounted clocks/mutex net out
		 * against any next-frame prepare/on that already ran. */
		mtk_mutex_unprepare(mutex);
		mdp_clocks_off_by_id(mdp, clk_ids, clk_num);
	}

	/* Reuse cache: keep pkt + comps + cmd alive for the next same-geometry
	 * frame. mdp_cmdq_reuse_free() releases it on geometry change / streamoff. */
	if (reuse)
		return;

	/* Job done + the RDMA clock is now gated (clocks_off above) -> the source
	 * RDMA has drained, so releasing the imported-source pin here cannot
	 * use-after-unmap. */
	mdp_cmd_put_src_dbufs(cmd);
	kfree(cmd->patch);
	cmd->patch = NULL;
	cmd->patch_n = 0;
	cmdq_pkt_destroy(mdp->cmdq_clt[cmd->pp_idx], &cmd->pkt);
	kfree(cmd->comps);
	cmd->comps = NULL;
	kfree(cmd);
	cmd = NULL;
}

/*
 * The step-0 bench's own release work. A bench packet must not fall through to
 * mdp_auto_release_work(): that frees the packet (cmdq_pkt_destroy + kfree) and
 * drops the job_count / PM / mutex references mdp_step0_run_arm() took and
 * releases itself, and the bench still reads the slot when it prints the rep.
 * The callback -> work hop is one of the quantities the bench reports (t_work,
 * work_cpu), so the hop is kept -- on the same clock_wq a production job pays
 * it on -- with the bench owning the lifetime.
 */
static void mdp_step0_release_work(struct work_struct *work)
{
	struct mdp_cmdq_cmd *cmd = container_of(work, struct mdp_cmdq_cmd,
						step0_work);
	struct mdp_dev *mdp = cmd->mdp;

	if (!cmd->step0 || !cmd->mdp)
		return;
	/* Single-shot claim: see the step0_released comment in mtk-mdp3-cmdq.h. Without
	 * it, a packet delivered twice -- EOP plus mbox_flush()'s re-injection -- would
	 * free itself twice and decrement the job reference twice.
	 */
	if (smp_load_acquire(&cmd->step0_released))
		return;
	smp_store_release(&cmd->step0_released, true);
	cmd->step0->t_work = mdp_step0_now();
	cmd->step0->work_cpu = raw_smp_processor_id();
	smp_store_release(&cmd->step0->got_work, true);
	/* One packet's share of the job the arm registered with
	 * refcount_set(&mdp->job_count, k) (:3299). Production drops it in
	 * mdp_auto_release_work() (:1008); the step-0 branch of the callback
	 * returns before that line, so before this the counter never drained for a
	 * bench packet. That single omission produced both symptoms the first three
	 * rounds mistook for a hardware hang: every rep took the "a completion never
	 * came" force-flush branch at :3352 even though its callback had run, and
	 * the watchdog armed at :3344 saw job_count never fall, so it printed "GCE
	 * job timed out, reset thread" once per rep. Claim the finalisation on the
	 * zero crossing exactly as production's last-packet branch does, so a timer
	 * already running becomes a no-op and the job's GCE pm ref is put once.
	 */
	if (refcount_dec_and_test(&cmd->mdp->job_count)) {
		struct device *gdev = cmd->mdp->cmdq_clt[cmd->pp_idx]->chan->mbox->dev;

		cancel_delayed_work(&cmd->mdp->timeout_work);
		atomic_set(&cmd->mdp->job_done, 1);
		pm_runtime_mark_last_busy(gdev);
		pm_runtime_put_autosuspend(gdev);
	}
	wake_up(&cmd->mdp->callback_wq);

	/* Release the packet the way mdp_auto_release_work() releases a production one:
	 * the component clocks the run turned on for this packet, the imported-source pin
	 * (none for a bench packet, so this is a no-op kept for symmetry), the patch, the
	 * DMA-mapped command buffer, the comp array, and the struct. The run loop destroys
	 * only the packets it never sent -- the comment at its rep_out says the live ones
	 * "self-clean through their (forced) completions", which describes production's
	 * release work, not this branch, and this branch returned without freeing anything.
	 * So every packet of every rep leaked its mapping, and the sixth arm of the sixth
	 * device round died of exactly that, after ~4700 packets:
	 *   mtk_cmdq 10238000.mailbox: swiotlb buffer is full (sz: 16384 bytes), total 32768 (slots), used 32637 (slots)
	 *   mtk_cmdq 10238000.mailbox: dma map failed, size=16384
	 *   MDPSTEP0 arm=appended rep=1 FAILED rc=-12
	 * and re-running that arm on the same boot failed at its first rep with the pool
	 * still at 32637 slots, which is what makes it a leak and not a transient spike.
	 *
	 * The mutex is deliberately NOT unprepared here, unlike mdp_cmdq_send()'s per
	 * packet path: the run prepared it once for the rep (mtx_held) and unprepares it
	 * once at rep_out, so a per-packet unprepare would underflow the refcount.
	 */
	mdp_comp_clocks_off(&mdp->pdev->dev, cmd->comps, cmd->num_comps);
	mdp_cmd_put_src_dbufs(cmd);
	kfree(cmd->patch);
	cmd->patch = NULL;
	cmd->patch_n = 0;
	cmdq_pkt_destroy(mdp->cmdq_clt[cmd->pp_idx], &cmd->pkt);
	kfree(cmd->comps);
	cmd->comps = NULL;
	kfree(cmd);
}

static void mdp_handle_cmdq_callback(struct mbox_client *cl, void *mssg)
{
	struct mdp_cmdq_cmd *cmd;
	struct cmdq_cb_data *data;
	struct mdp_dev *mdp;
	struct device *dev;
	enum mdp_pipe_id pipe_id;

	if (!mssg) {
		pr_info("%s:no callback data\n", __func__);
		return;
	}

	data = (struct cmdq_cb_data *)mssg;
	cmd = container_of(data->pkt, struct mdp_cmdq_cmd, pkt);
	cmd->data = data;
	cmd->sta = data->sta;	/* data lives on the mailbox's stack */
	if (cmd->step0) {		/* step-0 bench packet; NULL for every real job */
		/* One delivery per packet. The GCE's EOP and mbox_flush()'s re-injection
		 * of rx_callback for a busy packet both land here, and the release work
		 * now frees the packet -- so a second delivery must neither restamp the
		 * rep's completion (that would move the measured span) nor queue the work
		 * again (that would be a second free).
		 */
		if (cmd->step0_released || smp_load_acquire(&cmd->step0->got_cb))
			return;
		cmd->step0->t_cb = mdp_step0_now();
		cmd->step0->cb_cpu = raw_smp_processor_id();
		cmd->step0->cb_in_irq = in_hardirq();
		cmd->step0->sta = data->sta;
		smp_store_release(&cmd->step0->got_cb, true);
		/* Stop here. The bench owns this packet's lifetime, so it must not
		 * reach the production release path below: mdp_auto_release_work()
		 * would free the packet and drop the job_count / PM / mutex refs the
		 * bench holds itself. Queue the bench's own work instead (that is what
		 * stamps t_work), and wake the rep, which waits on mdp->callback_wq --
		 * nothing else wakes it for a bench packet, so without this every rep
		 * sleeps its whole timeout and reports that as the completion time.
		 */
		if (cmd->mdp) {
			queue_work(cmd->mdp->clock_wq, &cmd->step0_work);
			wake_up(&cmd->mdp->callback_wq);
		}
		return;
	}
	mdp = cmd->mdp;
	dev = &mdp->pdev->dev;

	if (cmd->twod_hw) {
		void *twod_hw = cmd->twod_hw;

		cmd->twod_hw = NULL;
		mdp_twod_pkt_done(mdp, twod_hw, data->sta);
	}

	INIT_WORK(&cmd->auto_release_work, mdp_auto_release_work);
	if (!queue_work(mdp->clock_wq, &cmd->auto_release_work)) {
		struct mtk_mutex *mutex;

		dev_err(dev, "%s:queue_work fail!\n", __func__);
		pipe_id = __get_pipe(mdp, cmd->comps[0].public_id);
		mutex = __get_mutex(mdp, &mdp->mdp_data->pipe_info[pipe_id]);
		mtk_mutex_unprepare(mutex);
		mdp_comp_clocks_off(&mdp->pdev->dev, cmd->comps,
				    cmd->num_comps);

		if (refcount_dec_and_test(&mdp->job_count)) {
			/* Last packet on the queue_work-failure path: disarm the
			 * watchdog + claim finalisation, same as the normal
			 * mdp_auto_release_work last-packet branch, so the timer
			 * cannot double the pm_put. */
			cancel_delayed_work(&mdp->timeout_work);
			atomic_set(&mdp->job_done, 1);
			pm_runtime_mark_last_busy(mdp->cmdq_clt[cmd->pp_idx]->chan->mbox->dev);
			pm_runtime_put_autosuspend(mdp->cmdq_clt[cmd->pp_idx]->chan->mbox->dev);
			wake_up(&mdp->callback_wq);
		}

		if (cmd->reuse)	/* cached: owned by the m2m ctx, freed on invalidate */
			return;

		mdp_cmd_put_src_dbufs(cmd);	/* release the imported-source pin */
		kfree(cmd->patch);
		cmd->patch = NULL;
		cmd->patch_n = 0;
		cmdq_pkt_destroy(mdp->cmdq_clt[cmd->pp_idx], &cmd->pkt);
		kfree(cmd->comps);
		cmd->comps = NULL;
		kfree(cmd);
		cmd = NULL;
	}
}

/*
 * Un-brick the physical MDP engines from the GCE-timeout watchdog. The
 * mbox_flush() WARM_RESET below only resets the GCE *thread* -- enough to drive
 * the job cleanup so close() unblocks -- but it does NOT touch the downstream
 * MDP engines (WROT/RDMA). The design premise was that a wedge leaves the engine
 * latched so every SUBSEQUENT mtk-mdp3 job hangs until reboot; this pulses the
 * same engine SW-RESET the normal GCE path emits (init_rdma / the WROT
 * config_subfrm soft-reset), but from the CPU because the GCE thread that would
 * otherwise carry those reg writes is itself wedged.
 *
 * VALIDATION (2026-07-09, an MT8195 Chromebook, SCP fw v23042->v26100, A/B via
 * this param): the "reboot required" premise did NOT reproduce. mbox_flush()
 * below already releases the wedged job, and the next job re-programs the engines
 * from scratch, so BOTH param=0 and param=1 recover to bit-exact output with no
 * reboot -- the two arms are observationally identical. So this SW-reset is a
 * no-op for the production recovery path. It is KEPT as defensive belt-and-
 * suspenders for a hypothetical SCP-config-path-after-SCP-config-path wedge --
 * and note that wedge only occurs on the deprecated mdp_kernel_direct=0 route;
 * production defaults to kernel-direct (mtk-mdp3-vpu.c mdp_kernel_direct=true),
 * which computes the config in-kernel and does not wedge. Left on by default (the
 * reset is cheap and bounded on the rare error path); set 0 to A/B.
 */
static bool mdp_engine_reset_on_timeout = true;
module_param(mdp_engine_reset_on_timeout, bool, 0644);
MODULE_PARM_DESC(mdp_engine_reset_on_timeout,
		 "on a GCE timeout, CPU-side SW-RESET the wedged RDMA/WROT engines so the next job is not bricked (default 1)");

/*
 * CPU-side (readl/writel) SW-RESET of one MDP engine. Runs in the watchdog work
 * (process context -> may sleep), so it wraps the reg access in
 * mdp_comp_clock_on/off: that resumes the engine's power domain (genpd) and
 * enables its clocks around the pulse, then drops them. The refcount NETS OUT
 * -- for the wedged job's own comps (clocks/PM already held by the in-flight
 * job at timeout time) it is a harmless +1/-1 bump; for the other enumerated
 * engines (idle, powered off) it powers them up just long enough to reset and
 * powers them back down. So the caller may reset EVERY enumerated RDMA/WROT
 * engine without knowing which one wedged (the per-job comp list is not
 * reachable from the per-device timeout_work) and without a stray reg access to
 * an unpowered engine (which would bus-abort).
 *
 * The pulse mirrors the driver's own GCE-packet reset idioms exactly:
 *   RDMA (init_rdma): assert MDP_RDMA_RESET -> poll MON_STA_1 bit8 (warm-reset
 *                     done) -> deassert.
 *   WROT (soft-reset): assert VIDO_SOFT_RST -> poll RST_STAT==1 -> deassert ->
 *                      poll RST_STAT==0.
 */
static void mdp_engine_sw_reset(struct mdp_dev *mdp, struct mdp_comp *comp)
{
	struct device *dev = &mdp->pdev->dev;
	void __iomem *base = comp->regs;
	u32 val;
	int ret;

	if (!base)
		return;

	/* Guarantee clocks + power domain for the reg access; nets out. */
	if (mdp_comp_clock_on(dev, comp))
		return;

	switch (comp->type) {
	case MDP_COMP_TYPE_RDMA:
		writel(MDP_RDMA_RESET_MASK, base + MDP_RDMA_RESET);
		ret = readl_poll_timeout(base + MDP_RDMA_MON_STA_1, val,
					 val & BIT(8), 1, 1000);
		if (ret)
			dev_err(dev, "MDP timeout: RDMA(id=%d) reset ack timeout\n",
				comp->public_id);
		writel(0, base + MDP_RDMA_RESET);
		break;
	case MDP_COMP_TYPE_WROT:
		writel(VIDO_SOFT_RST_MASK, base + VIDO_SOFT_RST);
		ret = readl_poll_timeout(base + VIDO_SOFT_RST_STAT, val,
					 val & BIT(0), 1, 1000);
		if (ret)
			dev_err(dev, "MDP timeout: WROT(id=%d) reset ack timeout\n",
				comp->public_id);
		writel(0, base + VIDO_SOFT_RST);
		readl_poll_timeout(base + VIDO_SOFT_RST_STAT, val,
				   !(val & BIT(0)), 1, 1000);
		break;
	default:
		break;
	}

	mdp_comp_clock_off(dev, comp);
}

/*
 * Per-job GCE watchdog handler. Fires MDP_GCE_TIMEOUT_MS after a successful
 * submit if -- and only if -- the completion callback has NOT already finished
 * the job (mdp_auto_release_work cancels this work + sets job_done on the last
 * packet). Wins the timer-vs-callback race with a single atomic_xchg: if the
 * callback path already claimed finalisation (job_done==1), bail. Otherwise the
 * job is genuinely wedged; mbox_flush() WARM_RESETs each in-flight GCE thread.
 * cmdq_mbox_flush() re-injects the rx_callback (sta=-ECONNABORTED) for every
 * still-busy packet, which queues mdp_auto_release_work -- the SAME completion
 * cleanup (mutex_unprepare, clocks_off, mdp_m2m_job_finish so close() unblocks,
 * pm_runtime_put of the GCE ref, wake_up, job_count->0, pkt destroy + free) runs
 * exactly once per packet. The watchdog itself frees nothing, so there is no
 * double-free even if a packet completed on its own a hair before the flush
 * (then its task is already off the busy list and the flush is a no-op for it).
 */
/*
 * Bring-up aid: on a GCE timeout, dump physical register windows given as
 * "pa:len,pa:len,..." (hex) -- e.g. the GCE thread, mutex and engines of a
 * new SoC -- while the stuck job still holds its clocks. Empty = off.
 */
static char mdp_kd_hangdump[256];
module_param_string(mdp_kd_hangdump, mdp_kd_hangdump, sizeof(mdp_kd_hangdump), 0644);
MODULE_PARM_DESC(mdp_kd_hangdump, "on GCE timeout dump pa:len[,pa:len...] (hex)");

static void mdp_kd_hang_dump(struct device *dev)
{
	char buf[sizeof(mdp_kd_hangdump)], *p = buf, *tok;

	strscpy(buf, mdp_kd_hangdump, sizeof(buf));
	while ((tok = strsep(&p, ",")) != NULL) {
		char *lenp = strchr(tok, ':');
		unsigned long pa, len;
		void __iomem *va;

		if (!lenp)
			continue;
		*lenp++ = '\0';
		if (kstrtoul(tok, 16, &pa) || kstrtoul(lenp, 16, &len) || !len ||
		    len > 0x1000)
			continue;
		va = ioremap(pa, len);
		if (!va)
			continue;
		mdp_kd_dump_block(dev, tok, va, round_up(len, 32));
		iounmap(va);
	}
}

void mdp_gce_timeout_work(struct work_struct *work)
{
	struct mdp_dev *mdp = container_of(to_delayed_work(work),
					   struct mdp_dev, timeout_work);
	struct device *dev = &mdp->pdev->dev;
	u8 i;

	/* Race winner check: if the normal completion already finalised the
	 * job, do nothing. atomic_xchg(.,1) returns the prior value -- 1 means
	 * the callback path won, 0 means this watchdog won and must recover. */
	if (atomic_xchg(&mdp->job_done, 1))
		return;

	dev_err(dev, "GCE job timed out, reset thread\n");
	if (mdp_kd_hangdump[0])
		mdp_kd_hang_dump(dev);

	/*
	 * Un-brick the physical engines BEFORE the flush. The mbox_flush() below
	 * only warm-resets the GCE thread; it leaves the wedged RDMA/WROT engines
	 * latched, so without this the NEXT mtk-mdp3 job hangs -> reboot. The
	 * in-flight (wedged) job still holds the clocks + pm_runtime ref here
	 * (mdp_comp_clocks_on/mtk_mutex_prepare from submit are dropped only by
	 * the release work the flush queues), so the reg access is valid; the
	 * per-comp clock_on/off in mdp_engine_sw_reset makes it equally safe for
	 * the other (idle) enumerated engines. Doing it before the flush also
	 * keeps it off the clocks_off path the release work runs. The per-job
	 * comp list is not reachable from the per-device timeout_work, so reset
	 * every enumerated RDMA/WROT engine -- an idle engine tolerates the pulse.
	 */
	if (mdp_engine_reset_on_timeout) {
		int c;

		for (c = 0; c < MDP_MAX_COMP_COUNT; c++) {
			struct mdp_comp *comp = mdp->comp[c];

			if (comp && (comp->type == MDP_COMP_TYPE_RDMA ||
				     comp->type == MDP_COMP_TYPE_WROT))
				mdp_engine_sw_reset(mdp, comp);
		}
	}

	/* WARM_RESET each wedged GCE thread. The flush re-injects the
	 * rx_callback for the stuck packet(s), driving the normal
	 * mdp_auto_release_work cleanup which does job_finish + pm_put + frees
	 * (so v4l2_m2m_cancel_job / close() unblocks and job_count reaches 0). */
	for (i = 0; i < mdp->timeout_nchan; i++)
		mbox_flush(mdp->timeout_chan[i], MDP_FLUSH_US);
}

static void mdp_disarm_gce_watchdog(struct mdp_dev *mdp)
{
	cancel_delayed_work(&mdp->timeout_work);
	atomic_set(&mdp->job_done, 1);
}

/*
 * Note the job's GCE channels and start its watchdog. Call this before the first
 * packet is sent: a job can finish before its submitter runs again, and nothing
 * cancels a watchdog started after that, so it fires on a finished job or on the
 * next one. If a send fails, the path that takes job_count to 0 disarms it.
 * job_done picks the winner of {last completion, timeout}.
 */
static void mdp_arm_gce_watchdog(struct mdp_dev *mdp,
				 struct mbox_chan **chans, u8 nchan)
{
	u8 i;

	for (i = 0; i < nchan && i < MDP_PP_MAX; i++)
		mdp->timeout_chan[i] = chans[i];
	mdp->timeout_nchan = min_t(u8, nchan, (u8)MDP_PP_MAX);
	atomic_set(&mdp->job_done, 0);
	schedule_delayed_work(&mdp->timeout_work,
			      msecs_to_jiffies(mdp_kd_gce_timeout_ms ?
					       mdp_kd_gce_timeout_ms :
					       MDP_GCE_TIMEOUT_MS));
}

/* GCE instruction-stream dump for the transpose rot270 diff: prints each 8-byte GCE
 * instruction (a=arg_a=op|subsys|offset, b=arg_b=value) of a finalized packet, so the
 * in-job rot270 chunk's packet can be diffed register-by-register against the standalone
 * rot270 packet to localize the cross-chunk wrapper (mutex / GCE event / mmsys mux)
 * difference that the per-chunk config does not re-establish. mdp_kd_pktdump default 0. */
static int mdp_kd_pktdump;
module_param(mdp_kd_pktdump, int, 0644);
MODULE_PARM_DESC(mdp_kd_pktdump, "dump GCE packet instructions for the rot270 diff (default 0)");

static void mdp_kd_dump_pkt_instrs(struct device *dev, struct cmdq_pkt *pkt,
				   const char *tag, int idx)
{
	const u32 *p = pkt->va_base;
	size_t n, i;

	if (!mdp_kd_pktdump || !p)
		return;
	n = pkt->cmd_buf_size / 8;	/* 8 bytes per GCE instruction */
	dev_info(dev, "PKTI %s idx=%d START n=%zu\n", tag, idx, n);
	for (i = 0; i < n; i++)
		dev_info(dev, "PKTI %s i=%zu a=%08x b=%08x\n",
			 tag, i, p[2 * i + 1], p[2 * i]);
	dev_info(dev, "PKTI %s idx=%d END\n", tag, idx);
}

/* mdp_kd_pktreuse: build the GCE packet ONCE for a fixed transform, then on
 * subsequent same-geometry device_runs patch only the src/dst plane iovas in
 * place and re-submit -- skipping the img_config compute + the packet rebuild.
 * Default ON (board-validated bit-exact: reuse-ON output md5 == reuse-OFF over an
 * 8-frame stream on crop/scale/blit/CSC, reuse_fail=0; scoped to fall back to a
 * full rebuild for 4:4:4-hybrid / multi-chunk / DUAL_BITBLT jobs). A V4L2 m2m
 * streaming session with a fixed dims/format/selection is the win case (the
 * transform is constant, only the buffer iovas move); mdp_kernel_direct=N remains
 * the global master switch, and mdp_kd_pktreuse=0 restores the per-frame rebuild. */
bool mdp_kd_pktreuse = true;
module_param(mdp_kd_pktreuse, bool, 0644);
MODULE_PARM_DESC(mdp_kd_pktreuse,
		 "reuse+iova-patch the GCE packet across same-geometry m2m frames (default 1)");

/* The multi-packet (mt8183 kernel-direct detile) counterpart: reuse the whole
 * nchunks-packet list across same-geometry frames instead of just the single
 * packet the gate above allows. The build being reused is shape-only -- the
 * measured 1080p copy spends 25.4 ms of its 34.2 ms turnaround building these
 * packets and 0 us in the SCP.
 *  Default ON: on mt8183 the patched
 * list is byte-exact against the golden build (1080p AR24, 20/20 at q=4, verify
 * on) and the format matrix stays 598/598 either way;
 *  on
 * mt8195 it is inert, since no producer there yields a multi-chunk detile job,
 * and its matrix stays 784/784 either way.
 *
 * mdp_kd_pktreuse_detile=0 restores the per-frame rebuild. */
bool mdp_kd_pktreuse_detile = true;
module_param(mdp_kd_pktreuse_detile, bool, 0644);
MODULE_PARM_DESC(mdp_kd_pktreuse_detile,
		 "reuse+iova-patch the whole detile packet list across same-geometry frames (default 1)");

/* Before a cached detile packet list is re-submitted, build the same job again
 * and require the patched packets to be byte-identical to the fresh build. One
 * extra build on the FIRST reuse of a shape, then free; the answer to "the
 * address patch missed a register", which is what corrupted frames 2..N of the
 * first multi-chunk reuse try. Set 0 only to measure the raw reuse cost. */
bool mdp_kd_pktreuse_verify = true;
module_param(mdp_kd_pktreuse_verify, bool, 0644);
MODULE_PARM_DESC(mdp_kd_pktreuse_verify,
		 "verify a reused detile packet list against a fresh build before submitting (default 1)");

/* One (subsys, 16-bit GCE offset) pair the packet scan recognises as an address
 * write, with the buffer its value points into. */
struct mdp_addr_key {
	u16	key;	/* (u16)(comp->reg_base + reg_ofst), write-enable bit0 clear */
	u8	subsys;
	u8	tag;	/* MDP_PATCH_SRC / MDP_PATCH_DST */
	bool	end;	/* the register holds the address past the plane's last byte */
};

/* The complete set of registers whose written value is a buffer address: the RDMA
 * source bases/ends (config_rdma_frame), the WROT destination bases
 * (config_wrot_frame) and the WDMA destination bases (config_wdma_frame), all of
 * them in drivers/media/platform/mediatek/mdp3/mtk-mdp3-comp.c. The per-subframe
 * writers emit only intra-buffer OFFSETS (WDMA_DST_*_ADDR_OFFSET and friends),
 * which are shape-only and must never be patched.
 *
 * The list is keyed by the component that owns the register, not by the register
 * offset alone: 0xf00/0xf04/0xf08 are RDMA SRC_BASE_0/1/2 and WROT
 * VIDO_BASE_ADDR/_C/_V and WDMA DST_ADDR/_U/_V at once, because every component
 * register block is 4 KiB aligned and the GCE offset is reg_base + reg_ofst.
 * Tagging by value range (what this scan used to do) cannot tell those apart, and
 * the fixed 8-slot table silently truncated the list -- a detile chunk has up to
 * 12 of them -- which is what corrupted frames 2..N of the first multi-chunk
 * reuse try. Anything unrecognised now refuses the cache instead. */
static const struct {
	enum mdp_comp_type type;
	u16	ofst;
	u8	tag;
	bool	end;
} mdp_addr_regs[] = {
	{ MDP_COMP_TYPE_RDMA, MDP_RDMA_SRC_BASE_0, MDP_PATCH_SRC },
	{ MDP_COMP_TYPE_RDMA, MDP_RDMA_SRC_BASE_1, MDP_PATCH_SRC },
	{ MDP_COMP_TYPE_RDMA, MDP_RDMA_SRC_BASE_2, MDP_PATCH_SRC },
	{ MDP_COMP_TYPE_RDMA, MDP_RDMA_SRC_END_0, MDP_PATCH_SRC, true },
	{ MDP_COMP_TYPE_RDMA, MDP_RDMA_SRC_END_1, MDP_PATCH_SRC, true },
	{ MDP_COMP_TYPE_RDMA, MDP_RDMA_SRC_END_2, MDP_PATCH_SRC, true },
	{ MDP_COMP_TYPE_WROT, VIDO_BASE_ADDR, MDP_PATCH_DST },
	{ MDP_COMP_TYPE_WROT, VIDO_BASE_ADDR_C, MDP_PATCH_DST },
	{ MDP_COMP_TYPE_WROT, VIDO_BASE_ADDR_V, MDP_PATCH_DST },
	{ MDP_COMP_TYPE_WDMA, WDMA_DST_ADDR, MDP_PATCH_DST },
	{ MDP_COMP_TYPE_WDMA, WDMA_DST_U_ADDR, MDP_PATCH_DST },
	{ MDP_COMP_TYPE_WDMA, WDMA_DST_V_ADDR, MDP_PATCH_DST },
};

/* Where one side's planes lay when the packet was built. */
struct mdp_patch_buf {
	u32	iova[IMG_MAX_PLANES];
	u32	size[IMG_MAX_PLANES];
	u32	total;
	u32	nplanes;
	bool	contig;
};

static void mdp_patch_buf_init(struct mdp_patch_buf *pb,
			       const struct img_image_buffer *b)
{
	u32 k;

	pb->total = 0;
	for (k = 0; k < IMG_MAX_PLANES; k++) {
		pb->iova[k] = b->iova[k];
		pb->size[k] = b->format.plane_fmt[k].size;
		pb->total += pb->size[k];
	}
	pb->nplanes = min_t(u32, MDP_COLOR_GET_PLANE_COUNT(b->format.colorformat),
			    IMG_MAX_PLANES);
	pb->contig = mdp_buffer_planes_contig(b);
}

/* The plane an address moves with, or -1 if it is in none. The planes of a
 * contiguous buffer move as one, so plane 0 stands for all of them. Otherwise the
 * address itself names the plane, since a format may put its V plane behind the U
 * register; one that two planes both claim is refused. */
static int mdp_patch_plane(const struct mdp_patch_buf *pb, u32 val, bool end)
{
	int hit = -1;
	u32 k;

	if (pb->contig)
		return (u32)(val - pb->iova[0]) > pb->total ? -1 : 0;

	for (k = 0; k < pb->nplanes; k++) {
		if ((u32)(val - pb->iova[k] - (end ? 1 : 0)) >= pb->size[k])
			continue;
		if (hit >= 0)
			return -1;
		hit = k;
	}
	return hit;
}

static void mdp_patch_base_get(struct mdp_patch_base *base,
			       const struct img_ipi_frameparam *p)
{
	u32 k;

	for (k = 0; k < IMG_MAX_PLANES; k++) {
		base->src[k] = p->inputs[0].buffer.iova[k];
		base->dst[k] = p->outputs[0].buffer.iova[k];
	}
}

static u32 mdp_patch_delta(const struct mdp_pkt_patch *p,
			   const struct mdp_patch_base *from,
			   const struct mdp_patch_base *to)
{
	if (p->tag == MDP_PATCH_SRC)
		return to->src[p->plane] - from->src[p->plane];
	return to->dst[p->plane] - from->dst[p->plane];
}

/* Walk one finalized packet and collect every address write whose (subsys, offset)
 * is in @keys. With @patch NULL it only counts (the caller allocates the table to
 * size). Returns a negative errno when a recognised write cannot be explained --
 * its value is neither 0 (an unused plane) nor inside the buffer its own register
 * names -- because patching a value we do not understand is how a reused packet
 * starts reading or writing the wrong memory. */
static long mdp_cmdq_scan_addr_writes(const struct mdp_cmdq_cmd *cmd,
				      const struct mdp_addr_key *keys, u32 nkeys,
				      const struct mdp_patch_buf *src,
				      const struct mdp_patch_buf *dst,
				      struct mdp_pkt_patch *patch, u32 cap)
{
	const u32 *w = cmd->pkt.va_base;
	u32 n_instr = cmd->pkt.cmd_buf_size / 8;	/* 8 bytes / GCE instruction */
	u32 i, k, n = 0;

	for (i = 0; i < n_instr; i++) {
		u32 val = w[2 * i];		/* value word (low) */
		u32 a = w[2 * i + 1];		/* op<<24 | subsys<<16 | offset */
		u16 off;
		u8 subsys, tag = 0xff;
		bool known = false, end = false;
		int plane;

		if ((a >> 24) != CMDQ_CODE_WRITE)
			continue;
		subsys = (a >> 16) & 0xff;
		/* cmdq_pkt_write_mask() sets bit0 of the offset as the write-enable
		 * flag; register offsets are dword-aligned so it carries no meaning. */
		off = (u16)((a & 0xffff) & ~1u);
		for (k = 0; k < nkeys; k++) {
			if (keys[k].subsys == subsys && keys[k].key == off) {
				tag = keys[k].tag;
				end = keys[k].end;
				known = true;
				break;
			}
		}
		if (!known)
			continue;
		if (!val)
			continue;		/* unused plane base: it stays 0 */
		plane = mdp_patch_plane(tag == MDP_PATCH_SRC ? src : dst, val, end);
		if (plane < 0)
			return -EPROTO;
		if (patch) {
			if (WARN_ON(n >= cap))
				return -EOVERFLOW;
			patch[n].off = 8 * i;
			patch[n].tag = tag;
			patch[n].plane = plane;
		}
		n++;
	}

	return n;
}

/* Scan a finalized packet and record the address writes a later reuse has to
 * delta-patch. Returns false (=> the caller does NOT cache this packet) unless
 * every address write in it was recognised and explained. */
static bool mdp_cmdq_record_patch(struct mdp_cmdq_cmd *cmd,
				  struct mdp_cmdq_param *param)
{
	const struct img_ipi_frameparam *p = param->param;
	struct mdp_patch_buf src, dst;
	u32 i, k, nkeys = 0, count;
	struct mdp_addr_key *keys;
	long n;

	cmd->patch = NULL;
	cmd->patch_n = 0;
	mdp_patch_base_get(&cmd->base, p);

	if (!cmd->pkt.va_base || !cmd->comps || !cmd->num_comps)
		return false;

	mdp_patch_buf_init(&src, &p->inputs[0].buffer);
	mdp_patch_buf_init(&dst, &p->outputs[0].buffer);

	keys = kcalloc(ARRAY_SIZE(mdp_addr_regs) * MDP_PATH_MAX_COMPS,
		       sizeof(*keys), GFP_KERNEL);
	if (!keys)
		return false;

	for (i = 0; i < cmd->num_comps && i < MDP_PATH_MAX_COMPS; i++) {
		const struct mdp_comp *c = &cmd->comps[i];

		if (!c->regs)
			continue;		/* dummy component slot: never configured */
		/* A component with no GCE subsys (CMDQ_SUBSYS_INVALID, the MT8189
		 * mdpsys) is written by physical address, so there is no (subsys,
		 * offset) key to match: refuse rather than guess. */
		if (c->subsys_id == CMDQ_SUBSYS_INVALID)
			goto err_free;
		for (k = 0; k < ARRAY_SIZE(mdp_addr_regs); k++) {
			if (mdp_addr_regs[k].type != c->type)
				continue;
			keys[nkeys].key =
				(u16)((u16)(c->reg_base + mdp_addr_regs[k].ofst) & ~1u);
			keys[nkeys].subsys = c->subsys_id;
			keys[nkeys].tag = mdp_addr_regs[k].tag;
			keys[nkeys].end = mdp_addr_regs[k].end;
			nkeys++;
		}
	}

	if (!nkeys)
		goto err_free;		/* no RDMA/WROT/WDMA here: nothing to patch */

	n = mdp_cmdq_scan_addr_writes(cmd, keys, nkeys, &src, &dst, NULL, 0);
	if (n <= 0)
		goto err_free;		/* nothing patchable: nothing to reuse */
	count = n;

	cmd->patch = kcalloc(count, sizeof(*cmd->patch), GFP_KERNEL);
	if (!cmd->patch)
		goto err_free;

	n = mdp_cmdq_scan_addr_writes(cmd, keys, nkeys, &src, &dst,
				      cmd->patch, count);
	if (n < 0 || (unsigned long)n != count) {
		dev_info_ratelimited(&cmd->mdp->pdev->dev,
				     "MDPKD-REUSE refuse: packet address write not understood (%ld) pp=%u size=%zu\n",
				     n, cmd->pp_idx, cmd->pkt.cmd_buf_size);
		kfree(cmd->patch);
		cmd->patch = NULL;
		goto err_free;
	}
	cmd->patch_n = n;

	kfree(keys);
	return true;

err_free:
	kfree(keys);
	cmd->patch_n = 0;
	return false;
}

/* Drop a recorded patch table and the reuse mark (a packet that cannot be fully
 * explained must be destroyed at completion like any uncached one). */
static void mdp_cmdq_unmark_reuse(struct mdp_cmdq_cmd *cmd)
{
	kfree(cmd->patch);
	cmd->patch = NULL;
	cmd->patch_n = 0;
	cmd->reuse = false;
}

static bool mdp_cmdq_mark_reuse(struct mdp_cmdq_cmd *cmd, struct mdp_cmdq_param *param)
{
	if (!mdp_cmdq_record_patch(cmd, param)) {
		mdp_cmdq_unmark_reuse(cmd);
		return false;
	}
	cmd->reuse = true;
	return true;
}

/* Delta-patch a cached packet's recorded address writes onto the new buffers.
 * Each recorded value keeps the crop/tile offset already baked into it, so only
 * its plane's base delta applies; a plane left 0 at build (unused) stays 0. */
static void mdp_cmdq_patch_pkt(struct mdp_cmdq_cmd *cmd,
			       const struct mdp_patch_base *to)
{
	u32 *w = cmd->pkt.va_base;
	u32 i;

	for (i = 0; i < cmd->patch_n; i++) {
		u32 *v = &w[cmd->patch[i].off / 4];

		if (!*v)
			continue;
		*v += mdp_patch_delta(&cmd->patch[i], &cmd->base, to);
	}
	cmd->base = *to;
}

/* ------------------------------------------------------------------------
 * MDP-RDMATRACE (WIP-DIAG, default off): the DECISIVE baked-vs-param probe for
 * the SVPP2 MDP_RDMA region-2 iommu fault. At the point the GCE packet is
 * finalized (tag=BUILD, mdp_cmdq_prepare) or delta-patched + re-submitted
 * (tag=REUSE, mdp_cmdq_reuse), read the RDMA SRC_BASE_0/SRC_BASE_1 IMMEDIATE
 * ACTUALLY baked into the packet and print it beside the resolved
 * param.inputs[0].buffer.iova[0..1].
 *
 * CRITICAL FIX vs the earlier scan: the RDMA MDP_RDMA_SRC_BASE_0 (0xf00) /
 * SRC_BASE_1 (0xf08) offsets COLLIDE, in their low 12 bits, with the downstream
 * WROT VIDO_BASE_ADDR (0xf00) / VIDO_BASE_ADDR_V (0xf08) and WDMA WDMA_DST_ADDR
 * (0xf00) / WDMA_DST_V_ADDR (0xf08) -- all component register blocks are 4 KiB
 * aligned, so `& 0xfff` cannot tell the RDMA source apart from the WROT/WDMA
 * DESTINATION. The old scan kept the LAST 0xf00/0xf08 write, which in a
 * RDMA->...->WROT pipeline packet is the WROT DEST base -- so it reported the
 * output Y iova as "baked SRC_BASE_0" (always != the source param.iova, hence
 * every frame "SUSPECT") and the WROT V-plane (0 for 2-plane NV12 out) as
 * "SRC_BASE_1" (always 0, no bearing on the RDMA chroma). That data was a pure
 * measurement artifact.
 *
 * The RDMA is component 0 (configured FIRST); the WROT/WDMA is the LAST
 * component. So the FIRST write to 0xf00/0xf08 is the RDMA source; the LAST is
 * the WROT/WDMA dest. Capture both (with subsys, to make the collision visible)
 * and test SUSPECT against the REAL RDMA source base.
 *
 * This settles the two candidate mechanisms for a faulting frame:
 *   (1) config-compute / packet EMITS 0/stale  -> rdma SRC_BASE is 0 (or
 *       outside [iova, iova+plane_size]) while param.iova is valid, AT BUILD;
 *   (2) runtime corruption (use-after-free / dmabuf use-after-unmap) -> rdma
 *       SRC_BASE == a VALID param.iova at BUILD, yet the RDMA still faults pa=0
 *       (cross-check VB2DC-UNMAP for that iova in videobuf2-dma-contig).
 * mdp_iova_trace=1 logs only structurally SUSPECT frames; =2 logs every job.
 * Ratelimited so a fault storm can't make the console/journal worse. Not for
 * mainline. */
static int mdp_iova_trace;
module_param(mdp_iova_trace, int, 0644);
MODULE_PARM_DESC(mdp_iova_trace,
		 "trace baked RDMA SRC_BASE_0/1 vs param.iova per job (0=off, 1=suspect-only, 2=all)");

static void mdp_iovatrace_scan(struct mdp_dev *mdp, struct mdp_cmdq_cmd *cmd,
			       const struct img_ipi_frameparam *fp,
			       u8 pp_idx, const char *tag)
{
	const u32 *w = cmd->pkt.va_base;
	u32 iova0 = fp->inputs[0].buffer.iova[0];
	u32 iova1 = fp->inputs[0].buffer.iova[1];
	u32 sz0 = fp->inputs[0].buffer.format.plane_fmt[0].size;
	u32 sz1 = fp->inputs[0].buffer.format.plane_fmt[1].size;
	u32 cf  = fp->inputs[0].buffer.format.colorformat;
	u32 rbase0 = 0, rbase1 = 0, wbase0 = 0;	/* rdma src 0/1 ; wrot/wdma dst 0 */
	u8  rsub0 = 0xff, wsub0 = 0xff;
	bool haveR0 = false, haveR1 = false, haveW0 = false;
	bool suspect = false;
	size_t n, i;

	if (!mdp_iova_trace || !w)
		return;

	n = cmd->pkt.cmd_buf_size / 8;	/* 8 bytes / GCE instruction */
	for (i = 0; i < n; i++) {
		u32 val = w[2 * i];		/* value word (baked immediate) */
		u32 a   = w[2 * i + 1];		/* op<<24 | subsys<<16 | offset */
		u8  sub = (a >> 16) & 0xff;
		u16 off = ((a & 0xffff) & ~1u) & 0xfff;

		if ((a >> 24) != CMDQ_CODE_WRITE)
			continue;
		if (off == (MDP_RDMA_SRC_BASE_0 & 0xfff)) {
			if (!haveR0) {		/* FIRST 0xf00 = RDMA source Y */
				rbase0 = val;
				rsub0 = sub;
				haveR0 = true;
			}
			wbase0 = val;		/* LAST 0xf00 = WROT/WDMA dest Y */
			wsub0 = sub;
			haveW0 = true;
		} else if (off == (MDP_RDMA_SRC_BASE_1 & 0xfff)) {
			if (!haveR1) {		/* FIRST 0xf08 = RDMA source chroma */
				rbase1 = val;
				haveR1 = true;
			}
		}
	}

	/* SUSPECT = the REAL RDMA source base is NOT inside [iova_p, iova_p+size]
	 * (0, stale, or offset past the plane). Unsigned wrap makes base=0 (with a
	 * nonzero iova) land far above plane_size, so it is flagged. wbase0 (the
	 * WROT/WDMA dest) is logged only for contrast; it is not the source. */
	if (haveR0 && (u32)(rbase0 - iova0) > sz0)
		suspect = true;
	if (sz1 && haveR1 && (u32)(rbase1 - iova1) > sz1)
		suspect = true;

	if (suspect || mdp_iova_trace >= 2)
		dev_err_ratelimited(&mdp->pdev->dev,
			"MDP-RDMATRACE%s %s frame=%u pp=%u cf=%#x rdma[SRC_BASE_0=%#x(sub%u) SRC_BASE_1=%#x] wrot[BASE_0=%#x(sub%u)] param.iova[0]=%#x iova[1]=%#x psz[%#x,%#x]\n",
			suspect ? "-SUSPECT" : "", tag, fp->frame_no, pp_idx,
			cf, rbase0, rsub0, rbase1, wbase0, wsub0,
			iova0, iova1, sz0, sz1);
}

static struct mdp_cmdq_cmd *mdp_cmdq_prepare(struct mdp_dev *mdp,
					     struct mdp_cmdq_param *param,
					     u8 pp_idx)
{
	struct mdp_path *path = NULL;
	struct mdp_cmdq_cmd *cmd = NULL;
	struct mdp_comp *comps = NULL;
	struct device *dev = &mdp->pdev->dev;
	const int p_id = mdp->mdp_data->mdp_plat_id;
	struct img_config *config;
	struct mtk_mutex *mutex = NULL;
	enum mdp_pipe_id pipe_id;
	int i, ret = -ECANCELED;
	u32 num_comp;

	config = __get_config_offset(mdp, param, pp_idx);
	if (IS_ERR(config)) {
		ret = PTR_ERR(config);
		goto err_uninit;
	}

	cmd = kzalloc_obj(*cmd);
	if (!cmd) {
		ret = -ENOMEM;
		goto err_uninit;
	}
	/* Set early: mdp_path_config() (below) reads cmd->pp_idx for the per-pipe
	 * cfg8195 debug snapshot so a >1920 DUAL_BITBLT job captures BOTH pp0/pp1. */
	cmd->pp_idx = pp_idx;

	ret = cmdq_pkt_create(mdp->cmdq_clt[pp_idx], &cmd->pkt, SZ_16K);
	if (ret)
		goto err_free_cmd;

	ret = cmdq_pkt_attach_task(&cmd->pkt, GFP_KERNEL);
	if (ret)
		goto err_destroy_pkt;

	/* Snapshot the per-context CCM (WROT ext-matrix) BEFORE mdp_path_config()
	 * below, since config_wrot_frame() (invoked from it) reads cmd->ccm. The
	 * later cmd->mdp_ctx assignment happens after path config, so it cannot be
	 * used as the channel. Default (kzalloc) is {.en = false} => built-in CSC. */
	if (param->ccm)
		cmd->ccm = *param->ccm;
	/* Snapshot the per-context RSZ coeff-table select (same BEFORE-path_config
	 * reasoning as ccm); config_rsz_frame reads cmd->rsz_table. -1 => default. */
	cmd->rsz_table = param->rsz_table;
	cmd->rsz_kd = param->rsz_kd;
	/* Film grain for this job (config_fg_frame reads it); NULL => relay. */
	cmd->fg = param->fg;

	if (CFG_CHECK(MT8183, p_id)) {
		num_comp = CFG_GET(MT8183, param->config, num_components);
	} else if (CFG_CHECK(MT8195, p_id)) {
		num_comp = CFG_GET(MT8195, param->config, num_components);
	} else {
		ret = -EINVAL;
		goto err_destroy_pkt;
	}

	comps = kzalloc_objs(*comps, num_comp);
	if (!comps) {
		ret = -ENOMEM;
		goto err_destroy_pkt;
	}

	path = kzalloc_obj(*path);
	if (!path) {
		ret = -ENOMEM;
		goto err_free_comps;
	}

	path->mdp_dev = mdp;
	path->config = config;
	path->param = param->param;
	for (i = 0; i < param->param->num_outputs; i++) {
		path->bounds[i].left = 0;
		path->bounds[i].top = 0;
		path->bounds[i].width =
			param->param->outputs[i].buffer.format.width;
		path->bounds[i].height =
			param->param->outputs[i].buffer.format.height;
		path->composes[i] = param->composes[i] ?
			param->composes[i] : &path->bounds[i];
	}
	ret = mdp_path_ctx_init(mdp, path);
	if (ret) {
		dev_err(dev, "mdp_path_ctx_init error %d\n", pp_idx);
		goto err_free_path;
	}

	pipe_id = __get_pipe(mdp, path->comps[0].comp->public_id);
	mutex = __get_mutex(mdp, &mdp->mdp_data->pipe_info[pipe_id]);
	ret = mtk_mutex_prepare(mutex);
	if (ret) {
		dev_err(dev, "Fail to enable mutex %d clk\n", pp_idx);
		goto err_free_path;
	}

	ret = mdp_path_config(mdp, cmd, path);
	if (ret) {
		dev_err(dev, "mdp_path_config error %d\n", pp_idx);
		goto err_free_path;
	}
	cmdq_pkt_eoc(&cmd->pkt);
	cmdq_pkt_jump_rel_temp(&cmd->pkt, CMDQ_INST_SIZE, mdp->cmdq_shift_pa[pp_idx]);
	mdp_kd_dump_pkt_instrs(dev, &cmd->pkt, "single", pp_idx);
	/* DECISIVE probe: the freshly-built packet's baked SRC_BASE vs param.iova
	 * (fresh-build path = detile + first frame of a reused transform). */
	mdp_iovatrace_scan(mdp, cmd, param->param, pp_idx, "BUILD");

	for (i = 0; i < num_comp; i++) {
		s32 inner_id = MDP_COMP_NONE;

		if (CFG_CHECK(MT8183, p_id))
			inner_id = CFG_GET(MT8183, path->config, components[i].type);
		else if (CFG_CHECK(MT8195, p_id))
			inner_id = CFG_GET(MT8195, path->config, components[i].type);

		if (mdp_cfg_comp_is_dummy(mdp, inner_id))
			continue;
		memcpy(&comps[i], path->comps[i].comp,
		       sizeof(struct mdp_comp));
	}

	mdp->cmdq_clt[pp_idx]->client.rx_callback = mdp_handle_cmdq_callback;
	cmd->mdp = mdp;
	cmd->user_cmdq_cb = param->cmdq_cb;
	cmd->user_cb_data = param->cb_data;
	cmd->comps = comps;
	cmd->num_comps = num_comp;
	cmd->mdp_ctx = param->mdp_ctx;
	cmd->pp_idx = pp_idx;

	/* Pin the imported SOURCE mapping for the whole async job (SVPP2 MDP_RDMA
	 * use-after-unmap iommu-fault fix): take a get_dma_buf() ref on each imported
	 * source plane dma_buf, held until the GCE completion callback drops it
	 * (mdp_cmd_put_src_dbufs at cmd destroy). This is done BEFORE the packet is
	 * submitted (in mdp_cmdq_send), so the cmd already owns the refs when its
	 * completion may race in. Skip the reuse-cached path: a cached cmd outlives a
	 * single job and its source changes each reuse, so it must not hold a stale
	 * pin (cacheable transforms are non-block-mode -- not the faulting detile --
	 * and their sources are vb2-MMAP in practice, so src_dbuf_n is 0 anyway). */
	if (!param->reuse_slot && !param->reuse_set) {
		u8 p;

		for (p = 0; p < param->src_dbuf_n && p < IMG_MAX_PLANES; p++) {
			if (param->src_dbuf[p]) {
				get_dma_buf(param->src_dbuf[p]);
				cmd->src_dbuf[cmd->src_dbuf_n++] = param->src_dbuf[p];
			}
		}
	}

	/* Eligible for packet reuse: mark the cmd so the completion callback keeps
	 * it alive, record the address-write patch table, and hand the pointer to
	 * the caller to cache. Only single-pp (reuse_slot set by device_run for that
	 * case); the multi-packet detile list (reuse_set) is collected by
	 * mdp_cmdq_send_detile() from the cmds it built. A packet whose address
	 * writes cannot all be explained is NOT marked: it is destroyed at completion
	 * exactly as an uncached one, and the caller sees no cache. */
	if (param->reuse_slot) {
		if (mdp_cmdq_mark_reuse(cmd, param))
			*param->reuse_slot = cmd;
	} else if (param->reuse_set) {
		mdp_cmdq_mark_reuse(cmd, param);
	}

	if (mdp_kd_debug_on()) {
		dev_info(dev, "MDPKD-GCE pp=%u pkt: va=%px pa=%pad cmd_buf_size=%zu buf_size=%zu num_comps=%u\n",
			 pp_idx, cmd->pkt.va_base, &cmd->pkt.pa_base,
			 cmd->pkt.cmd_buf_size, cmd->pkt.buf_size, num_comp);
		for (i = 0; i < num_comp; i++) {
			struct mdp_comp *c = path->comps[i].comp;

			if (!c)
				continue;
			dev_info(dev, "MDPKD-GCE comp[%d]: public_id=%d inner_id=%d type=%d subsys=%d reg_base=%pa alias=%u gce_event[SOF=%d EOF=%d]\n",
				 i, c->public_id, c->inner_id, c->type,
				 c->subsys_id, &c->reg_base, c->alias_id,
				 c->gce_event[MDP_GCE_EVENT_SOF],
				 c->gce_event[MDP_GCE_EVENT_EOF]);
		}
	}

	kfree(path);
	return cmd;

err_free_path:
	if (mutex)
		mtk_mutex_unprepare(mutex);
	kfree(path);
err_free_comps:
	kfree(comps);
err_destroy_pkt:
	cmdq_pkt_destroy(mdp->cmdq_clt[pp_idx], &cmd->pkt);
err_free_cmd:
	kfree(cmd);
err_uninit:
	return ERR_PTR(ret);
}

int mdp_cmdq_send(struct mdp_dev *mdp, struct mdp_cmdq_param *param)
{
	struct mdp_cmdq_cmd *cmd[MDP_PP_MAX] = {NULL};
	struct mbox_chan *chans[MDP_PP_MAX];
	struct device *dev = &mdp->pdev->dev;
	int i, ret;
	u8 pp_used = __get_pp_num(param->param->type);

	refcount_set(&mdp->job_count, pp_used);
	if (atomic_read(&mdp->suspended)) {
		refcount_set(&mdp->job_count, 0);
		return -ECANCELED;
	}

	/* Hold the GCE runtime-PM ref for the WHOLE async job (paired put in the
	 * completion callback / error path). Without this the GCE autosuspends
	 * (CMDQ_MBOX_AUTOSUSPEND_DELAY_MS=100) mid-flight and long multi-engine
	 * (SVPP) jobs -- e.g. the MM21 detile -- never complete (KI-001). */
	pm_runtime_get_sync(mdp->cmdq_clt[0]->chan->mbox->dev);

	for (i = 0; i < pp_used; i++) {
		cmd[i] = mdp_cmdq_prepare(mdp, param, i);
		if (IS_ERR_OR_NULL(cmd[i])) {
			ret = PTR_ERR(cmd[i]);
			goto err_cancel_job;
		}
	}

	for (i = 0; i < pp_used; i++) {
		ret = mdp_comp_clocks_on(&mdp->pdev->dev, cmd[i]->comps, cmd[i]->num_comps);
		if (ret)
			goto err_clock_off;
	}

	/* One watchdog over the job's distinct channels (one per pp) */
	for (i = 0; i < pp_used; i++)
		chans[i] = mdp->cmdq_clt[i]->chan;
	mdp_arm_gce_watchdog(mdp, chans, pp_used);

	if (mdp->twod_eng && mdp->twod_q) {
		ret = mdp_twod_submit_cmds(mdp, cmd, pp_used);
		if (ret < 0) {
			dev_err(dev, "twod ring submit fail %d!\n", ret);
			mdp_disarm_gce_watchdog(mdp);
			i = pp_used;
			goto err_clock_off;
		}
	} else {
		for (i = 0; i < pp_used; i++) {
			dma_sync_single_for_device(mdp->cmdq_clt[i]->chan->mbox->dev,
						   cmd[i]->pkt.pa_base, cmd[i]->pkt.cmd_buf_size,
						   DMA_TO_DEVICE);

			ret = mbox_send_message(mdp->cmdq_clt[i]->chan, &cmd[i]->pkt);
			if (ret < 0) {
				dev_err(dev, "mbox send message fail %d!\n", ret);
				mdp_disarm_gce_watchdog(mdp);
				i = pp_used;
				goto err_clock_off;
			}
			mbox_client_txdone(mdp->cmdq_clt[i]->chan, 0);
		}
	}

	return 0;

err_clock_off:
	while (--i >= 0)
		mdp_comp_clocks_off(&mdp->pdev->dev, cmd[i]->comps,
				    cmd[i]->num_comps);
err_cancel_job:
	pm_runtime_mark_last_busy(mdp->cmdq_clt[0]->chan->mbox->dev);
	pm_runtime_put_autosuspend(mdp->cmdq_clt[0]->chan->mbox->dev);
	refcount_set(&mdp->job_count, 0);

	return ret;
}
EXPORT_SYMBOL_GPL(mdp_cmdq_send);

/* Reuse a previously-built single-pp packet: delta-patch the recorded src/dst
 * plane iovas in place and re-submit, mirroring mdp_cmdq_send's PM ref + mutex
 * prepare + clocks_on + watchdog (the completion callback is shared, and keeps
 * the cmd alive because cmd->reuse is set). Skips mdp_vpu_process + the whole
 * mdp_path_config packet rebuild. Returns 0 on submit; on error the caller
 * drops the cache and falls back to a full rebuild. */
int mdp_cmdq_reuse(struct mdp_dev *mdp, struct mdp_cmdq_cmd *cmd,
		   struct img_ipi_frameparam *fp)
{
	struct device *gce_dev = mdp->cmdq_clt[cmd->pp_idx]->chan->mbox->dev;
	struct mdp_patch_base to;
	u32 *w = cmd->pkt.va_base;
	struct mtk_mutex *mutex;
	enum mdp_pipe_id pipe_id;
	struct mbox_chan *chan;
	int ret;

	if (!cmd->patch_n || !cmd->patch || !w)
		return -EINVAL;

	refcount_set(&mdp->job_count, 1);
	if (atomic_read(&mdp->suspended)) {
		refcount_set(&mdp->job_count, 0);
		return -ECANCELED;
	}

	/* Patch the recorded address writes by their per-plane base delta; the fixed
	 * crop/tile offset already baked into each value is preserved. */
	mdp_patch_base_get(&to, fp);
	mdp_cmdq_patch_pkt(cmd, &to);

	/* DECISIVE probe: the delta-patched packet's baked SRC_BASE vs param.iova
	 * (reuse fast-path = frames 2..N of a fixed-geometry stream). */
	mdp_iovatrace_scan(mdp, cmd, fp, cmd->pp_idx, "REUSE");

	pm_runtime_get_sync(gce_dev);

	pipe_id = __get_pipe(mdp, cmd->comps[0].public_id);
	mutex = __get_mutex(mdp, &mdp->mdp_data->pipe_info[pipe_id]);
	ret = mtk_mutex_prepare(mutex);
	if (ret)
		goto err_pm;

	ret = mdp_comp_clocks_on(&mdp->pdev->dev, cmd->comps, cmd->num_comps);
	if (ret)
		goto err_mutex;

	chan = mdp->cmdq_clt[cmd->pp_idx]->chan;
	mdp_arm_gce_watchdog(mdp, &chan, 1);

	if (mdp->twod_eng && mdp->twod_q) {
		struct mdp_cmdq_cmd *cmds[1] = { cmd };

		ret = mdp_twod_submit_cmds(mdp, cmds, 1);
		if (ret < 0) {
			dev_err(&mdp->pdev->dev, "reuse twod submit fail %d!\n", ret);
			goto err_disarm;
		}
	} else {
		dma_sync_single_for_device(gce_dev, cmd->pkt.pa_base,
					   cmd->pkt.cmd_buf_size, DMA_TO_DEVICE);
		ret = mbox_send_message(mdp->cmdq_clt[cmd->pp_idx]->chan, &cmd->pkt);
		if (ret < 0) {
			dev_err(&mdp->pdev->dev, "reuse mbox send fail %d!\n", ret);
			goto err_disarm;
		}
		mbox_client_txdone(mdp->cmdq_clt[cmd->pp_idx]->chan, 0);
	}

	return 0;

err_disarm:
	mdp_disarm_gce_watchdog(mdp);
	mdp_comp_clocks_off(&mdp->pdev->dev, cmd->comps, cmd->num_comps);
err_mutex:
	mtk_mutex_unprepare(mutex);
err_pm:
	pm_runtime_mark_last_busy(gce_dev);
	pm_runtime_put_autosuspend(gce_dev);
	refcount_set(&mdp->job_count, 0);
	return ret;
}
EXPORT_SYMBOL_GPL(mdp_cmdq_reuse);

/* Release a cmd cached for reuse (called by the m2m ctx on geometry change or
 * streamoff, when no job is in flight). */
void mdp_cmdq_reuse_free(struct mdp_cmdq_cmd *cmd)
{
	if (!cmd)
		return;
	mdp_cmd_put_src_dbufs(cmd);	/* no-op: cached cmds never hold the pin */
	kfree(cmd->patch);
	cmd->patch = NULL;
	cmd->patch_n = 0;
	cmdq_pkt_destroy(cmd->mdp->cmdq_clt[cmd->pp_idx], &cmd->pkt);
	kfree(cmd->comps);
	kfree(cmd);
}
EXPORT_SYMBOL_GPL(mdp_cmdq_reuse_free);

/* Destroy a built-but-not-completed packet, mirroring mdp_auto_release_work's
 * cleanup (mutex unprepare + optional clocks_off + pkt destroy + frees). Used
 * only on the multi-job error paths -- a submitted packet is freed by its own
 * completion, never here. */
static void mdp_detile_destroy_cmd(struct mdp_dev *mdp,
				   struct mdp_cmdq_cmd *cmd, bool clocks_were_on)
{
	enum mdp_pipe_id pipe_id = __get_pipe(mdp, cmd->comps[0].public_id);
	struct mtk_mutex *mutex =
		__get_mutex(mdp, &mdp->mdp_data->pipe_info[pipe_id]);

	if (clocks_were_on)
		mdp_comp_clocks_off(&mdp->pdev->dev, cmd->comps, cmd->num_comps);
	mtk_mutex_unprepare(mutex);
	mdp_cmd_put_src_dbufs(cmd);	/* release the imported-source pin, if any */
	kfree(cmd->patch);
	cmd->patch = NULL;
	cmd->patch_n = 0;
	cmdq_pkt_destroy(mdp->cmdq_clt[0], &cmd->pkt);
	kfree(cmd->comps);
	kfree(cmd);
}

/* Destroy every built-but-never-submitted packet of a detile list (the failed
 * build, or the reuse verification's scratch list). Clears the slots so a later
 * sweep of the same array cannot double-free. */
static void mdp_cmdq_destroy_detile_cmds(struct mdp_dev *mdp,
					 struct mdp_cmdq_cmd **cmd, u32 npkts,
					 bool clocks_were_on)
{
	u32 i;

	for (i = 0; i < npkts; i++) {
		if (!cmd[i])
			continue;
		mdp_detile_destroy_cmd(mdp, cmd[i], clocks_were_on);
		cmd[i] = NULL;
	}
}

/* HW-iter knob: detile chunk-configs packed into ONE cmdq packet. Fewer packets
 * = less per-packet build/clocks_on/completion CPU. 1 = one chunk/packet (the
 * proven mdp_cmdq_prepare path). 2 fits SZ_16K (a 14-tile chunk ~= 880 instr,
 * 2048 budget). >2 would need a bigger contiguous pkt alloc -- avoid. */
static int mdp_kd_chunks_per_pkt = 1;
module_param(mdp_kd_chunks_per_pkt, int, 0644);
MODULE_PARM_DESC(mdp_kd_chunks_per_pkt,
		 "mt8183 detile: chunks per cmdq packet (1=safe per-chunk; 2 fits SZ_16K)");

/* Build ONE cmdq packet walking k_in_pkt detile chunk-configs (global chunks
 * [base_chunk, base_chunk+k_in_pkt)). Mirrors mdp_cmdq_prepare but loops the
 * configs into the same pkt, emitting EOC/JUMP once. Each config is a full
 * pipeline pass (init -> frame config -> subframe walk), identical to the
 * 14-subframe chain inside one chunk, so the GCE runs them in sequence via the
 * same mux/mutex/SOF-EOF machinery. comps[]/mutex come from chunk 0 (the pipe is
 * identical across chunks). recompute_chunk fills vpu->config per chunk before
 * it is walked (the pkt copies the register writes, so the buffer is reused). */
static struct mdp_cmdq_cmd *
mdp_cmdq_prepare_multi(struct mdp_dev *mdp, struct mdp_cmdq_param *param,
		       u32 base_chunk, u32 k_in_pkt,
		       void (*recompute_chunk)(struct mdp_vpu_dev *,
					       struct img_ipi_frameparam *, u32))
{
	struct mdp_cmdq_cmd *cmd;
	struct mdp_comp *comps = NULL;
	const int p_id = mdp->mdp_data->mdp_plat_id;
	struct mtk_mutex *mutex = NULL;
	int i, ret = -ECANCELED;
	u32 num_comp = 0, c;
	size_t pkt_sz = (k_in_pkt > 2) ? SZ_64K : SZ_16K;

	cmd = kzalloc(sizeof(*cmd), GFP_KERNEL);
	if (!cmd) {
		ret = -ENOMEM;
		goto err_uninit;
	}
	ret = cmdq_pkt_create(mdp->cmdq_clt[0], &cmd->pkt, pkt_sz);
	if (ret)
		goto err_free_cmd;

	for (c = 0; c < k_in_pkt; c++) {
		struct mdp_path *path;
		struct img_config *config;

		recompute_chunk(&mdp->vpu, param->param, base_chunk + c);
		param->config = mdp->vpu.config;
		config = __get_config_offset(mdp, param, 0);
		if (IS_ERR(config)) {
			ret = PTR_ERR(config);
			goto err_cleanup;
		}
		if (CFG_CHECK(MT8183, p_id)) {
			num_comp = CFG_GET(MT8183, param->config, num_components);
		} else {
			ret = -EINVAL;
			goto err_cleanup;
		}

		path = kzalloc(sizeof(*path), GFP_KERNEL);
		if (!path) {
			ret = -ENOMEM;
			goto err_cleanup;
		}
		path->mdp_dev = mdp;
		path->config = config;
		path->param = param->param;
		for (i = 0; i < param->param->num_outputs; i++) {
			path->bounds[i].left = 0;
			path->bounds[i].top = 0;
			path->bounds[i].width =
				param->param->outputs[i].buffer.format.width;
			path->bounds[i].height =
				param->param->outputs[i].buffer.format.height;
			path->composes[i] = param->composes[i] ?
				param->composes[i] : &path->bounds[i];
		}
		ret = mdp_path_ctx_init(mdp, path);
		if (ret) {
			kfree(path);
			goto err_cleanup;
		}

		if (c == 0) {
			enum mdp_pipe_id pipe_id =
				__get_pipe(mdp, path->comps[0].comp->public_id);

			comps = kcalloc(num_comp, sizeof(*comps), GFP_KERNEL);
			if (!comps) {
				kfree(path);
				ret = -ENOMEM;
				goto err_cleanup;
			}
			mutex = __get_mutex(mdp, &mdp->mdp_data->pipe_info[pipe_id]);
			ret = mtk_mutex_prepare(mutex);
			if (ret) {
				kfree(path);
				goto err_cleanup;
			}
		}

		ret = mdp_path_config(mdp, cmd, path);
		if (ret) {
			kfree(path);
			goto err_cleanup;
		}

		if (c == 0) {
			for (i = 0; i < num_comp; i++) {
				s32 inner = MDP_COMP_NONE;

				if (CFG_CHECK(MT8183, p_id))
					inner = CFG_GET(MT8183, path->config,
							components[i].type);
				if (mdp_cfg_comp_is_dummy(mdp, inner))
					continue;
				memcpy(&comps[i], path->comps[i].comp,
				       sizeof(struct mdp_comp));
			}
		}
		kfree(path);
	}

	cmdq_pkt_eoc(&cmd->pkt);
	cmdq_pkt_jump_rel(&cmd->pkt, CMDQ_INST_SIZE, mdp->cmdq_shift_pa[0]);
	mdp_kd_dump_pkt_instrs(&mdp->pdev->dev, &cmd->pkt, "chunk", base_chunk);
	mdp->cmdq_clt[0]->client.rx_callback = mdp_handle_cmdq_callback;
	cmd->mdp = mdp;
	cmd->user_cmdq_cb = param->cmdq_cb;
	cmd->user_cb_data = param->cb_data;
	cmd->comps = comps;
	cmd->num_comps = num_comp;
	cmd->mdp_ctx = param->mdp_ctx;
	cmd->pp_idx = 0;
	/* Multi-packet detile reuse: mark this packet too (mdp_cmdq_send_detile
	 * checks every one of them and caches the list only if all are marked). */
	if (param->reuse_set)
		mdp_cmdq_mark_reuse(cmd, param);

	return cmd;

err_cleanup:
	if (mutex)
		mtk_mutex_unprepare(mutex);
	kfree(comps);
	cmdq_pkt_destroy(mdp->cmdq_clt[0], &cmd->pkt);
err_free_cmd:
	kfree(cmd);
err_uninit:
	return ERR_PTR(ret);
}

/*
 * Build the ceil(nchunks / mdp_kd_chunks_per_pkt) detile packets into
 * cmd[0..npkts). k==1 uses the proven single-config prepare; k>1 packs k chunk
 * configs into one packet (fewer packets -> less per-packet CPU). Shared by
 * mdp_cmdq_send_detile() and the reuse verification arm, so the build the
 * verification compares against is literally the build the job takes.
 * Packets built before a failure stay in the array for the caller to destroy.
 */
static int mdp_cmdq_build_detile_cmds(struct mdp_dev *mdp,
				      struct mdp_cmdq_param *param, u32 nchunks,
				      void (*recompute_chunk)(struct mdp_vpu_dev *vpu,
							      struct img_ipi_frameparam *p,
							      u32 chunk_idx),
				      struct mdp_cmdq_cmd **cmd, u32 npkts, u32 K)
{
	u32 c;

	for (c = 0; c < npkts; c++) {
		u32 base = c * K;
		u32 k = min(K, nchunks - base);

		if (k == 1) {
			recompute_chunk(&mdp->vpu, param->param, base);
			param->config = mdp->vpu.config;
			cmd[c] = mdp_cmdq_prepare(mdp, param, 0);
		} else {
			cmd[c] = mdp_cmdq_prepare_multi(mdp, param, base, k,
							recompute_chunk);
		}
		if (IS_ERR_OR_NULL(cmd[c]))
			return IS_ERR(cmd[c]) ? PTR_ERR(cmd[c]) : -EINVAL;
		cmd[c]->mdp_ctx = (c == npkts - 1) ? param->mdp_ctx : NULL;
	}

	return 0;
}

/*
 * Async multi-job submit for the mt8183 kernel-direct detile. Builds
 * ceil(nchunks/mdp_kd_chunks_per_pkt) cmdq
 * packet per chunk (recomputing vpu->config per chunk via recompute_chunk; the
 * pkt copies the register writes so the shared config buffer is reused), then
 * submits ALL packets to the single GCE thread, which chains them in submit
 * order -- so chunk k's WROT EOF executes before chunk k+1's RDMA (the
 * inter-chunk DRAM barrier holds without a driver wait). ONE pm_runtime ref +
 * ONE job_count (= nchunks) for the whole frame; only the LAST packet carries
 * mdp_ctx, so exactly one completion (job_count -> 0) runs v4l2_m2m_buf_done.
 * Replaces the per-chunk submit+wait loop, removing (nchunks-1) wait_event
 * round-trips + pm_runtime cycles -- the bulk of the per-frame CPU.
 */
int mdp_cmdq_send_detile(struct mdp_dev *mdp, struct mdp_cmdq_param *param,
			 u32 nchunks,
			 void (*recompute_chunk)(struct mdp_vpu_dev *vpu,
						 struct img_ipi_frameparam *p,
						 u32 chunk_idx))
{
	struct device *dev = &mdp->pdev->dev;
	struct mdp_cmdq_cmd **cmd;
	struct device *gce_dev = mdp->cmdq_clt[0]->chan->mbox->dev;
	struct mbox_chan *chan;
	u32 K = mdp_kd_chunks_per_pkt > 0 ? mdp_kd_chunks_per_pkt : 1;
	u32 npkts = DIV_ROUND_UP(nchunks, K);
	bool all_reusable;
	int i, ret, sent = 0;

	if (atomic_read(&mdp->suspended))
		return -ECANCELED;

	cmd = kcalloc(npkts, sizeof(*cmd), GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;

	refcount_set(&mdp->job_count, npkts);
	pm_runtime_get_sync(gce_dev);

	ret = mdp_cmdq_build_detile_cmds(mdp, param, nchunks, recompute_chunk,
					 cmd, npkts, K);
	if (ret)
		goto err_destroy_built;

	for (i = 0; i < (int)npkts; i++) {
		ret = mdp_comp_clocks_on(dev, cmd[i]->comps, cmd[i]->num_comps);
		if (ret)
			goto err_clocks_off;
	}

	/* All npkts packets are chained on the single GCE thread (cmdq_clt[0]);
	 * arm the watchdog over that one channel. The last packet's completion
	 * (the mdp_ctx one) cancels it via mdp_auto_release_work. A flush on a
	 * wedge re-injects callbacks for every still-busy packet on the thread,
	 * so all npkts decrements run and job_count reaches 0. */
	chan = mdp->cmdq_clt[0]->chan;
	mdp_arm_gce_watchdog(mdp, &chan, 1);

	for (i = 0; i < (int)npkts; i++) {
		dma_sync_single_for_device(gce_dev, cmd[i]->pkt.pa_base,
					   cmd[i]->pkt.cmd_buf_size, DMA_TO_DEVICE);
		ret = mbox_send_message(mdp->cmdq_clt[0]->chan, &cmd[i]->pkt);
		if (ret < 0) {
			dev_err(dev, "mbox send fail %d at pkt %d/%u\n",
				ret, i, npkts);
			goto err_sent_partial;
		}
		mbox_client_txdone(mdp->cmdq_clt[0]->chan, 0);
		sent++;
	}

	/* Hand the packet list to the m2m ctx as a reuse cache -- only when EVERY
	 * packet recorded a complete address-patch table. One unmarkable packet
	 * drops the whole cache and unmarks the marked ones, so no packet is ever
	 * kept alive half-patched (that is how frames 2..N of the first multi-chunk
	 * reuse try came back wrong). */
	if (param->reuse_set && !*param->reuse_set) {
		all_reusable = true;
		for (i = 0; i < (int)npkts; i++)
			if (!cmd[i]->reuse)
				all_reusable = false;
		if (all_reusable) {
			struct mdp_cmdq_reuse_set *set = kzalloc(sizeof(*set),
								 GFP_KERNEL);
			bool complete = false;

			if (set) {
				set->npkts = npkts;
				set->cmds = kcalloc(npkts, sizeof(*set->cmds),
						    GFP_KERNEL);
				set->golden = kcalloc(npkts, sizeof(*set->golden),
						      GFP_KERNEL);
				set->gsz = kcalloc(npkts, sizeof(*set->gsz),
							GFP_KERNEL);
				if (set->cmds && set->golden && set->gsz) {
					memcpy(set->cmds, cmd, npkts * sizeof(*cmd));
					for (i = 0; i < (int)npkts; i++) {
						set->gsz[i] = cmd[i]->pkt.cmd_buf_size;
						set->golden[i] = kmemdup(cmd[i]->pkt.va_base,
									 set->gsz[i],
									 GFP_KERNEL);
						if (!set->golden[i])
							break;
					}
					complete = (i == (int)npkts);
				}
				if (complete) {
					set->nchunks = nchunks;
					set->chunks_per_pkt = K;
					set->live = true;
					*param->reuse_set = set;
				} else {
					/* No golden => no honest verification => no cache.
					 * The packets themselves belong to the job that just
					 * ran (their completions free them), so drop only the
					 * set and its copies. */
					if (set->golden) {
						for (i = 0; i < (int)npkts; i++)
							kfree(set->golden[i]);
						kfree(set->golden);
					}
					kfree(set->gsz);
					kfree(set->cmds);
					kfree(set);
				}
			} else {
				kfree(set);
			}
		} else {
			for (i = 0; i < (int)npkts; i++)
				mdp_cmdq_unmark_reuse(cmd[i]);
		}
	}

	kfree(cmd);
	return 0;

err_clocks_off:
	while (--i >= 0)
		mdp_comp_clocks_off(dev, cmd[i]->comps, cmd[i]->num_comps);
err_destroy_built:
	/* Nothing submitted: destroy every built packet (clocks already off),
	 * drop the pm ref + zero job_count. */
	for (i = 0; i < (int)npkts; i++)
		if (cmd[i])
			mdp_detile_destroy_cmd(mdp, cmd[i], false);
	pm_runtime_mark_last_busy(gce_dev);
	pm_runtime_put_autosuspend(gce_dev);
	refcount_set(&mdp->job_count, 0);
	kfree(cmd);
	return ret;

err_sent_partial:
	/* Rare. Packets [0,sent) are live on the GCE and self-clean via their
	 * completions (each decrements job_count). Destroy the unsent [sent,N)
	 * (clocks were on) and decrement job_count for each; whichever decrement
	 * (a completion or ours) reaches 0 drops the pm ref + wakes the wq. The
	 * mdp_ctx packet is the unsent last one, so no completion runs buf_done --
	 * device_run's worker_end does buf_done(ERROR). */
	for (i = sent; i < (int)npkts; i++) {
		mdp_detile_destroy_cmd(mdp, cmd[i], true);
		if (refcount_dec_and_test(&mdp->job_count)) {
			mdp_disarm_gce_watchdog(mdp);
			pm_runtime_mark_last_busy(gce_dev);
			pm_runtime_put_autosuspend(gce_dev);
			wake_up(&mdp->callback_wq);
		}
	}
	kfree(cmd);
	return ret;
}
EXPORT_SYMBOL_GPL(mdp_cmdq_send_detile);

/* Free a cached (or scratch) detile packet list. @set->live distinguishes the
 * two: a cached list's packets already ran their completion (mutex unprepared,
 * clocks off, kept alive by cmd->reuse), a scratch list's were never submitted
 * and still hold the mtk_mutex_prepare() the builder took. */
void mdp_cmdq_reuse_set_free(struct mdp_dev *mdp, struct mdp_cmdq_reuse_set *set)
{
	u32 i;

	if (!set)
		return;
	if (set->cmds) {
		for (i = 0; i < set->npkts; i++) {
			if (!set->cmds[i])
				continue;
			if (set->live)
				mdp_cmdq_reuse_free(set->cmds[i]);
			else
				mdp_detile_destroy_cmd(mdp, set->cmds[i], false);
			set->cmds[i] = NULL;
		}
		kfree(set->cmds);
		set->cmds = NULL;
	}
	/* The golden copies ride with the set, never with the packets. */
	if (set->golden) {
		for (i = 0; i < set->npkts; i++)
			kfree(set->golden[i]);
		kfree(set->golden);
		set->golden = NULL;
	}
	kfree(set->gsz);
	set->gsz = NULL;
	kfree(set);
}
EXPORT_SYMBOL_GPL(mdp_cmdq_reuse_set_free);

/* The honest self-check, and the reason the board round's verify could not be
 * trusted: compare a patched packet with the bytes the CACHING job itself built
 * (@golden, taken before any patch), expecting each RECORDED address word to have
 * moved by exactly this submission's base delta and every other word to be
 * untouched. A mismatch is therefore a wrong patch -- either a word moved that no
 * scan recorded, or a recorded word did not move (e.g. a delta applied twice).
 * Comparing two BUILDS instead (what this used to do) cannot tell those apart from
 * a second build that configured the path differently, which is exactly the 130
 * identical -EBADMSG lines with 0 "refuse" lines that the first board round
 * produced.
 *
 * Returns -1 when the packet is exactly golden+delta, otherwise the byte offset of
 * the first word that is not, as a long >= 0; -2 for a size/pointer problem. */
static long mdp_cmdq_verify_patch_pkt(const struct mdp_cmdq_cmd *cmd,
				      const void *golden, size_t gsz,
				      const struct mdp_patch_base *from,
				      const struct mdp_patch_base *to,
				      bool last_pkt)
{
	const u32 *g = golden;
	const u32 *v = cmd->pkt.va_base;
	size_t n_instr, i;
	u32 k;

	if (!g || !v || gsz != cmd->pkt.cmd_buf_size || (gsz % 8))
		return -2;

	n_instr = gsz / 8;		/* 8 bytes / GCE instruction */
	for (i = 0; i < n_instr; i++) {
		u32 exp0 = g[2 * i];
		u32 exp1 = g[2 * i + 1];

		/* The GCE chain link of a packet that is not the list's last one is
		 * written by the cmdq mailbox, not by us (see the note in
		 * mdp_cmdq_reuse_verify()); whether @golden was snapshotted before or
		 * after the mailbox's tx work ran is not something this driver may
		 * assume, so the word is not ours to compare. */
		if (!last_pkt && i + 1 == n_instr)
			break;

		for (k = 0; k < cmd->patch_n; k++) {
			if (cmd->patch[k].off != (u32)(8 * i))
				continue;
			if (g[2 * i])	/* an unused (0) plane stays 0 */
				exp0 += mdp_patch_delta(&cmd->patch[k], from, to);
			break;
		}
		if (v[2 * i] != exp0 || v[2 * i + 1] != exp1)
			return (long)(8 * i) / 4;	/* first differing WORD index */
	}

	return -1;
}

/*
 * The first reuse of a shape proves the patch, once, with two arms that answer
 * different questions:
 *
 *  (a) PATCH vs GOLDEN (always, no build): each packet must equal the bytes the
 *      caching job itself built (@golden) except at exactly the recorded address
 *      words, which must have moved by exactly this submission's base deltas. A
 *      mismatch here is a wrong patch: a word moved that no scan recorded, or a
 *      recorded word that did not move.
 *  (b) PATCH vs FRESH BUILD (mdp_kd_pktreuse_verify, default on): the patched list
 *      must also equal a build of THIS job made with THIS job's own mdp_cmdq_param.
 *      This is what catches an address write the scan never recorded (the packet
 *      would keep the previous frame's iova, which (a) cannot see).
 *
 * Arm (b) alone was the first board round's mistake: it conflated "the patch is
 * wrong" with "the second build configured the path differently", and produced 130
 * identical -EBADMSG lines with 0 "refuse" lines -- the scratch build is made from
 * the caller's mdp_cmdq_param, so anything the caller did not fill in (see
 * mdp_m2m_device_run: config, ccm, rsz_table, rsz_kd) makes it a different job.
 * Both arms patch the list themselves; on any error the caller drops the cache.
 */
static int mdp_cmdq_reuse_verify(struct mdp_dev *mdp, struct mdp_cmdq_reuse_set *set,
				 struct mdp_cmdq_param *param,
				 const struct mdp_patch_base *to,
				 void (*recompute_chunk)(struct mdp_vpu_dev *vpu,
							  struct img_ipi_frameparam *p,
							  u32 chunk_idx))
{
	struct device *dev = &mdp->pdev->dev;
	u32 K = mdp_kd_chunks_per_pkt > 0 ? mdp_kd_chunks_per_pkt : 1;
	struct mdp_cmdq_param build_param;
	struct mdp_cmdq_cmd **scratch;
	struct mdp_patch_base *from;
	u32 npkts = set->npkts, i;
	long bad;
	int ret = 0;

	from = kcalloc(npkts, sizeof(*from), GFP_KERNEL);
	if (!from)
		return -ENOMEM;
	for (i = 0; i < npkts; i++) {
		from[i] = set->cmds[i]->base;
		mdp_cmdq_patch_pkt(set->cmds[i], to);
	}

	for (i = 0; i < npkts; i++) {
		bad = mdp_cmdq_verify_patch_pkt(set->cmds[i],
					      set->golden ? set->golden[i] : NULL,
					      set->gsz ? set->gsz[i] : 0,
					      &from[i], to, i + 1 == npkts);
		if (bad == -1)
			continue;
		if (bad >= 0) {
			/* pkt.va_base and the golden copy are void*; both are read as
			 * u32 words here (the GCE instruction is two 32-bit words). */
			const u32 *pv = set->cmds[i]->pkt.va_base;
			const u32 *gv = set->golden ? set->golden[i] : NULL;

			dev_err(dev,
				"MDPKD-REUSE-PATCH pkt %u/%u word %ld: patched %#x/%#x golden %#x/%#x (src %#x->%#x,%#x->%#x dst %#x->%#x, %u recorded) -- not reusing this shape\n",
				i, npkts, bad, pv[bad], pv[bad + 1],
				gv ? gv[bad] : 0, gv ? gv[bad + 1] : 0,
				from[i].src[0], to->src[0], from[i].src[1], to->src[1],
				from[i].dst[0], to->dst[0], set->cmds[i]->patch_n);
		} else {
			dev_err(dev,
				"MDPKD-REUSE-PATCH pkt %u/%u: golden size %zu vs packet %zu (or a null pointer) -- not reusing this shape\n",
				i, npkts, set->gsz ? set->gsz[i] : 0,
				set->cmds[i]->pkt.cmd_buf_size);
		}
		ret = -EBADMSG;
		goto out;
	}

	if (!mdp_kd_pktreuse_verify)
		goto out;
	if (!recompute_chunk) {
		ret = -EINVAL;
		goto out;
	}

	scratch = kcalloc(npkts, sizeof(*scratch), GFP_KERNEL);
	if (!scratch) {
		ret = -ENOMEM;
		goto out;
	}
	/* Never let the scratch build mark itself into the cache. */
	build_param = *param;
	build_param.reuse_slot = NULL;
	build_param.reuse_set = NULL;
	ret = mdp_cmdq_build_detile_cmds(mdp, &build_param, set->nchunks,
					 recompute_chunk, scratch, npkts, K);
	if (ret) {
		dev_warn(dev,
			 "MDPKD-REUSE-VERIFY pkt build failed %d -- not reusing this shape\n",
			 ret);
		mdp_cmdq_destroy_detile_cmds(mdp, scratch, npkts, false);
		kfree(scratch);
		goto out;
	}
	for (i = 0; i < npkts; i++) {
		struct mdp_cmdq_cmd *a = set->cmds[i], *b = scratch[i];
		const u32 *av = a->pkt.va_base, *bv = b->pkt.va_base;
		u32 ninstr = a->pkt.cmd_buf_size / CMDQ_INST_SIZE;
		u32 w = 0;

		if (a->pkt.cmd_buf_size != b->pkt.cmd_buf_size) {
			dev_err(dev,
				"MDPKD-REUSE-VERIFY pkt %u/%u size %zu != fresh-build %zu -- not reusing this shape\n",
				i, npkts, a->pkt.cmd_buf_size, b->pkt.cmd_buf_size);
			ret = -EBADMSG;
			break;
		}
		/*
		 * The last instruction of every packet but the last is NOT ours: when a
		 * packet is appended to a thread that already has one, the cmdq mailbox
		 * rewrites the previous packet's final instruction in place --
		 * cmdq_task_insert_into_thread() stores
		 * (u64)CMDQ_JUMP_BY_PA << 32 | gce_addr, i.e. ctrl 0x10000001 (GCE JUMP,
		 * "jump by PA") and value = the next packet's converted PA, in
		 * drivers/mailbox/mtk-cmdq-mailbox.c:255-270, cmdq_task_insert_into_thread();
		 * CMDQ_JUMP_BY_PA 0x10000001 is defined at
		 * drivers/mailbox/mtk-cmdq-mailbox.c:67.
		 * Our cached packets were submitted (so they carry that link); the scratch
		 * list never went through the mailbox, so its tail still holds what the
		 * builder left -- cmdq_pkt_jump_rel(CMDQ_INST_SIZE) at
		 * drivers/media/platform/mediatek/mdp3/mtk-mdp3-cmdq.c:2175
		 * (mdp_cmdq_prepare_multi; the K==1 builder writes the same tail at
		 * drivers/media/platform/mediatek/mdp3/mtk-mdp3-cmdq.c:1753 --
		 * mdp_cmdq_prepare), ctrl 0x10000000 / value 8. Comparing it is what
		 * produced the first board round's 130 identical
		 * "differs at word 1690: reused 0xf7be4000/0x10000001 fresh-build
		 * 0x8/0x10000000 (size 6768/6768)" lines with 0 refuse lines: word 1690 is
		 * the value half of instruction 845, the last of a 6768-byte / 846-instruction
		 * packet, and 0xf7be4000 is the NEXT PACKET'S address, not a register value.
		 * The link belongs to the mailbox, so the compare skips it (the last
		 * packet's tail is left in: nothing follows it, so the mailbox never wrote
		 * it and both builds must agree on it).
		 */
		for (w = 0; w < ninstr; w++) {
			if (w + 1 == ninstr && i + 1 < npkts)
				continue;
			if (av[2 * w] != bv[2 * w] || av[2 * w + 1] != bv[2 * w + 1])
				break;
		}
		if (w >= ninstr)
			continue;
		dev_err(dev,
			"MDPKD-REUSE-VERIFY pkt %u/%u differs at word %u (instr %u of %u): reused %#x/%#x fresh-build %#x/%#x (size %zu/%zu) -- not reusing this shape\n",
			i, npkts, 2 * w, w, ninstr, av[2 * w], av[2 * w + 1],
			bv[2 * w], bv[2 * w + 1],
			a->pkt.cmd_buf_size, b->pkt.cmd_buf_size);
		ret = -EBADMSG;
		break;
	}
	mdp_cmdq_destroy_detile_cmds(mdp, scratch, npkts, false);
	kfree(scratch);

out:
	kfree(from);
	return ret;
}

/* Undo the chain link of the packet's last submission. The mailbox turns the final
 * jump of a queued packet into a jump to the packet queued behind it. Left in a
 * cached packet, it sends the GCE on to the next packet before that one is queued
 * again, whenever the GCE catches up with the submitter; the mailbox then finds its
 * list empty and stops the thread inside a packet, and the frame never ends. */
static void mdp_cmdq_unlink_pkt(struct mdp_cmdq_cmd *cmd, u8 shift)
{
	u32 *tail = cmd->pkt.va_base + cmd->pkt.cmd_buf_size - CMDQ_INST_SIZE;

	if ((tail[1] >> 24) != CMDQ_CODE_JUMP)
		return;
	/* as cmdq_pkt_finalize() leaves it: a relative jump to the packet's end */
	tail[0] = CMDQ_JUMP_PASS >> shift;
	tail[1] = CMDQ_CODE_JUMP << 24;
}

/*
 * Re-submit a cached detile packet list: patch the plane addresses of every
 * packet onto the new buffers and chain the whole list on the single GCE thread,
 * skipping mdp_vpu_process and all nchunks chunk recomputes + packet builds.
 * Mirrors mdp_cmdq_send_detile()'s submit tail exactly -- ONE pm ref, ONE
 * job_count (= npkts), clocks on for every packet before the first doorbell, the
 * watchdog on the one channel, mdp_ctx on the last packet only so exactly one
 * completion runs v4l2_m2m_buf_done -- and the per-packet mutex/clocks bookkeeping
 * is re-taken here because each completion drops them.
 *
 * The first reuse of a shape runs mdp_cmdq_reuse_verify() -- the golden/patch check
 * plus the fresh-build check (mdp_kd_pktreuse_verify) -- and only then submits; a
 * mismatch (-EBADMSG) makes the caller drop the cache and rebuild every frame, as it
 * does today, and blacklist the shape (mdp_kd_reuse_blacklist in mtk-mdp3-m2m.c) so
 * a broken shape costs ONE rebuild instead of a rebuild-plus-verify every frame.
 *
 * On any error the caller must free the cache (mdp_cmdq_reuse_set_free()), which
 * the m2m side takes only after job_count drains, so no live packet is freed.
 */
int mdp_cmdq_reuse_detile(struct mdp_dev *mdp, struct mdp_cmdq_reuse_set *set,
			  struct mdp_cmdq_param *param,
			  void (*recompute_chunk)(struct mdp_vpu_dev *vpu,
						  struct img_ipi_frameparam *p,
						  u32 chunk_idx))
{
	struct device *dev = &mdp->pdev->dev;
	struct device *gce_dev = mdp->cmdq_clt[0]->chan->mbox->dev;
	struct mbox_chan *chan;
	u32 K = mdp_kd_chunks_per_pkt > 0 ? mdp_kd_chunks_per_pkt : 1;
	struct mdp_patch_base to;
	u32 i, j, npkts;
	int ret, sent = 0;

	if (!set || !set->live || !set->cmds || !set->npkts)
		return -EINVAL;
	if (set->chunks_per_pkt != K)
		return -EINVAL;	/* the knob moved under the cache: rebuild */
	if (!set->golden)
		return -EINVAL;	/* no golden copies => no honest check => no reuse */
	if (atomic_read(&mdp->suspended))
		return -ECANCELED;

	npkts = set->npkts;
	mdp_patch_base_get(&to, param->param);

	if (!set->verified) {
		ret = mdp_cmdq_reuse_verify(mdp, set, param, &to, recompute_chunk);
		if (ret)
			return ret;
		set->verified = true;
	} else {
		for (i = 0; i < npkts; i++)
			mdp_cmdq_patch_pkt(set->cmds[i], &to);
	}

	/* Re-pin the imported SOURCE mappings for THIS job (the SVPP2 MDP_RDMA
	 * use-after-unmap iommu-fault fix): the cached packets now point at the new
	 * buffers, so drop the refs the previous submit took and take refs on these
	 * dma_bufs, held on the last packet (the one that finalises the job and whose
	 * destroy at invalidate drops them). Swapping them here is safe because the
	 * caller has already waited for job_count to drain: no packet of this list is
	 * live on the GCE, and the pin is taken before the first doorbell below. */
	mdp_cmd_put_src_dbufs(set->cmds[npkts - 1]);
	for (i = 0; i < param->src_dbuf_n && i < IMG_MAX_PLANES; i++) {
		if (param->src_dbuf[i]) {
			get_dma_buf(param->src_dbuf[i]);
			set->cmds[npkts - 1]->src_dbuf[
				set->cmds[npkts - 1]->src_dbuf_n++] = param->src_dbuf[i];
		}
	}

	refcount_set(&mdp->job_count, npkts);
	pm_runtime_get_sync(gce_dev);

	for (i = 0; i < npkts; i++) {
		struct mdp_cmdq_cmd *c = set->cmds[i];
		enum mdp_pipe_id pipe_id = __get_pipe(mdp, c->comps[0].public_id);
		struct mtk_mutex *mutex =
			__get_mutex(mdp, &mdp->mdp_data->pipe_info[pipe_id]);

		c->mdp_ctx = (i == npkts - 1) ? param->mdp_ctx : NULL;
		mdp_cmdq_unlink_pkt(c, mdp->cmdq_shift_pa[0]);
		ret = mtk_mutex_prepare(mutex);
		if (ret) {
			dev_err(dev, "reuse: mutex prepare fail %d at pkt %u\n",
				ret, i);
			for (j = 0; j < i; j++) {
				mdp_detile_destroy_cmd(mdp, set->cmds[j], true);
				set->cmds[j] = NULL;
			}
			pm_runtime_mark_last_busy(gce_dev);
			pm_runtime_put_autosuspend(gce_dev);
			refcount_set(&mdp->job_count, 0);
			return ret;
		}
		ret = mdp_comp_clocks_on(dev, c->comps, c->num_comps);
		if (ret) {
			dev_err(dev, "reuse: clocks on fail %d at pkt %u\n", ret, i);
			mtk_mutex_unprepare(mutex);
			for (j = 0; j < i; j++) {
				mdp_detile_destroy_cmd(mdp, set->cmds[j], true);
				set->cmds[j] = NULL;
			}
			pm_runtime_mark_last_busy(gce_dev);
			pm_runtime_put_autosuspend(gce_dev);
			refcount_set(&mdp->job_count, 0);
			return ret;
		}
	}

	chan = mdp->cmdq_clt[0]->chan;
	mdp_arm_gce_watchdog(mdp, &chan, 1);

	for (i = 0; i < npkts; i++) {
		dma_sync_single_for_device(gce_dev, set->cmds[i]->pkt.pa_base,
					   set->cmds[i]->pkt.cmd_buf_size,
					   DMA_TO_DEVICE);
		ret = mbox_send_message(mdp->cmdq_clt[0]->chan, &set->cmds[i]->pkt);
		if (ret < 0) {
			dev_err(dev, "reuse mbox send fail %d at pkt %u/%u\n",
				ret, i, npkts);
			goto err_sent_partial;
		}
		mbox_client_txdone(mdp->cmdq_clt[0]->chan, 0);
		sent++;
	}

	return 0;

err_sent_partial:
	for (i = sent; i < npkts; i++) {
		mdp_detile_destroy_cmd(mdp, set->cmds[i], true);
		set->cmds[i] = NULL;
		if (refcount_dec_and_test(&mdp->job_count)) {
			mdp_disarm_gce_watchdog(mdp);
			pm_runtime_mark_last_busy(gce_dev);
			pm_runtime_put_autosuspend(gce_dev);
			wake_up(&mdp->callback_wq);
		}
	}
	return ret;
}
EXPORT_SYMBOL_GPL(mdp_cmdq_reuse_detile);

/* =====================================================================
 * mdp_step0_* -- the 2D core's step-0 GCE dispatch bench.
 *
 * It budgets
 * the ring
 * path's submit hops against the appended-packet per-job time and its
 * idle-thread hops against the untraced send -> callback time. Three numbers,
 * nothing else:
 *
 *   appended -- k DISTINCT PREBUILT packets under ONE job count and ONE
 *     pm_runtime reference, with the comp clock and the pipe mutex held across
 *     the whole run, sent back to back on one GCE thread and the watchdog armed
 *     ONCE after the last send: mdp_cmdq_send_detile()'s shape. The first send
 *     meets an idle thread, the rest are appends, so the inter-completion gaps
 *     are the append hops (thread suspend + its two register reads, the cache
 *     sync over the previous packet, the CURR_ADDR re-fetch) and total/k is the
 *     appended-packet per-job time.
 *   idle -- the same with k = 1, which is the untraced send -> callback time the
 *     quantum is anchored on, plus the callback -> release-work hop (the
 *     irq_work/kworker hop) and the CPU + hard-IRQ-ness of the completion path.
 *   both arms with mdp_step0_writes varied -- per-write register cost, so
 *     N x c_reg is readable off the pair; each write is one whole-word GCE
 *     instruction.
 *
 * Packet content is deliberately NOT engine work: each packet writes the
 * pattern 0x5A000000 + (packet << 8) + write into MDP_RDMA_SRC_BASE_0/END_0/
 * SRC_BASE_1/END_1 of one MDP RDMA component. config_rdma_frame() re-programs
 * all four on every subsequent job, so a run leaves no residue (and the bench
 * zeroes them on the way out anyway), and the value the last packet wrote is
 * read back CPU-side while the bench still holds the clock -- proof the GCE
 * really executed the stream rather than merely retiring the thread.
 *
 * Default OFF and unreachable unless armed: mdp_step0_enable must be Y, and a
 * run still has to be kicked explicitly. Every production cmd leaves step0
 * NULL, so the shipping submit and completion paths pay one NULL test each.
 * A run REFUSEs unless no other MDP3 context is open -- the GCE watchdog it
 * arms WARM_RESETs every RDMA/WROT engine, so a concurrent job would be reset
 * by this bench's timeout -- and unless no job is in flight and the device is
 * not suspended; it holds mdp->job_lock for its whole run so no real submit
 * starts underneath it. Board runner: mediatek/software/tests/
 * mtk-mdp3-step0-bench.sh.
 */
#define MDP_STEP0_TAG		"MDPSTEP0"
#define MDP_STEP0_KMAX		200
#define MDP_STEP0_WMAX		64
#define MDP_STEP0_REPSMAX	64
#define MDP_STEP0_WAIT_MS	2000
/* The forced-completion flush must be bounded, and the bound is in MICROCSECONDS:
 * cmdq_mbox_flush()'s not-in-WFE path ends in
 * readl_poll_timeout_atomic(thread->base + CMDQ_THR_ENABLE_TASK, enable,
 * enable == 0, 1, timeout) (drivers/mailbox/mtk-cmdq-mailbox.c:604), and
 * include/linux/iopoll.h:204 says of that argument "0 means never timeout" --
 * an atomic (busy, no sleep) poll that then never expires on a thread running a
 * packet that never ends -- which is what wedged the first device round. 200 ms
 * is two orders above a healthy MT8183 completion and still well under the
 * watchdog. */
#define MDP_STEP0_FLUSH_US	200000UL
#define MDP_STEP0_FLUSH_MS	200

static bool mdp_step0_enable;
module_param(mdp_step0_enable, bool, 0644);
MODULE_PARM_DESC(mdp_step0_enable,
		 "arm the step-0 GCE dispatch bench (default 0; nothing runs unless this is Y AND a kick is written)");

static int mdp_step0_writes = 4;
module_param(mdp_step0_writes, int, 0644);
MODULE_PARM_DESC(mdp_step0_writes,
		 "whole-word GCE register writes per packet, 1..64 (default 4) -- vary it to price c_reg");

static int mdp_step0_timeout_ms;
module_param(mdp_step0_timeout_ms, int, 0644);
MODULE_PARM_DESC(mdp_step0_timeout_ms,
		 "per-rep completion bound for the step-0 bench in ms (0 = 2000)");

/* The run does NOT happen in the module parameter's .set: param_attr_store()
 * holds the module mutex across the callback, so running the bench there blocks
 * every sysfs reader of every mtk_mdp3 parameter. Measured on
 * an MT8183 Chromebook with this hook: the runner's own `cat
 * /sys/module/mtk_mdp3/parameters/mdp_step0_enable` sat in D for 122 s+ and the
 * kernel named the runner (state R, inside the kick) as the mutex owner. The
 * store now validates and queues; a work item runs the bench. system_unbound_wq
 * rather than a private workqueue because the hook is default-off debug code and
 * must not reserve a workqueue for the module's lifetime, and because an unbound
 * wq with many workers means a bad run cannot starve a shared one.
 *
 * busy is the re-kick guard and the runner's wait handle; done counts finished
 * runs of any outcome and is bumped BEFORE busy is cleared, so a runner that sees
 * busy==0 is guaranteed to see this run's contribution to done. */
static atomic_t mdp_step0_busy = ATOMIC_INIT(0);
static int mdp_step0_busy_val;
static int mdp_step0_done_val;
module_param_named(mdp_step0_busy, mdp_step0_busy_val, int, 0444);
MODULE_PARM_DESC(mdp_step0_busy,
		 "1 while a step-0 run is executing (it runs on a workqueue, not in the kick)");
module_param_named(mdp_step0_done, mdp_step0_done_val, int, 0444);
MODULE_PARM_DESC(mdp_step0_done,
		 "count of step-0 runs that have finished, whatever the outcome");

/* The validated request, read by the worker. Written only while busy != 0, so one
 * run is in flight and no lock is needed to read it back. */
static char mdp_step0_req_arm[16];
static u32 mdp_step0_req_k, mdp_step0_req_reps;

static const u32 mdp_step0_wlist[] = {
	MDP_RDMA_SRC_BASE_0,
	MDP_RDMA_SRC_END_0,
	MDP_RDMA_SRC_BASE_1,
	MDP_RDMA_SRC_END_1,
};
#define MDP_STEP0_NREG	ARRAY_SIZE(mdp_step0_wlist)

/* Unique per (packet, write) within the clamped k/writes ranges. */
static u32 mdp_step0_pat(u32 pkt, u32 w)
{
	return 0x5A000000u + (pkt << 8) + w;
}

static struct mdp_comp *mdp_step0_pick_comp(struct mdp_dev *mdp)
{
	int i;

	for (i = 0; i < MDP_MAX_COMP_COUNT; i++) {
		struct mdp_comp *comp = mdp->comp[i];

		if (comp && comp->mdp_dev && comp->regs && comp->comp_dev &&
		    comp->type == MDP_COMP_TYPE_RDMA)
			return comp;
	}
	return NULL;
}

static bool mdp_step0_all_cb(struct mdp_step0_slot *slots, u32 k)
{
	u32 i;

	for (i = 0; i < k; i++)
		if (!smp_load_acquire(&slots[i].got_cb))
			return false;
	return true;
}

/* in-place insertion sort (n is reps or k, both clamped small) + percentiles.
 * The spec asks for p50 AND p99;
 * p90 is kept because a 20-rep arm's p99 is its max. */
static void mdp_step0_stats(u64 *v, u32 n, u64 *p50, u64 *p90, u64 *p99,
			    u64 *pmin, u64 *pmax)
{
	u32 i, j;
	u64 t;

	if (!n) {
		*p50 = *p90 = *p99 = *pmin = *pmax = 0;
		return;
	}
	for (i = 1; i < n; i++) {
		t = v[i];
		j = i;
		while (j > 0 && v[j - 1] > t) {
			v[j] = v[j - 1];
			j--;
		}
		v[j] = t;
	}
	*pmin = v[0];
	*pmax = v[n - 1];
	*p50 = v[n / 2];
	*p90 = v[min_t(u32, n - 1, (n * 9) / 10)];
	*p99 = v[min_t(u32, n - 1, (n * 99) / 100)];
}

/* One packet of the bench's own: a comp copy for the release path's pipe/clock
 * teardown, and @writes whole-word writes of this packet's pattern. The
 * pipe-mutex prepare the packet's own completion will undo happens here, as
 * mdp_cmdq_prepare() does for a real job. Frees everything on failure. */
static struct mdp_cmdq_cmd *mdp_step0_build(struct mdp_dev *mdp,
					    struct mdp_comp *base,
					    struct mtk_mutex *mutex,
					    struct mdp_step0_slot *slot,
					    u32 idx, u32 writes,
					    u32 *exp_val, bool *touched,
					    int *err)
{
	struct mdp_cmdq_cmd *cmd;
	struct mdp_comp *comps;
	u32 w;
	int ret;

	cmd = kzalloc(sizeof(*cmd), GFP_KERNEL);
	if (!cmd) {
		*err = -ENOMEM;
		return NULL;
	}
	cmd->mdp = mdp;
	cmd->pp_idx = 0;
	cmd->step0 = slot;
	INIT_WORK(&cmd->step0_work, mdp_step0_release_work);
	/* The one production step this bench was missing, and the only asymmetry
	 * between its send path and mdp_cmdq_build_cmd()'s. The mailbox core asks
	 * the CLIENT who owns the completion, at IRQ time and with no warning when
	 * the answer is nobody: mbox_chan_received_data(),
	 * drivers/mailbox/mailbox.c:149-153, is `if (chan->cl->rx_callback)
	 * chan->cl->rx_callback(chan->cl, mssg);`. The cmdq helper never fills it
	 * -- cmdq_mbox_create(), drivers/soc/mediatek/mtk-cmdq-helper.c:113-137,
	 * sets only dev / tx_block / knows_txdone -- and mdp3 assigns it per submit
	 * at mtk-mdp3-cmdq.c:1891 and :2295, so every real job re-arms it and a
	 * bench-only board (the runner insists on NO_MDP_USERS) has never executed
	 * either line. That is why EOC fired, cmdq_thread_irq_handler() matched the
	 * task and cmdq_task_exec_done() ran, and mdp_handle_cmdq_callback() was
	 * still never entered: ncb=0 nwork=0 with the packet demonstrably
	 * executing, in all three device rounds. Assign it exactly where
	 * production does. It is left armed on teardown, which is the state
	 * production itself leaves behind after any job.
	 */
	mdp->cmdq_clt[0]->client.rx_callback = mdp_handle_cmdq_callback;

	ret = cmdq_pkt_create(mdp->cmdq_clt[0], &cmd->pkt, SZ_16K);
	if (ret) {
		kfree(cmd);
		*err = ret;
		return NULL;
	}
	comps = kmemdup(base, sizeof(*comps), GFP_KERNEL);
	if (!comps) {
		cmdq_pkt_destroy(mdp->cmdq_clt[0], &cmd->pkt);
		kfree(cmd);
		*err = -ENOMEM;
		return NULL;
	}
	cmd->comps = comps;
	cmd->num_comps = 1;

	for (w = 0; w < writes; w++) {
		u32 reg = w % MDP_STEP0_NREG;

		MM_REG_WRITE(cmd, base->subsys_id, base->reg_base,
			     mdp_step0_wlist[reg], mdp_step0_pat(idx, w));
		if (exp_val) {
			exp_val[reg] = mdp_step0_pat(idx, w);
			touched[reg] = true;
		}
	}
	/* No build-error check here on purpose: MM_REG_WRITE() discards the
	 * builder's return, exactly as the production build path does, and this
	 * packet cannot overflow its SZ_16K budget -- at most MDP_STEP0_WMAX (64)
	 * whole-word writes, two words each. */
	/* Close the packet the way every production packet is closed: an EOC with
	 * the IRQ enable, then the jump that retires the packet
	 * (cmdq_pkt_eoc()/cmdq_pkt_jump_rel() at mtk-mdp3-cmdq.c:1835-1836 in
	 * mdp_cmdq_prepare() and :2257-2258 in the detile builder; see also
	 * cmdq_pkt_finalize() in drivers/soc/mediatek/mtk-cmdq-helper.c:574 --
	 * "insert EOC and generate IRQ for each command iteration"). Without the
	 * EOC the GCE performs the writes and never raises the completion
	 * interrupt: no rx_callback, so got_cb stays false, the rep never prints,
	 * and the forced flush below polls a thread that never reaches WFE. That
	 * is the defect that wedged the first device round. Unlike production,
	 * which discards these two returns, the bench checks them -- a packet it
	 * could not close is not a packet worth timing. */
	ret = cmdq_pkt_eoc(&cmd->pkt);
	if (ret) {
		cmdq_pkt_destroy(mdp->cmdq_clt[0], &cmd->pkt);
		kfree(comps);
		kfree(cmd);
		*err = ret;
		return NULL;
	}
	ret = cmdq_pkt_jump_rel(&cmd->pkt, CMDQ_INST_SIZE,
			       mdp->cmdq_shift_pa[0]);
	if (ret) {
		cmdq_pkt_destroy(mdp->cmdq_clt[0], &cmd->pkt);
		kfree(comps);
		kfree(cmd);
		*err = ret;
		return NULL;
	}
	ret = mtk_mutex_prepare(mutex);
	if (ret) {
		cmdq_pkt_destroy(mdp->cmdq_clt[0], &cmd->pkt);
		kfree(comps);
		kfree(cmd);
		*err = ret;
		return NULL;
	}
	*err = 0;
	return cmd;
}

static int mdp_step0_run_arm(struct mdp_dev *mdp, const char *arm, u32 k,
			     u32 reps, u32 writes)
{
	struct device *dev = &mdp->pdev->dev;
	struct device *gce_dev = mdp->cmdq_clt[0]->chan->mbox->dev;
	struct mbox_chan *chan = mdp->cmdq_clt[0]->chan;
	struct mdp_cmdq_cmd **cmds = NULL;
	struct mdp_step0_slot *slots = NULL;
	struct mdp_comp *base;
	struct mtk_mutex *mutex;
	u64 *tot = NULL, *perjob = NULL, *gap = NULL;
	u64 tp50, tp90, tp99, tmin, tmax, jp50, jp90, jp99, jmin, jmax;
	u32 exp_val[MDP_STEP0_NREG];
	bool touched[MDP_STEP0_NREG];
	u32 r, i, w, nbad = 0, ncb, nwork, nmon = 0;
	unsigned long left;
	/* Whole-run backstop. Every rep is already bounded (the completion timeout
	 * plus the flush bound above), but the first device round taught the hard
	 * lesson that a run with no bound inside the driver outlives every timeout
	 * anyone sets elsewhere -- the board-side runner sat there 47 minutes
	 * because mbox_flush() had been handed 0. If the budget is gone, the arm
	 * stops and says which rep it stopped at rather than spinning forever. */
	const unsigned int budget_ms =
		(reps + 1) * (MDP_STEP0_WAIT_MS + MDP_STEP0_FLUSH_MS + 2000) + 10000;
	unsigned long run_deadline = jiffies + msecs_to_jiffies(budget_ms);
	int ret = 0, tick;

	base = mdp_step0_pick_comp(mdp);
	if (!base) {
		dev_err(dev, MDP_STEP0_TAG " REFUSE no-rdma-comp\n");
		return -ENODEV;
	}
	mutex = __get_mutex(mdp,
			    &mdp->mdp_data->pipe_info[__get_pipe(mdp, base->public_id)]);
	if (!mutex) {
		dev_err(dev, MDP_STEP0_TAG " REFUSE no-mutex pipe=%d\n",
			__get_pipe(mdp, base->public_id));
		return -ENODEV;
	}

	slots = kcalloc(k, sizeof(*slots), GFP_KERNEL);
	cmds = kcalloc(k, sizeof(*cmds), GFP_KERNEL);
	tot = kcalloc(reps, sizeof(*tot), GFP_KERNEL);
	perjob = kcalloc(reps, sizeof(*perjob), GFP_KERNEL);
	gap = kcalloc(max_t(u32, k - 1, 1), sizeof(*gap), GFP_KERNEL);
	if (!slots || !cmds || !tot || !perjob || !gap) {
		kfree(gap); kfree(perjob); kfree(tot); kfree(cmds); kfree(slots);
		return -ENOMEM;
	}

	for (r = 0; r < reps; r++) {
		bool clk_held = false, mtx_held = false, job_ref = false, extra_ref = false;

		if (time_after(jiffies, run_deadline)) {
			dev_err(dev, MDP_STEP0_TAG " RUN-CAP arm=%s stopped at rep=%u of %u (budget %ums)\n",
				arm, r, reps, budget_ms);
			ret = -ETIMEDOUT;
			break;
		}
		bool kcount = false;	/* job_count was set to k: only then may we decrement it */
		u32 sent = 0, built = 0, clk_upto = 0;

		memset(slots, 0, k * sizeof(*slots));
		memset(touched, 0, sizeof(touched));

		/* phase 1: every packet is built before the first doorbell, as the
		 * production submit does (the 1080p copy builds all 73). Only the
		 * LAST packet's pattern is expected in the registers afterwards. */
		for (i = 0; i < k; i++) {
			cmds[i] = mdp_step0_build(mdp, base, mutex, &slots[i], i,
						  writes, exp_val, touched, &ret);
			if (!cmds[i])
				break;
			built++;
		}
		if (built != k)
			goto rep_out;

		if (atomic_read(&mdp->suspended)) {
			ret = -ECANCELED;
			goto rep_out;
		}
		refcount_set(&mdp->job_count, k);
		kcount = true;
		pm_runtime_get_sync(gce_dev);	/* the job's ref: the last release work puts it */
		job_ref = true;
		pm_runtime_get_sync(gce_dev);	/* the bench's hold: GCE powered across the run */
		extra_ref = true;
		ret = mdp_comp_clocks_on(dev, base, 1);	/* the bench's hold on the engine clock */
		if (ret)
			goto rep_out;
		clk_held = true;
		ret = mtk_mutex_prepare(mutex);	/* the bench's hold on the mutex */
		if (ret)
			goto rep_out;
		mtx_held = true;

		/* phase 2: clocks for every packet, then the sends back to back */
		for (i = 0; i < k; i++) {
			ret = mdp_comp_clocks_on(dev, cmds[i]->comps,
						 cmds[i]->num_comps);
			if (ret)
				goto rep_out;
			clk_upto++;
		}
		/* ONE watchdog for the whole run, over the single channel the
		 * packets are chained on. */
		mdp_arm_gce_watchdog(mdp, &chan, 1);
		for (i = 0; i < k; i++) {
			dma_sync_single_for_device(gce_dev, cmds[i]->pkt.pa_base,
						   cmds[i]->pkt.cmd_buf_size,
						   DMA_TO_DEVICE);
			slots[i].t_send = mdp_step0_now();
			/* mbox_send_message() returns a NON-NEGATIVE tx ticket on
			 * success, not 0, so it must not be stored in `ret`: rep_out
			 * below reads ret as the rep's status. Leaving the ticket there
			 * turned every rep that completed successfully into
			 * "FAILED rc=<ticket>" and broke the arm after rep 0 -- the
			 * fourth device round's six arms each printed exactly one rep
			 * with ncb==k, nwork==k and real tick values, then reported
			 * rc=1, rc=9 or rc=13, which are tickets, not errors. The
			 * pre-registered n=20/40 was never reached because of this
			 * line. Production submits with the same call and never keeps
			 * its return in a status variable (mdp_cmdq_send(),
			 * :2006/:2088).
			 */
			tick = mbox_send_message(chan, &cmds[i]->pkt);
			if (tick < 0) {
				dev_err(dev, MDP_STEP0_TAG " mbox send fail %d pkt %u/%u\n",
					tick, i, k);
				ret = tick;
				goto rep_out;
			}
			mbox_client_txdone(chan, 0);
			sent++;
		}
		left = wait_event_timeout(mdp->callback_wq,
					mdp_step0_all_cb(slots, k),
					msecs_to_jiffies(mdp_step0_timeout_ms ?:
							 MDP_STEP0_WAIT_MS));
		flush_workqueue(mdp->clock_wq);
		if (refcount_read(&mdp->job_count)) {
			/* A completion never came: force them in the way the
			 * watchdog would (mbox_flush re-injects rx_callback for
			 * every busy packet) so no slot is touched after we return.
			 */
			int fret = mbox_flush(chan, MDP_STEP0_FLUSH_US);

			flush_workqueue(mdp->clock_wq);
			/* The flush is the last resort, so its failure is the run's
			 * failure: a packet the GCE thread will not give up means the
			 * stamps and the register read-back below describe nothing.
			 * Count it bad and say so, instead of printing timings from a
			 * run that never ended. */
			if (fret)
				nbad++;
			dev_err(dev, MDP_STEP0_TAG " arm=%s rep=%u force-flush rc=%d\n",
				arm, r, fret);
		}

		ncb = nwork = 0;
		if (!refcount_read(&mdp->job_count))
			job_ref = false;	/* the last completion already dropped the job's pm ref */
		nmon = 0;
		for (i = 0; i < k; i++) {
			if (slots[i].got_cb)
				ncb++;
			if (slots[i].got_work)
				nwork++;
		}
		if (ncb != k)
			nbad++;
		if (nwork != k)
			nbad++;
		for (i = 1; i < k; i++) {
			if (slots[i].t_send >= slots[i - 1].t_send &&
			    slots[i].t_cb >= slots[i - 1].t_cb)
				nmon++;
		}
		if (nmon != k - 1)
			nbad++;
		/* proof of execution, while the bench still holds the clock: the
		 * last packet's pattern must be what the GCE left in each register
		 * it wrote. Then zero them -- a real job rewrites all four. */
		for (w = 0; w < MDP_STEP0_NREG; w++) {
			if (!touched[w])
				continue;
			if (readl(base->regs + mdp_step0_wlist[w]) != exp_val[w])
				nbad++;
			writel(0, base->regs + mdp_step0_wlist[w]);
		}

		tot[r] = slots[k - 1].t_cb >= slots[0].t_send ?
			 slots[k - 1].t_cb - slots[0].t_send : 0;
		perjob[r] = div_u64(tot[r], k);
		for (i = 1; i < k; i++)
			gap[i - 1] = slots[i].t_cb >= slots[i - 1].t_cb ?
				     slots[i].t_cb - slots[i - 1].t_cb : 0;
		dev_info(dev, MDP_STEP0_TAG " arm=%s rep=%u k=%u w=%u total_ticks=%llu total_ns=%llu per_job_ticks=%llu per_job_ns=%llu send_cpu=%u cb_cpu=%u cb_cpu_last=%u cb_in_irq=%d work_cpu=%u ncb=%u nwork=%u nmon=%u left=%lu\n",
			 arm, r, k, writes, tot[r], mdp_step0_ns(tot[r]),
			 perjob[r], mdp_step0_ns(perjob[r]),
			 raw_smp_processor_id(), slots[0].cb_cpu,
			 slots[k - 1].cb_cpu, slots[0].cb_in_irq,
			 slots[k - 1].work_cpu, ncb, nwork, nmon, left);
		if (k > 1) {
			u64 gp50, gp90, gp99, gmin, gmax;

			mdp_step0_stats(gap, k - 1, &gp50, &gp90, &gp99, &gmin, &gmax);
			dev_info(dev, MDP_STEP0_TAG " arm=%s rep=%u gaps n=%u p50_ticks=%llu p50_ns=%llu p90_ticks=%llu p99_ticks=%llu min_ticks=%llu max_ticks=%llu\n",
				 arm, r, k - 1, gp50, mdp_step0_ns(gp50), gp90,
				 gp99, gmin, gmax);
		}

rep_out:
		/* Packets built but never sent are ours to destroy, with the
		 * clocks_on/mutex state each one actually reached; the live ones
		 * ([0,sent)) self-clean through their (forced) completions, exactly
		 * as mdp_cmdq_send_detile()'s partial-send path does. */
		for (i = sent; i < built; i++) {
			if (!cmds[i])
				continue;
			mdp_detile_destroy_cmd(mdp, cmds[i], i < clk_upto);
			cmds[i] = NULL;
			if (kcount && refcount_dec_and_test(&mdp->job_count)) {
				mdp_disarm_gce_watchdog(mdp);
				job_ref = false;
				pm_runtime_mark_last_busy(gce_dev);
				pm_runtime_put_autosuspend(gce_dev);
			}
		}
		if (mtx_held)
			mtk_mutex_unprepare(mutex);
		if (clk_held)
			mdp_comp_clocks_off(dev, base, 1);
		if (extra_ref) {
			pm_runtime_mark_last_busy(gce_dev);
			pm_runtime_put_autosuspend(gce_dev);
		}
		if (job_ref) {
			/* nothing was submitted, or a completion never ran: claim
			 * the finalisation so the armed watchdog becomes a no-op and
			 * drop the job's pm ref exactly once. */
			cancel_delayed_work_sync(&mdp->timeout_work);
			atomic_set(&mdp->job_done, 1);
			refcount_set(&mdp->job_count, 0);
			pm_runtime_mark_last_busy(gce_dev);
			pm_runtime_put_autosuspend(gce_dev);
			wake_up(&mdp->callback_wq);
		}
		if (ret) {
			dev_err(dev, MDP_STEP0_TAG " arm=%s rep=%u FAILED rc=%d\n",
				arm, r, ret);
			break;
		}
	}

	mdp_step0_stats(tot, ret ? r : reps, &tp50, &tp90, &tp99, &tmin, &tmax);
	mdp_step0_stats(perjob, ret ? r : reps, &jp50, &jp90, &jp99, &jmin, &jmax);
	dev_info(dev, MDP_STEP0_TAG " SUMMARY arm=%s k=%u reps=%u w=%u done=%u total_p50_ticks=%llu total_p50_ns=%llu total_p90_ticks=%llu total_p99_ticks=%llu total_min_ticks=%llu total_max_ticks=%llu per_job_p50_ticks=%llu per_job_p50_ns=%llu per_job_p90_ticks=%llu per_job_p99_ticks=%llu cntfrq=%llu bad=%u selftest=%s\n",
		 arm, k, reps, writes, ret ? r : reps, tp50, mdp_step0_ns(tp50),
		 tp90, tp99, tmin, tmax, jp50, mdp_step0_ns(jp50), jp90, jp99,
		 mdp_step0_cntfrq(), nbad, nbad ? "FAIL" : "PASS");

	kfree(gap); kfree(perjob); kfree(tot); kfree(cmds); kfree(slots);
	return nbad ? -EIO : ret;
}

static int mdp_step0_arm_one(struct mdp_dev *mdp, const char *arm, u32 k,
			     u32 reps)
{
	u32 writes = clamp_t(int, mdp_step0_writes, 1, MDP_STEP0_WMAX);

	if (!strcmp(arm, "idle") && k != 1) {
		dev_err(&mdp->pdev->dev, MDP_STEP0_TAG " REFUSE idle-k-must-be-1 (got %u)\n", k);
		return -EINVAL;
	}
	if (!strcmp(arm, "appended") && k < 2) {
		dev_err(&mdp->pdev->dev, MDP_STEP0_TAG " REFUSE appended-k-needs-2 (got %u)\n", k);
		return -EINVAL;
	}
	return mdp_step0_run_arm(mdp, arm, k, reps, writes);
}

/* The run itself, on a workqueue (see the busy/done comment above for why not in
 * the param store). Everything that decides whether the board may be touched is
 * re-checked here rather than trusted from the kick: the state can change between
 * queueing and running, and a wrong REFUSE is cheap while a wrong run resets
 * someone else's engines. */
static void mdp_step0_worker(struct work_struct *work)
{
	char arm[16];
	struct mdp_dev *mdp;
	unsigned int k, reps;
	int ret = 0;

	memcpy(arm, mdp_step0_req_arm, sizeof(arm));
	arm[sizeof(arm) - 1] = '\0';
	k = mdp_step0_req_k;
	reps = mdp_step0_req_reps;

	mdp = mdp_find_main_dev();
	if (!mdp) {
		pr_info(MDP_STEP0_TAG " REFUSE no-dev (mtk-mdp3 not probed)\n");
		goto finish;
	}
	/* No other MDP3 context may be open, and nothing may be in flight: this
	 * bench arms the GCE watchdog, which resets every RDMA/WROT engine. */
	mutex_lock(&mdp->job_lock);
	if (atomic_read(&mdp->suspended)) {
		pr_info(MDP_STEP0_TAG " REFUSE suspended\n");
		ret = -ECANCELED;
		goto out;
	}
	if (refcount_read(&mdp->job_count)) {
		pr_info(MDP_STEP0_TAG " REFUSE job-in-flight\n");
		ret = -EBUSY;
		goto out;
	}
	mutex_lock(&mdp->vpu_lock);
	if (mdp->vpu_count || mdp->kapi_users || mdp->kapi_busy) {
		pr_info(MDP_STEP0_TAG " REFUSE context-open vpu_count=%d kapi_users=%u kapi_busy=%d\n",
			mdp->vpu_count, mdp->kapi_users, mdp->kapi_busy);
		mutex_unlock(&mdp->vpu_lock);
		ret = -EBUSY;
		goto out;
	}
	mutex_unlock(&mdp->vpu_lock);

	/* Report the client's rx_callback as this arm finds it, BEFORE any packet of
	 * this arm is built: it is the reading that separates "the bench never armed
	 * its completion" from "the GCE never raised EOP", and it is what the first
	 * three rounds had no way to see. NULL here means the mailbox core will
	 * skip the delivery silently (mailbox.c:152); mdp_step0_build() arms it as
	 * it builds, so a later arm of the same boot reports "set" -- that is the
	 * bench's own doing, not a production job's, because the runner admits no
	 * MDP user.
	 */
	pr_info(MDP_STEP0_TAG " BEGIN arm=%s k=%u reps=%u w=%d cntfrq=%llu pre_cb=%s\n",
		arm, k, reps, mdp_step0_writes, mdp_step0_cntfrq(),
		mdp->cmdq_clt[0]->client.rx_callback ? "set" : "NULL");
	if (!strcmp(arm, "idle") || !strcmp(arm, "both"))
		ret = mdp_step0_arm_one(mdp, "idle", 1, reps);
	if (!ret && (!strcmp(arm, "appended") || !strcmp(arm, "both")))
		ret = mdp_step0_arm_one(mdp, "appended", max_t(unsigned int, k, 2),
					reps);
	pr_info(MDP_STEP0_TAG " END arm=%s rc=%d\n", arm, ret);
out:
	mutex_unlock(&mdp->job_lock);
finish:
	/* Order matters for the runner: publish the completion count before dropping
	 * busy, so a runner that observes busy==0 has this run in done. */
	WRITE_ONCE(mdp_step0_done_val, READ_ONCE(mdp_step0_done_val) + 1);
	atomic_set(&mdp_step0_busy, 0);
}
static DECLARE_WORK(mdp_step0_work, mdp_step0_worker);

/* Teardown, called from mdp_remove() beside the watchdog's own cancel: the run now
 * lives on a workqueue, so its code and the request fields it reads must outlive
 * it. A run in flight also holds the comp clocks and a PM reference, and a bench
 * that outlives its module is a use-after-free the user caused with an rmmod
 * they believed was safe because nothing in /sys/class/video4linux was open. */
void mdp_cmdq_step0_shutdown(void)
{
	cancel_work_sync(&mdp_step0_work);
	atomic_set(&mdp_step0_busy, 0);
}
EXPORT_SYMBOL_GPL(mdp_cmdq_step0_shutdown);

/* The kick: validate and queue, nothing else. It returns as soon as the request is
 * known to be well-formed, so the module mutex is held for microseconds and a
 * production reader of any mtk_mdp3 knob is never behind a bench run. */
static int mdp_step0_kick_set(const char *val, const struct kernel_param *kp)
{
	char arm[16] = { 0 };
	unsigned int k = 0, reps = 0;

	if (!mdp_step0_enable) {
		pr_info(MDP_STEP0_TAG " REFUSE not-armed (write mdp_step0_enable=Y first)\n");
		return -EACCES;
	}
	if (sscanf(val, "%15[^:]:%u:%u", arm, &k, &reps) != 3 || !k || !reps) {
		pr_info(MDP_STEP0_TAG " REFUSE bad-kick '%s' (want arm:k:reps, arm=idle|appended|both)\n",
			val);
		return -EINVAL;
	}
	if (strcmp(arm, "idle") && strcmp(arm, "appended") && strcmp(arm, "both")) {
		pr_info(MDP_STEP0_TAG " REFUSE unknown-arm '%s' (want idle|appended|both)\n",
			arm);
		return -EINVAL;
	}
	k = min_t(unsigned int, k, MDP_STEP0_KMAX);
	reps = min_t(unsigned int, reps, MDP_STEP0_REPSMAX);

	/* One run at a time, and a re-kick while one is running is REFUSED rather
	 * than queued: queueing a second bench behind a wedged first one is how the
	 * last device round would have ended up with two spinners and two holders of
	 * the pipe mutex on the same board. */
	if (atomic_cmpxchg(&mdp_step0_busy, 0, 1) != 0) {
		pr_info(MDP_STEP0_TAG " REFUSE already-running (mdp_step0_busy=1; read the dmesg window, or wait for it to clear)\n");
		return -EBUSY;
	}
	strscpy(mdp_step0_req_arm, arm, sizeof(mdp_step0_req_arm));
	mdp_step0_req_k = k;
	mdp_step0_req_reps = reps;
	pr_info(MDP_STEP0_TAG " QUEUED arm=%s k=%u reps=%u w=%d done=%d\n",
		arm, k, reps, mdp_step0_writes, READ_ONCE(mdp_step0_done_val));
	queue_work(system_unbound_wq, &mdp_step0_work);
	return 0;
}

static char mdp_step0_kick[32];
static const struct kernel_param_ops mdp_step0_kick_ops = {
	.set = mdp_step0_kick_set,
	/* no .get: the kick is an action, not a setting; reading it would invite a
	 * re-run. */
};
module_param_cb(mdp_step0_kick, &mdp_step0_kick_ops, mdp_step0_kick, 0200);
MODULE_PARM_DESC(mdp_step0_kick,
		 "run the step-0 bench once: echo idle|appended|both:<k>:<reps> > /sys/module/mtk_mdp3/parameters/mdp_step0_kick (requires mdp_step0_enable=Y)");
