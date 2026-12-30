// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MDP3 twod_core TWOD_DISPATCH_RING backend registration and
 * single/dual-pipe GCE submission bridge.
 *
 */
#include <linux/atomic.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/mailbox_client.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/soc/mediatek/mtk-iommu-fault.h>
#include <dt-bindings/memory/mtk-memory-port.h>

#include "mtk-mdp3-cmdq.h"
#include "mtk-mdp3-comp.h"
#include "mtk-mdp3-core.h"
#include "mtk-mdp3-regs.h"

#define MDP_TWOD_RING_DEPTH	8

struct mdp_twod_hwjob {
	struct mdp_cmdq_cmd *cmds[MDP_PP_MAX];
	u8 n_cmds;
	atomic_t remaining;
	atomic_t err;
	u64 ring_seq;
};

static int mdp_twod_validate(struct twod_engine *eng, struct twod_job *tj)
{
	struct mdp_dev *mdp = twod_engine_priv(eng);
	struct mdp_twod_hwjob *hw = twod_job_priv(tj);
	u8 i;

	if (!hw->n_cmds || hw->n_cmds > mdp->mdp_data->pp_used)
		return -EOPNOTSUPP;

	for (i = 0; i < hw->n_cmds; i++) {
		struct mdp_cmdq_cmd *cmd = hw->cmds[i];

		if (!cmd || cmd->pp_idx >= mdp->mdp_data->pp_used ||
		    !mdp->cmdq_clt[cmd->pp_idx] ||
		    !mdp->cmdq_clt[cmd->pp_idx]->chan)
			return -EOPNOTSUPP;
	}

	return 0;
}

static int mdp_twod_ring_send(struct twod_engine *eng, struct twod_job *tj,
			      u64 ring_seq)
{
	struct mdp_dev *mdp = twod_engine_priv(eng);
	struct mdp_twod_hwjob *hw = twod_job_priv(tj);
	unsigned long flags;
	u8 i;

	hw->ring_seq = ring_seq;
	atomic_set(&hw->remaining, hw->n_cmds);
	atomic_set(&hw->err, 0);

	spin_lock_irqsave(&mdp->twod_ring_lock, flags);
	if (ring_seq > mdp->twod_ring_last_sent)
		mdp->twod_ring_last_sent = ring_seq;
	spin_unlock_irqrestore(&mdp->twod_ring_lock, flags);

	for (i = 0; i < hw->n_cmds; i++) {
		struct mdp_cmdq_cmd *cmd = hw->cmds[i];
		struct mbox_chan *chan = mdp->cmdq_clt[cmd->pp_idx]->chan;
		int ret;

		cmd->twod_hw = hw;
		dma_sync_single_for_device(chan->mbox->dev,
					   cmd->pkt.pa_base,
					   cmd->pkt.cmd_buf_size,
					   DMA_TO_DEVICE);

		ret = mbox_send_message(chan, &cmd->pkt);
		if (ret < 0) {
			cmd->twod_hw = NULL;
			return ret;
		}
		mbox_client_txdone(chan, 0);
	}

	return 0;
}

static u64 mdp_twod_ring_progress(struct twod_engine *eng)
{
	struct mdp_dev *mdp = twod_engine_priv(eng);

	return READ_ONCE(mdp->twod_ring_done_seq);
}

static int mdp_twod_reset(struct twod_engine *eng)
{
	struct mdp_dev *mdp = twod_engine_priv(eng);
	unsigned long flags;
	unsigned int i;

	for (i = 0; i < mdp->mdp_data->pp_used; i++) {
		if (mdp->cmdq_clt[i] && mdp->cmdq_clt[i]->chan)
			mbox_flush(mdp->cmdq_clt[i]->chan, MDP_FLUSH_US);
	}

	spin_lock_irqsave(&mdp->twod_ring_lock, flags);
	WRITE_ONCE(mdp->twod_ring_done_seq, mdp->twod_ring_last_sent);
	mdp->twod_done_mask = 0;
	spin_unlock_irqrestore(&mdp->twod_ring_lock, flags);
	return 0;
}

void mdp_twod_pkt_done(struct mdp_dev *mdp, void *twod_hw, int sta)
{
	struct mdp_twod_hwjob *hw = twod_hw;
	unsigned long flags;
	bool advanced = false;

	if (!mdp || !mdp->twod_eng || !hw)
		return;

	if (sta != 0) {
		if (atomic_cmpxchg(&hw->err, 0, sta) == 0)
			twod_engine_ring_error(mdp->twod_eng, hw->ring_seq, sta);
		atomic_dec(&hw->remaining);
		return;
	}

	if (!atomic_dec_and_test(&hw->remaining))
		return;
	if (atomic_read(&hw->err) != 0)
		return;

	spin_lock_irqsave(&mdp->twod_ring_lock, flags);
	if (hw->ring_seq > mdp->twod_ring_done_seq) {
		u64 diff = hw->ring_seq - mdp->twod_ring_done_seq;

		if (diff <= 64) {
			mdp->twod_done_mask |= BIT_ULL(diff - 1);
			while (mdp->twod_done_mask & 1ULL) {
				WRITE_ONCE(mdp->twod_ring_done_seq,
					   mdp->twod_ring_done_seq + 1);
				mdp->twod_done_mask >>= 1;
				advanced = true;
			}
		} else {
			WRITE_ONCE(mdp->twod_ring_done_seq, hw->ring_seq);
			mdp->twod_done_mask = 0;
			advanced = true;
		}
	}
	spin_unlock_irqrestore(&mdp->twod_ring_lock, flags);

	if (advanced)
		twod_engine_ring_done(mdp->twod_eng);
}

int mdp_twod_submit_cmds(struct mdp_dev *mdp, struct mdp_cmdq_cmd **cmds,
			 u8 n_cmds)
{
	struct mdp_twod_hwjob *hw;
	struct twod_job *tj;
	u8 i;
	int ret;

	if (!mdp || !mdp->twod_q || !n_cmds || n_cmds > MDP_PP_MAX)
		return -EINVAL;

	tj = twod_job_alloc(mdp->twod_q, sizeof(*hw), GFP_KERNEL);
	if (IS_ERR(tj))
		return PTR_ERR(tj);

	hw = twod_job_priv(tj);
	hw->n_cmds = n_cmds;
	for (i = 0; i < n_cmds; i++)
		hw->cmds[i] = cmds[i];

	ret = twod_job_submit(tj);
	twod_job_put(tj);
	return ret;
}

static void mdp_twod_iommu_fault(const struct mtk_iommu_fault_info *info,
				 void *data)
{
	struct mdp_dev *mdp = data;
	unsigned long flags;
	u64 done_seq, last_sent;

	if (!mdp || !mdp->twod_eng)
		return;

	spin_lock_irqsave(&mdp->twod_ring_lock, flags);
	done_seq = mdp->twod_ring_done_seq;
	last_sent = mdp->twod_ring_last_sent;
	spin_unlock_irqrestore(&mdp->twod_ring_lock, flags);

	dev_err_ratelimited(&mdp->pdev->dev,
			    "MDP3 IOMMU fault larb=%u port=%u iova=0x%llx (%s) in_flight=%llu..%llu\n",
			    info->larb, info->port, info->iova,
			    info->write ? "write" : "read",
			    done_seq + 1, last_sent);

	if (last_sent > done_seq)
		twod_engine_ring_error(mdp->twod_eng, done_seq + 1, -EFAULT);
}

static void mdp_twod_collect_fwspec_ports(struct mdp_dev *mdp,
					  struct device *cdev)
{
	struct iommu_fwspec *fwspec;
	unsigned int i, j;

	if (!cdev)
		return;
	fwspec = dev_iommu_fwspec_get(cdev);
	if (!fwspec)
		return;

	for (i = 0; i < fwspec->num_ids; i++) {
		unsigned int larb = MTK_M4U_TO_LARB(fwspec->ids[i]);
		unsigned int port = MTK_M4U_TO_PORT(fwspec->ids[i]);
		struct mtk_iommu_fault_listener *slot = NULL;

		for (j = 0; j < mdp->twod_n_fault_listeners; j++) {
			if (mdp->twod_fault_listeners[j].larb == larb) {
				slot = &mdp->twod_fault_listeners[j];
				break;
			}
		}
		if (!slot) {
			if (mdp->twod_n_fault_listeners >= MDP_TWOD_MAX_FAULT_LARBS)
				continue;
			slot = &mdp->twod_fault_listeners[mdp->twod_n_fault_listeners++];
			INIT_LIST_HEAD(&slot->node);
			slot->larb = larb;
			slot->port_mask = 0;
			slot->fn = mdp_twod_iommu_fault;
			slot->data = mdp;
		}
		if (port < 32)
			slot->port_mask |= BIT(port);
	}
}

static void mdp_twod_register_fault_listeners(struct mdp_dev *mdp)
{
	unsigned int i;

	mdp->twod_n_fault_listeners = 0;
	mdp_twod_collect_fwspec_ports(mdp, &mdp->pdev->dev);
	for (i = 0; i < MDP_MAX_COMP_COUNT; i++) {
		if (mdp->comp[i] && mdp->comp[i]->comp_dev)
			mdp_twod_collect_fwspec_ports(mdp, mdp->comp[i]->comp_dev);
	}
	for (i = 0; i < mdp->twod_n_fault_listeners; i++)
		mtk_iommu_register_fault_listener(&mdp->twod_fault_listeners[i]);
}

static void mdp_twod_unregister_fault_listeners(struct mdp_dev *mdp)
{
	unsigned int i;

	for (i = 0; i < mdp->twod_n_fault_listeners; i++)
		mtk_iommu_unregister_fault_listener(&mdp->twod_fault_listeners[i]);
	mdp->twod_n_fault_listeners = 0;
}

int mdp_twod_register(struct mdp_dev *mdp)
{
	const struct mdp_limit *lim = mdp->mdp_data->def_limit;
	struct device *dev = &mdp->pdev->dev;

	spin_lock_init(&mdp->twod_ring_lock);
	mdp->twod_ring_done_seq = 0;
	mdp->twod_ring_last_sent = 0;
	mdp->twod_done_mask = 0;

	mdp->twod_caps.dispatch_class = TWOD_DISPATCH_RING;
	mdp->twod_caps.mem_class = TWOD_MEM_IOMMU;
	mdp->twod_caps.min_width = lim ? lim->out_limit.wmin : 64;
	mdp->twod_caps.min_height = lim ? lim->out_limit.hmin : 64;
	mdp->twod_caps.max_width = lim ? lim->out_limit.wmax : 8192;
	mdp->twod_caps.max_height = lim ? lim->out_limit.hmax : 8192;
	mdp->twod_caps.quantum_us = 1000;
	mdp->twod_caps.max_rects = 1;

	mdp->twod_ops.caps = &mdp->twod_caps;
	mdp->twod_ops.job_priv_size = sizeof(struct mdp_twod_hwjob);
	mdp->twod_ops.ring_depth = MDP_TWOD_RING_DEPTH;
	mdp->twod_ops.validate = mdp_twod_validate;
	mdp->twod_ops.ring_send = mdp_twod_ring_send;
	mdp->twod_ops.ring_progress = mdp_twod_ring_progress;
	mdp->twod_ops.reset = mdp_twod_reset;

	mdp->twod_eng = devm_twod_engine_create(dev, MDP_MODULE_NAME,
						&mdp->twod_ops, mdp);
	if (IS_ERR(mdp->twod_eng)) {
		int ret = PTR_ERR(mdp->twod_eng);

		mdp->twod_eng = NULL;
		return ret;
	}

	twod_engine_add_client(mdp->twod_eng, "drm");
	twod_engine_publish(mdp->twod_eng);

	mdp->twod_q = twod_queue_create(mdp->twod_eng, "m2m",
					MDP_TWOD_RING_DEPTH);
	if (IS_ERR(mdp->twod_q)) {
		dev_warn(dev, "twod m2m queue create failed (%ld); direct submit\n",
			 PTR_ERR(mdp->twod_q));
		mdp->twod_q = NULL;
	}
	mdp_twod_register_fault_listeners(mdp);
	return 0;
}

void mdp_twod_unregister(struct mdp_dev *mdp)
{
	if (!mdp || !mdp->twod_eng)
		return;
	mdp_twod_unregister_fault_listeners(mdp);
	if (mdp->twod_q) {
		twod_queue_destroy(mdp->twod_q);
		mdp->twod_q = NULL;
	}
	twod_engine_shutdown(mdp->twod_eng);
	mdp->twod_eng = NULL;
}
