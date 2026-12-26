// SPDX-License-Identifier: GPL-2.0
/*
 * twod DRM render-node client.
 *
 * Binds as an auxiliary driver ("twod_core.drm") to any twod_engine that
 * publishes a "drm" client, exposing /dev/dri/renderD* with 32-bit compat-safe
 * ioctls over twod_core.
 */
#include <linux/auxiliary_bus.h>
#include <linux/capability.h>
#include <linux/dma-buf.h>
#include <linux/dma-fence.h>
#include <linux/file.h>
#include <linux/jiffies.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sync_file.h>
#include <linux/uaccess.h>
#include <linux/xarray.h>

#include <drm/drm_auth.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/twod.h>
#include <uapi/drm/twod_drm.h>

#define TWOD_DRM_MAX_CREDITS		64U
#define TWOD_DRM_MAX_BATCH		64U
#define TWOD_DRM_MAX_QUEUES_PER_FILE	64U
#define TWOD_DRM_MAX_STATES_PER_FILE	256U
#define TWOD_DRM_MAX_SURFACES_PER_FILE	512U
#define TWOD_DRM_MAX_STATE_PARAMS	4096U
#define TWOD_DRM_MAX_JOB_STRIDE		4096U

struct twod_drm_surf_pin {
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
};

struct twod_drm_dev {
	struct drm_device drm;
	struct twod_engine *eng;
	/* copied at probe: fdinfo is read with no drm_dev_enter() */
	char eng_name[32];
};

struct twod_drm_queue {
	struct twod_queue *q;
	u32 sched_class;
	u64 last_seqno;
	struct dma_fence *ring[TWOD_DRM_MAX_CREDITS];
	u64 ring_seqno[TWOD_DRM_MAX_CREDITS];
};

struct twod_drm_file {
	struct mutex lock;
	struct xarray queues;
	struct xarray states;
	struct xarray surfaces;
	unsigned int nr_queues;
	unsigned int nr_states;
	unsigned int nr_surfaces;
	bool granted;
	struct twod_stats *stats;	/* this client's engine time */
};

static inline struct twod_drm_dev *to_twod_drm(struct drm_device *drm)
{
	return container_of(drm, struct twod_drm_dev, drm);
}

static int twod_drm_check_ext(u64 ext_ptr)
{
	return ext_ptr ? -EINVAL : 0;
}

static void twod_drm_queue_free(struct twod_drm_queue *dq)
{
	unsigned int i;

	if (!dq)
		return;
	twod_queue_destroy(dq->q);
	for (i = 0; i < TWOD_DRM_MAX_CREDITS; i++)
		dma_fence_put(dq->ring[i]);
	kfree(dq);
}

static int twod_drm_open(struct drm_device *drm, struct drm_file *file)
{
	struct twod_drm_file *tfile;

	tfile = kzalloc(sizeof(*tfile), GFP_KERNEL);
	if (!tfile)
		return -ENOMEM;
	tfile->stats = twod_stats_alloc();
	if (!tfile->stats) {
		kfree(tfile);
		return -ENOMEM;
	}
	mutex_init(&tfile->lock);
	xa_init_flags(&tfile->queues, XA_FLAGS_ALLOC1);
	xa_init_flags(&tfile->states, XA_FLAGS_ALLOC1);
	xa_init_flags(&tfile->surfaces, XA_FLAGS_ALLOC1);
	file->driver_priv = tfile;
	return 0;
}

static void twod_drm_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct twod_drm_file *tfile = file->driver_priv;
	struct twod_drm_queue *dq;
	struct twod_state *st;
	struct twod_surface *surf;
	unsigned long index;

	if (!tfile)
		return;
	xa_for_each(&tfile->queues, index, dq) {
		xa_erase(&tfile->queues, index);
		twod_drm_queue_free(dq);
	}
	xa_for_each(&tfile->states, index, st) {
		xa_erase(&tfile->states, index);
		twod_state_put(st);
	}
	xa_for_each(&tfile->surfaces, index, surf) {
		xa_erase(&tfile->surfaces, index);
		twod_surface_put(surf);
	}
	xa_destroy(&tfile->queues);
	xa_destroy(&tfile->states);
	xa_destroy(&tfile->surfaces);
	/* a queue still ending jobs keeps its own reference */
	twod_stats_put(tfile->stats);
	kfree(tfile);
	file->driver_priv = NULL;
}

/*
 * One "drm-engine-<engine>: <n> ns" line: the hardware time this client's
 * jobs took. Reads only the copied name and the client's counters, as DRM
 * calls this with no drm_dev_enter() and after an unbind.
 */
static void twod_drm_show_fdinfo(struct drm_printer *p, struct drm_file *file)
{
	struct twod_drm_dev *tdev = to_twod_drm(file->minor->dev);
	struct twod_drm_file *tfile = file->driver_priv;

	if (!tfile)
		return;
	drm_printf(p, "drm-engine-%s:\t%llu ns\n", tdev->eng_name,
		   twod_stats_busy_ns(tfile->stats));
}

static int twod_drm_ioctl_get_caps(struct drm_device *drm, void *data,
				   struct drm_file *file)
{
	struct twod_drm_dev *tdev = to_twod_drm(drm);
	struct drm_twod_get_caps *args = data;
	const struct twod_caps *caps;
	int idx;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if (args->reserved0 || twod_drm_check_ext(args->extensions)) {
		drm_dev_exit(idx);
		return -EINVAL;
	}
	caps = twod_engine_caps(tdev->eng);
	if (!caps) {
		drm_dev_exit(idx);
		return -ENODEV;
	}
	args->version = DRM_TWOD_UAPI_VERSION;
	args->seqno_page_version = DRM_TWOD_SEQNO_PAGE_VERSION;
	args->min_width = caps->min_width;
	args->min_height = caps->min_height;
	args->max_width = caps->max_width;
	args->max_height = caps->max_height;
	args->quantum_us = caps->quantum_us;
	args->max_rects = caps->max_rects;
	args->max_credits = TWOD_DRM_MAX_CREDITS;
	args->features = caps->features | DRM_TWOD_CAP_PREPARE;
	args->max_job_stride = sizeof(struct drm_twod_submit_job);
	drm_dev_exit(idx);
	return 0;
}

static int twod_drm_ioctl_queue_create(struct drm_device *drm, void *data,
				       struct drm_file *file)
{
	struct twod_drm_dev *tdev = to_twod_drm(drm);
	struct twod_drm_file *tfile = file->driver_priv;
	struct drm_twod_queue_create *args = data;
	struct twod_drm_queue *dq;
	struct twod_queue *q;
	char qname[32];
	u32 id;
	int idx, ret;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if (args->flags || args->reserved0 ||
	    twod_drm_check_ext(args->extensions) ||
	    args->sched_class >= TWOD_NR_CLASSES ||
	    !args->credits || args->credits > TWOD_DRM_MAX_CREDITS) {
		ret = -EINVAL;
		goto out;
	}
	if (args->sched_class == DRM_TWOD_CLASS_GRANTED &&
	    !READ_ONCE(tfile->granted) && !capable(CAP_SYS_NICE)) {
		ret = -EPERM;
		goto out;
	}
	dq = kzalloc(sizeof(*dq), GFP_KERNEL);
	if (!dq) {
		ret = -ENOMEM;
		goto out;
	}
	snprintf(qname, sizeof(qname), "drm-%d", task_pid_nr(current));
	q = twod_queue_create(tdev->eng, qname, args->credits);
	if (IS_ERR(q)) {
		kfree(dq);
		ret = PTR_ERR(q);
		goto out;
	}
	twod_queue_set_class(q, args->sched_class);
	twod_queue_set_sticky_error(q, true);
	twod_queue_set_stats(q, tfile->stats);
	if (!twod_queue_get_seqno_page(q)) {
		twod_queue_destroy(q);
		kfree(dq);
		ret = -ENOMEM;
		goto out;
	}
	dq->q = q;
	dq->sched_class = args->sched_class;

	mutex_lock(&tfile->lock);
	if (tfile->nr_queues >= TWOD_DRM_MAX_QUEUES_PER_FILE) {
		mutex_unlock(&tfile->lock);
		twod_drm_queue_free(dq);
		ret = -ENOSPC;
		goto out;
	}
	ret = xa_alloc(&tfile->queues, &id, dq, XA_LIMIT(1, U32_MAX), GFP_KERNEL);
	if (ret) {
		mutex_unlock(&tfile->lock);
		twod_drm_queue_free(dq);
		goto out;
	}
	tfile->nr_queues++;
	mutex_unlock(&tfile->lock);
	args->queue_id = id;
	args->seqno_mmap_offset = (u64)id << PAGE_SHIFT;
	ret = 0;
out:
	drm_dev_exit(idx);
	return ret;
}

static int twod_drm_ioctl_queue_destroy(struct drm_device *drm, void *data,
					struct drm_file *file)
{
	struct twod_drm_file *tfile = file->driver_priv;
	struct drm_twod_queue_destroy *args = data;
	struct twod_drm_queue *dq;
	int idx;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if (args->flags) {
		drm_dev_exit(idx);
		return -EINVAL;
	}
	mutex_lock(&tfile->lock);
	dq = xa_erase(&tfile->queues, args->queue_id);
	if (dq)
		tfile->nr_queues--;
	mutex_unlock(&tfile->lock);
	if (!dq) {
		drm_dev_exit(idx);
		return -ENOENT;
	}
	twod_drm_queue_free(dq);
	drm_dev_exit(idx);
	return 0;
}

static int twod_drm_ioctl_queue_ack_error(struct drm_device *drm, void *data,
					  struct drm_file *file)
{
	struct twod_drm_file *tfile = file->driver_priv;
	struct drm_twod_queue_ack_error *args = data;
	struct twod_drm_queue *dq;
	int idx, ret;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if (args->flags) {
		drm_dev_exit(idx);
		return -EINVAL;
	}
	mutex_lock(&tfile->lock);
	dq = xa_load(&tfile->queues, args->queue_id);
	if (!dq) {
		mutex_unlock(&tfile->lock);
		drm_dev_exit(idx);
		return -ENOENT;
	}
	ret = twod_queue_ack_error(dq->q);
	mutex_unlock(&tfile->lock);
	drm_dev_exit(idx);
	return ret;
}

static int twod_drm_ioctl_state_create(struct drm_device *drm, void *data,
				       struct drm_file *file)
{
	struct twod_drm_dev *tdev = to_twod_drm(drm);
	struct twod_drm_file *tfile = file->driver_priv;
	struct drm_twod_state_create *args = data;
	struct twod_state *st;
	void *params;
	u32 id;
	int idx, ret;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if (args->flags || args->reserved0 ||
	    twod_drm_check_ext(args->extensions) ||
	    !args->params_size || args->params_size > TWOD_DRM_MAX_STATE_PARAMS) {
		ret = -EINVAL;
		goto out;
	}
	params = memdup_user(u64_to_user_ptr(args->params_ptr), args->params_size);
	if (IS_ERR(params)) {
		ret = PTR_ERR(params);
		goto out;
	}
	st = twod_state_create(tdev->eng, params, args->params_size, GFP_KERNEL);
	kfree(params);
	if (IS_ERR(st)) {
		ret = PTR_ERR(st);
		goto out;
	}
	mutex_lock(&tfile->lock);
	if (tfile->nr_states >= TWOD_DRM_MAX_STATES_PER_FILE) {
		mutex_unlock(&tfile->lock);
		twod_state_put(st);
		ret = -ENOSPC;
		goto out;
	}
	ret = xa_alloc(&tfile->states, &id, st, XA_LIMIT(1, U32_MAX), GFP_KERNEL);
	if (ret) {
		mutex_unlock(&tfile->lock);
		twod_state_put(st);
		goto out;
	}
	tfile->nr_states++;
	mutex_unlock(&tfile->lock);
	args->state_id = id;
	ret = 0;
out:
	drm_dev_exit(idx);
	return ret;
}

static int twod_drm_ioctl_state_destroy(struct drm_device *drm, void *data,
					struct drm_file *file)
{
	struct twod_drm_file *tfile = file->driver_priv;
	struct drm_twod_state_destroy *args = data;
	struct twod_state *st;
	int idx;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if (args->flags) {
		drm_dev_exit(idx);
		return -EINVAL;
	}
	mutex_lock(&tfile->lock);
	st = xa_erase(&tfile->states, args->state_id);
	if (st)
		tfile->nr_states--;
	mutex_unlock(&tfile->lock);
	if (!st) {
		drm_dev_exit(idx);
		return -ENOENT;
	}
	twod_state_put(st);
	drm_dev_exit(idx);
	return 0;
}

static int twod_drm_check_zero_tail(u64 user_addr, size_t len)
{
	u8 buf[64];

	while (len) {
		size_t chunk = min(len, sizeof(buf));

		if (copy_from_user(buf, u64_to_user_ptr(user_addr), chunk))
			return -EFAULT;
		if (memchr_inv(buf, 0, chunk))
			return -EINVAL;
		user_addr += chunk;
		len -= chunk;
	}
	return 0;
}

static int twod_drm_ioctl_submit(struct drm_device *drm, void *data,
				 struct drm_file *file)
{
	struct twod_drm_dev *tdev = to_twod_drm(drm);
	struct twod_drm_file *tfile = file->driver_priv;
	struct drm_twod_submit *args = data;
	struct drm_twod_submit_job *ujobs = NULL;
	struct twod_job **kjobs = NULL;
	struct twod_drm_queue *dq;
	struct dma_fence *last_fence = NULL;
	struct sync_file *out_sf = NULL;
	size_t total_bytes, priv_size;
	u32 i, count, stride;
	bool nowait, want_out_fence;
	int out_fd = -1;
	int idx, ret = 0;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if ((args->flags & ~DRM_TWOD_SUBMIT_FLAGS_MASK) ||
	    twod_drm_check_ext(args->extensions)) {
		ret = -EINVAL;
		goto out;
	}
	count = args->jobs.count;
	stride = args->jobs.stride;
	if (!count || count > TWOD_DRM_MAX_BATCH ||
	    stride < sizeof(*ujobs) || stride > TWOD_DRM_MAX_JOB_STRIDE ||
	    check_mul_overflow((size_t)count, (size_t)stride, &total_bytes)) {
		ret = -EINVAL;
		goto out;
	}

	if (args->in_fence_fd >= 0) {
		struct dma_fence *in_fence = sync_file_get_fence(args->in_fence_fd);
		long wret;

		if (!in_fence) {
			ret = -EINVAL;
			goto out;
		}
		wret = dma_fence_wait_timeout(in_fence, true,
					      msecs_to_jiffies(5000));
		dma_fence_put(in_fence);
		if (wret < 0) {
			ret = (int)wret;
			goto out;
		}
		if (wret == 0) {
			ret = -ETIME;
			goto out;
		}
	}

	want_out_fence = !!(args->flags & DRM_TWOD_SUBMIT_OUT_FENCE);
	if (want_out_fence) {
		out_fd = get_unused_fd_flags(O_CLOEXEC);
		if (out_fd < 0) {
			ret = out_fd;
			goto out;
		}
	}

	ujobs = kcalloc(count, sizeof(*ujobs), GFP_KERNEL);
	kjobs = kcalloc(count, sizeof(*kjobs), GFP_KERNEL);
	if (!ujobs || !kjobs) {
		ret = -ENOMEM;
		goto out_free;
	}

	for (i = 0; i < count; i++) {
		u64 elem_ptr = args->jobs.ptr + (u64)i * stride;

		if (copy_from_user(&ujobs[i], u64_to_user_ptr(elem_ptr),
				   sizeof(*ujobs))) {
			ret = -EFAULT;
			goto out_free;
		}
		if (stride > sizeof(*ujobs)) {
			ret = twod_drm_check_zero_tail(elem_ptr + sizeof(*ujobs),
						       stride - sizeof(*ujobs));
			if (ret)
				goto out_free;
		}
		if ((ujobs[i].flags & ~DRM_TWOD_JOB_FLAGS_MASK) ||
		    twod_drm_check_ext(ujobs[i].extensions)) {
			ret = -EINVAL;
			goto out_free;
		}
	}

	priv_size = twod_engine_job_priv_size(tdev->eng);
	nowait = !!(args->flags & DRM_TWOD_SUBMIT_NOWAIT);

	mutex_lock(&tfile->lock);
	dq = xa_load(&tfile->queues, args->queue_id);
	if (!dq) {
		mutex_unlock(&tfile->lock);
		ret = -ENOENT;
		goto out_free;
	}

	/* Allocate and validate all jobs before submitting any */
	for (i = 0; i < count; i++) {
		struct twod_state *st = NULL;
		struct twod_surface *src = NULL, *dst = NULL;

		if (ujobs[i].state_id) {
			st = xa_load(&tfile->states, ujobs[i].state_id);
			if (!st) {
				ret = -ENOENT;
				goto out_unlock;
			}
		}
		if (ujobs[i].src_surface_id) {
			src = xa_load(&tfile->surfaces, ujobs[i].src_surface_id);
			if (!src) {
				ret = -ENOENT;
				goto out_unlock;
			}
		}
		if (ujobs[i].dst_surface_id) {
			dst = xa_load(&tfile->surfaces, ujobs[i].dst_surface_id);
			if (!dst) {
				ret = -ENOENT;
				goto out_unlock;
			}
		}
		kjobs[i] = twod_job_alloc(dq->q, priv_size, GFP_KERNEL);
		if (!kjobs[i]) {
			ret = -ENOMEM;
			goto out_unlock;
		}
		kjobs[i]->from_drm = true;
		if (st)
			twod_job_set_state(kjobs[i], st);
		if (src)
			twod_job_set_surface(kjobs[i], 0, src);
		if (dst)
			twod_job_set_surface(kjobs[i], 1, dst);
		kjobs[i]->estimate_us = ujobs[i].estimate_us;
		kjobs[i]->timeout_ms = ujobs[i].timeout_ms;
		kjobs[i]->table_id = ujobs[i].table_id;
		kjobs[i]->refuse_over_budget =
			!!(ujobs[i].flags & DRM_TWOD_JOB_REFUSE_OVER_BUDGET);
	}

	for (i = 0; i < count; i++) {
		u32 slot;

		ret = nowait ? twod_job_submit_nowait(kjobs[i]) :
			       twod_job_submit(kjobs[i]);
		if (ret)
			goto out_unlock;
		ujobs[i].seqno = kjobs[i]->fence->seqno;
		ujobs[i].epoch = kjobs[i]->epoch;
		slot = (u32)(ujobs[i].seqno % TWOD_DRM_MAX_CREDITS);
		dma_fence_put(dq->ring[slot]);
		dq->ring[slot] = dma_fence_get(kjobs[i]->fence);
		dq->ring_seqno[slot] = ujobs[i].seqno;
		dq->last_seqno = ujobs[i].seqno;
	}
	if (want_out_fence || (args->flags & DRM_TWOD_SUBMIT_WAIT))
		last_fence = dma_fence_get(kjobs[count - 1]->fence);

out_unlock:
	mutex_unlock(&tfile->lock);

	if (!ret && want_out_fence) {
		out_sf = sync_file_create(last_fence);
		if (!out_sf) {
			ret = -ENOMEM;
		} else {
			args->out_fence_fd = out_fd;
			fd_install(out_fd, out_sf->file);
			out_fd = -1;
			out_sf = NULL;
		}
	}

	if (!ret) {
		for (i = 0; i < count; i++) {
			u64 elem_ptr = args->jobs.ptr + (u64)i * stride;

			if (copy_to_user(u64_to_user_ptr(elem_ptr), &ujobs[i],
					 sizeof(*ujobs))) {
				ret = -EFAULT;
				break;
			}
		}
	}

	if (!ret && (args->flags & DRM_TWOD_SUBMIT_WAIT) && last_fence) {
		/*
		 * A signal during SUBMIT_WAIT returns 0 with seqnos,
		 * never -ERESTARTSYS, so a restarted call cannot submit twice.
		 */
		dma_fence_wait(last_fence, true);
	}
	dma_fence_put(last_fence);

out_free:
	if (out_sf)
		fput(out_sf->file);
	if (out_fd >= 0)
		put_unused_fd(out_fd);
	if (kjobs) {
		for (i = 0; i < count; i++)
			twod_job_put(kjobs[i]);
		kfree(kjobs);
	}
	kfree(ujobs);
out:
	drm_dev_exit(idx);
	return ret;
}

static int twod_drm_ioctl_wait(struct drm_device *drm, void *data,
			       struct drm_file *file)
{
	struct twod_drm_file *tfile = file->driver_priv;
	struct drm_twod_wait *args = data;
	struct twod_drm_queue *dq;
	struct dma_fence *fence = NULL;
	unsigned long timeout_jiffies;
	long wret;
	u32 slot;
	int idx, ret = 0;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if ((args->flags & ~DRM_TWOD_WAIT_FLAGS_MASK) ||
	    args->reserved0 || twod_drm_check_ext(args->extensions)) {
		ret = -EINVAL;
		goto out;
	}
	mutex_lock(&tfile->lock);
	dq = xa_load(&tfile->queues, args->queue_id);
	if (!dq) {
		mutex_unlock(&tfile->lock);
		ret = -ENOENT;
		goto out;
	}
	if (!args->seqno || args->seqno > dq->last_seqno) {
		mutex_unlock(&tfile->lock);
		ret = -EINVAL;
		goto out;
	}
	slot = (u32)(args->seqno % TWOD_DRM_MAX_CREDITS);
	if (dq->ring[slot] && dq->ring_seqno[slot] == args->seqno)
		fence = dma_fence_get(dq->ring[slot]);
	mutex_unlock(&tfile->lock);

	if (!fence) {
		ret = -ESTALE;
		goto out;
	}
	timeout_jiffies = nsecs_to_jiffies(args->timeout_ns);
	wret = dma_fence_wait_timeout(fence, true, timeout_jiffies);
	if (wret < 0)
		ret = (int)wret;
	else if (wret == 0)
		ret = -ETIME;
	else
		args->status = fence->error;
	dma_fence_put(fence);
out:
	drm_dev_exit(idx);
	return ret;
}

static int twod_drm_ioctl_grant(struct drm_device *drm, void *data,
				struct drm_file *file)
{
	struct twod_drm_file *tfile = file->driver_priv;
	struct drm_twod_grant *args = data;
	struct drm_file *kms_file;
	struct file *filp;
	int idx, ret = 0;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if (args->flags || args->kms_fd < 0) {
		ret = args->flags ? -EINVAL : -EBADF;
		goto out;
	}
	filp = fget(args->kms_fd);
	if (!filp) {
		ret = -EBADF;
		goto out;
	}
	if (!filp->f_op || filp->f_op->open != drm_open || !filp->private_data) {
		fput(filp);
		ret = -EPERM;
		goto out;
	}
	kms_file = filp->private_data;
	if (!drm_is_primary_client(kms_file) || !drm_is_current_master(kms_file)) {
		fput(filp);
		ret = -EPERM;
		goto out;
	}
	WRITE_ONCE(tfile->granted, true);
	fput(filp);
out:
	drm_dev_exit(idx);
	return ret;
}

static void twod_drm_surf_unpin(void *p)
{
	struct twod_drm_surf_pin *pin = p;

	dma_buf_unmap_attachment_unlocked(pin->attach, pin->sgt, DMA_BIDIRECTIONAL);
	dma_buf_detach(pin->dmabuf, pin->attach);
	dma_buf_put(pin->dmabuf);
	kfree(pin);
}

static int twod_drm_ioctl_surface_import(struct drm_device *drm, void *data,
					 struct drm_file *file)
{
	struct twod_drm_dev *tdev = to_twod_drm(drm);
	struct twod_drm_file *tfile = file->driver_priv;
	struct drm_twod_surface_import *args = data;
	struct twod_drm_surf_pin *pin;
	struct twod_surface *surf;
	struct device *eng_dev;
	dma_addr_t dma;
	u32 id;
	int idx, ret = 0;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if ((args->flags & ~DRM_TWOD_SURFACE_FLAGS_MASK) ||
	    args->reserved0 || twod_drm_check_ext(args->extensions)) {
		ret = -EINVAL;
		goto out;
	}
	eng_dev = twod_engine_dev(tdev->eng);
	if (!eng_dev) {
		ret = -ENODEV;
		goto out;
	}
	pin = kzalloc(sizeof(*pin), GFP_KERNEL);
	if (!pin) {
		ret = -ENOMEM;
		goto out;
	}
	pin->dmabuf = dma_buf_get(args->dmabuf_fd);
	if (IS_ERR(pin->dmabuf)) {
		ret = PTR_ERR(pin->dmabuf);
		kfree(pin);
		goto out;
	}
	pin->attach = dma_buf_attach(pin->dmabuf, eng_dev);
	if (IS_ERR(pin->attach)) {
		ret = PTR_ERR(pin->attach);
		dma_buf_put(pin->dmabuf);
		kfree(pin);
		goto out;
	}
	pin->sgt = dma_buf_map_attachment_unlocked(pin->attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(pin->sgt)) {
		ret = PTR_ERR(pin->sgt);
		dma_buf_detach(pin->dmabuf, pin->attach);
		dma_buf_put(pin->dmabuf);
		kfree(pin);
		goto out;
	}
	if (pin->sgt->nents != 1) {
		ret = -ENXIO;
		twod_drm_surf_unpin(pin);
		goto out;
	}
	dma = sg_dma_address(pin->sgt->sgl);
	surf = twod_surface_create(tdev->eng, dma, pin->dmabuf->size,
				   twod_drm_surf_unpin, pin, GFP_KERNEL);
	if (!surf) {
		ret = -ENOMEM;
		twod_drm_surf_unpin(pin);
		goto out;
	}
	mutex_lock(&tfile->lock);
	if (tfile->nr_surfaces >= TWOD_DRM_MAX_SURFACES_PER_FILE) {
		mutex_unlock(&tfile->lock);
		twod_surface_put(surf);
		ret = -ENOSPC;
		goto out;
	}
	ret = xa_alloc(&tfile->surfaces, &id, surf, XA_LIMIT(1, U32_MAX), GFP_KERNEL);
	if (ret) {
		mutex_unlock(&tfile->lock);
		twod_surface_put(surf);
		goto out;
	}
	tfile->nr_surfaces++;
	mutex_unlock(&tfile->lock);
	args->surface_id = id;
	args->size = surf->size;
out:
	drm_dev_exit(idx);
	return ret;
}

static int twod_drm_ioctl_surface_destroy(struct drm_device *drm, void *data,
					  struct drm_file *file)
{
	struct twod_drm_file *tfile = file->driver_priv;
	struct drm_twod_surface_destroy *args = data;
	struct twod_surface *surf;
	int idx;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if (args->flags) {
		drm_dev_exit(idx);
		return -EINVAL;
	}
	mutex_lock(&tfile->lock);
	surf = xa_erase(&tfile->surfaces, args->surface_id);
	if (surf)
		tfile->nr_surfaces--;
	mutex_unlock(&tfile->lock);
	if (!surf) {
		drm_dev_exit(idx);
		return -ENOENT;
	}
	twod_surface_put(surf);
	drm_dev_exit(idx);
	return 0;
}

static int twod_drm_ioctl_prepare(struct drm_device *drm, void *data,
				  struct drm_file *file)
{
	struct twod_drm_dev *tdev = to_twod_drm(drm);
	struct twod_drm_file *tfile = file->driver_priv;
	struct drm_twod_prepare *args = data;
	struct twod_drm_queue *dq;
	int idx, ret = 0;

	if (!drm_dev_enter(drm, &idx))
		return -ENODEV;
	if (args->flags || twod_drm_check_ext(args->extensions)) {
		ret = -EINVAL;
		goto out;
	}

	mutex_lock(&tfile->lock);
	dq = xa_load(&tfile->queues, args->queue_id);
	if (!dq) {
		mutex_unlock(&tfile->lock);
		ret = -ENOENT;
		goto out;
	}
	if (dq->sched_class != DRM_TWOD_CLASS_GRANTED) {
		mutex_unlock(&tfile->lock);
		ret = -EPERM;
		goto out;
	}
	mutex_unlock(&tfile->lock);

	if (args->period_ns == 0)
		twod_engine_window_disarm(tdev->eng);
	else
		twod_engine_window_arm(tdev->eng, (ktime_t)args->next_vblank_ns,
				       args->period_ns, args->early_margin_ns);

out:
	drm_dev_exit(idx);
	return ret;
}

static int twod_drm_mmap(struct file *filp, struct vm_area_struct *vma)
{
	struct drm_file *file = filp->private_data;
	struct twod_drm_file *tfile = file->driver_priv;
	struct twod_drm_queue *dq;
	struct page *page = NULL;
	int ret;

	if (vma->vm_end - vma->vm_start != PAGE_SIZE)
		return -EINVAL;
	if (vma->vm_flags & VM_WRITE)
		return -EACCES;

	mutex_lock(&tfile->lock);
	dq = xa_load(&tfile->queues, vma->vm_pgoff);
	if (dq) {
		page = twod_queue_get_seqno_page(dq->q);
		if (page)
			get_page(page);
	}
	mutex_unlock(&tfile->lock);
	if (!page)
		return -ENOENT;

	vm_flags_clear(vma, VM_MAYWRITE);
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	ret = vm_insert_page(vma, vma->vm_start, page);
	put_page(page);
	return ret;
}

static const struct drm_ioctl_desc twod_drm_ioctls[] = {
	DRM_IOCTL_DEF_DRV(TWOD_GET_CAPS, twod_drm_ioctl_get_caps,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TWOD_QUEUE_CREATE, twod_drm_ioctl_queue_create,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TWOD_QUEUE_DESTROY, twod_drm_ioctl_queue_destroy,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TWOD_QUEUE_ACK_ERROR, twod_drm_ioctl_queue_ack_error,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TWOD_STATE_CREATE, twod_drm_ioctl_state_create,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TWOD_STATE_DESTROY, twod_drm_ioctl_state_destroy,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TWOD_SUBMIT, twod_drm_ioctl_submit,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TWOD_WAIT, twod_drm_ioctl_wait,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TWOD_GRANT, twod_drm_ioctl_grant,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TWOD_SURFACE_IMPORT, twod_drm_ioctl_surface_import,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TWOD_SURFACE_DESTROY, twod_drm_ioctl_surface_destroy,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(TWOD_PREPARE, twod_drm_ioctl_prepare,
			  DRM_RENDER_ALLOW),
};

static const struct file_operations twod_drm_fops = {
	.owner = THIS_MODULE,
	.open = drm_open,
	.release = drm_release,
	.unlocked_ioctl = drm_ioctl,
	.compat_ioctl = drm_compat_ioctl,
	.mmap = twod_drm_mmap,
	.poll = drm_poll,
	.read = drm_read,
	.llseek = noop_llseek,
	.show_fdinfo = drm_show_fdinfo,
	.fop_flags = FOP_UNSIGNED_OFFSET,
};

static const struct drm_driver twod_drm_driver = {
	.driver_features = DRIVER_RENDER,
	.open = twod_drm_open,
	.postclose = twod_drm_postclose,
	.show_fdinfo = twod_drm_show_fdinfo,
	.ioctls = twod_drm_ioctls,
	.num_ioctls = ARRAY_SIZE(twod_drm_ioctls),
	.fops = &twod_drm_fops,
	.name = "twod",
	.desc = "Libre Computer 2D engine render node",
	.major = 1,
	.minor = 0,
};

static void twod_drm_put_engine(struct drm_device *drm, void *data)
{
	twod_engine_put(data);
}

static int twod_drm_aux_probe(struct auxiliary_device *adev,
			      const struct auxiliary_device_id *id)
{
	struct twod_engine *eng;
	struct twod_drm_dev *tdev;
	int ret;

	eng = twod_engine_get(twod_client_engine(adev));
	if (!eng)
		return -ENODEV;

	tdev = devm_drm_dev_alloc(&adev->dev, &twod_drm_driver,
				  struct twod_drm_dev, drm);
	if (IS_ERR(tdev)) {
		twod_engine_put(eng);
		return PTR_ERR(tdev);
	}
	tdev->eng = eng;
	strscpy(tdev->eng_name, twod_engine_name(eng) ?: "2d",
		sizeof(tdev->eng_name));
	ret = drmm_add_action_or_reset(&tdev->drm, twod_drm_put_engine, eng);
	if (ret)
		return ret;

	auxiliary_set_drvdata(adev, tdev);
	ret = drm_dev_register(&tdev->drm, 0);
	if (ret)
		return ret;

	return 0;
}

static void twod_drm_aux_remove(struct auxiliary_device *adev)
{
	struct twod_drm_dev *tdev = auxiliary_get_drvdata(adev);

	drm_dev_unplug(&tdev->drm);
}

static const struct auxiliary_device_id twod_drm_aux_ids[] = {
	{ .name = "twod_core.drm" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, twod_drm_aux_ids);

static struct auxiliary_driver twod_drm_aux_driver = {
	.name = "drm",
	.id_table = twod_drm_aux_ids,
	.probe = twod_drm_aux_probe,
	.remove = twod_drm_aux_remove,
};
module_auxiliary_driver(twod_drm_aux_driver);

MODULE_DESCRIPTION("twod DRM render-node auxiliary client");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
