/* SPDX-License-Identifier: GPL-2.0 */
/*
 * twod: the core of the 2D engine stack. A backend driver (an engine's
 * platform driver) creates one engine per device with its backend ops; its
 * clients (the V4L2 m2m device, in-kernel callers, later a DRM render node)
 * each own queues on it, submit jobs to them and learn of a job's end
 * through its fence.
 */
#ifndef __DRM_TWOD_H
#define __DRM_TWOD_H

#include <linux/dma-fence.h>
#include <linux/kref.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct auxiliary_device;
struct device;
struct dma_buf;
struct page;
struct twod_bw_bucket;
struct twod_engine;
struct twod_job;
struct twod_queue;

/*
 * A state: an operation's parameters, as the backend defines them, and
 * whatever the backend prepares from them once.
 *  Created by a client, immutable, reference-counted;
 * a job holds a reference until it is freed.
 */
struct twod_state {
	struct kref ref;
	struct twod_engine *eng;
	size_t size;
	u8 params[] __aligned(8);
};

/*
 * A surface: one DMA-contiguous buffer an engine reads or writes, with its
 * extent. It pins its backing memory: the constructor
 * takes over a reference the creator holds on it (a dma-buf, or the
 * creator's own object with its release), dropped when the surface is
 * freed, so the memory stays allocated while any job holding the surface
 * lives -- also a job a dead engine leaks after its buffers went back to
 * their owner. Reference-counted; a job
 * holds a reference to each of its surfaces until it is freed.
 */
struct twod_surface {
	struct kref ref;
	struct twod_engine *eng;
	dma_addr_t dma;
	size_t size;
	/* the pin: a dma-buf reference, or the creator's object and release */
	struct dma_buf *dmabuf;
	void (*unpin)(void *pin);	/* process context, from the core's work */
	void *pin;
	struct module *owner;		/* unpin's module, held until it has run */
	struct work_struct free_work;
};

#define TWOD_JOB_SURFACES	8	/* surface slots per job; the backend names them */

/*
 * An atomic-slot engine's backend.
 *  prepare_state, optional, checks a new state's parameters and
 * prepares what it can once (process context, may sleep). The core calls
 * validate before taking the slot, then precommit
 * (no engine register written), commit (only what differs from what the
 * engine holds) and kick with the slot held and the device resumed.
 * release_job runs when the job leaves the engine, before the slot is given
 * back, in any context; reset runs in process context after a timeout and
 * returns 0 only once the engine is proven stopped (its DMA no longer runs),
 * else a negative error, on which the core marks the engine dead: no job is
 * taken until the device is rebound.
 * job_priv_size is the backend's job data in an in-kernel client's job.
 *
 * An atomic-chain backend
 *  sets chain_depth above 1 and gives precommit_at, kick_chain and
 * chain_progress instead of precommit, commit and kick. Its submit queues
 * the job without waiting for the engine; with the engine idle the core
 * takes up to chain_depth queued jobs, calls precommit_at for each at its
 * index in the chain (any context, the engine's lock held: memory writes
 * only, it cannot fail; validate refuses what it would not program), then
 * kick_chain with their number. The backend's interrupt reports how many
 * commands finished with twod_engine_chain_done(); the watchdog reads
 * chain_progress before reset to retire the finished ones.
 */
enum twod_dispatch_class {
	TWOD_DISPATCH_ATOMIC_SLOT = 0,
	TWOD_DISPATCH_ATOMIC_CHAIN = 1,
	TWOD_DISPATCH_RING = 2,
};

enum twod_mem_class {
	TWOD_MEM_CONTIG = 0,
	TWOD_MEM_ENGINE_MMU = 1,
	TWOD_MEM_IOMMU = 2,
};

enum twod_sched_class {
	TWOD_CLASS_GRANTED = 0,
	TWOD_CLASS_INTERACTIVE = 1,
	TWOD_CLASS_BULK = 2,
	TWOD_NR_CLASSES = 3,
};

/*
 * Engine capability descriptor:
 * carries both the published GET_CAPS fields and kernel-internal dispatch/
 * memory-class metadata. Optional on twod_backend_ops (NULL synthesizes
 * defaults from chain_depth).
 */
struct twod_caps {
	enum twod_dispatch_class dispatch_class;
	enum twod_mem_class mem_class;
	u32 min_width, min_height;
	u32 max_width, max_height;
	u32 quantum_us;		/* scheduling quantum (0 = default 500 us) */
	u32 max_rects;		/* max rects per job/batch (0 = 1) */
	u32 busy_after_kick_us;	/* internal: BUSY-after-kick guard */
	u32 scratch_bytes;	/* internal: per-queue scratch size */
	u32 features;		/* published capability feature bits */
	bool level_irq;		/* internal: level-triggered IRQ */
	bool atomic_clock_gate;	/* internal: tier-1 atomic clock gate */
};

struct twod_backend_ops {
	const struct twod_caps *caps;
	size_t job_priv_size;
	unsigned int chain_depth;
	unsigned int ring_depth;
	/*
	 * Atomic-chain engines: the CPU wake latency (us) the core requests
	 * (cpu_latency_qos) while the engine is busy, so the CPU taking the
	 * engine's interrupt does not sleep through a chain into an idle
	 * state slower to leave than this; 0 requests nothing.
	 */
	unsigned int busy_latency_us;
	void (*precommit_at)(struct twod_engine *eng, struct twod_job *job,
			     unsigned int idx);
	void (*kick_chain)(struct twod_engine *eng, unsigned int n);
	unsigned int (*chain_progress)(struct twod_engine *eng);
	/*
	 * Ring engines: ring_send runs in
	 * process context under ring_commit_lock (outside eng->lock);
	 * ring_progress runs under eng->lock and returns the highest ring_seq
	 * completed cleanly.
	 */
	int (*ring_send)(struct twod_engine *eng, struct twod_job *job,
			 u64 ring_seq);
	u64 (*ring_progress)(struct twod_engine *eng);
	int (*prepare_state)(struct twod_engine *eng, struct twod_state *state);
	int (*validate)(struct twod_engine *eng, struct twod_job *job);
	/*
	 * Optional, atomic-slot engines: how
	 * many strips @job runs in, 1 for a job that is not split. Process
	 * context, after validate accepted the job. With more than one, the
	 * core calls precommit, commit, kick and release_job once per strip
	 * with job->strip counting from 0, and selects again between strips,
	 * so a job of a higher class waits for one strip and not for the job.
	 * The backend programs that strip's part of the job and must produce
	 * the bytes the unsplit job would. The job ends with its last strip.
	 */
	unsigned int (*split)(struct twod_engine *eng, struct twod_job *job);
	int (*precommit)(struct twod_engine *eng, struct twod_job *job);
	void (*commit)(struct twod_engine *eng, struct twod_job *job);
	void (*kick)(struct twod_engine *eng, struct twod_job *job);
	void (*release_job)(struct twod_engine *eng, struct twod_job *job);
	int (*reset)(struct twod_engine *eng);
	/*
	 * Optional timeout-side hardware inspection:
	 * called under eng->lock before reset(). >0: finished count (lost IRQ);
	 * 0: hung (-ETIMEDOUT); <0: negative errno (e.g. -EIO when idle with
	 * no completion progress).
	 */
	int (*retire)(struct twod_engine *eng);
	/*
	 * Optional heavy-table load hook:
	 *  loads @table_id from @state. Returns 0 on success or -errno.
	 */
	int (*load_table)(struct twod_engine *eng, u64 table_id,
			  const struct twod_state *state);
	/*
	 * Optional state prime hook:
	 * writes one chunk of @state's non-heavy registers. Returns 0 when
	 * complete, >0 if more chunks remain, <0 to abandon.
	 */
	int (*prime_state)(struct twod_engine *eng,
			   const struct twod_state *state, unsigned int chunk);
	/*
	 * Stop the engine's interrupt so no handler can enter the core again, and
	 * wait for a handler already running: mask at the engine or use
	 * disable_irq(), not synchronize_irq() alone -- which waits for the
	 * running handler but stops nothing new from starting. Set, the core's
	 * twod_engine_shutdown() calls it after the last step that can rely on an
	 * interrupt and before it clears ops, so nothing after it needs the
	 * engine's IRQ. Unset, shutdown keeps its previous order and an IRQ-side
	 * end can still race the ops clear.
	 */
	void (*quiesce)(struct twod_engine *eng);
	/*
	 * The device's power domain powering off stops the engine (its DMA
	 * cannot outlive it, and the domain's power-on leaves the engine in
	 * reset). Set, a dead engine's leaked jobs are released at shutdown
	 * once the device is runtime-suspended in its domain; unset, or with
	 * no domain, they are kept until a reboot.
	 */
	bool domain_off_stops;
};

/*
 * A job. Allocated on a queue by twod_job_alloc() with room for the
 * backend's own job data; it lives as long as its own references (ref), and
 * holds its queue as long. Its fence is a separate object that can outlive it.
 */
struct twod_job {
	/*
	 * The job's own count: its creator's reference (twod_job_put()), the
	 * engine's while it runs, its queue's retired list until it signals,
	 * a dead engine's leaked list. Its last put frees it and drops its
	 * surfaces, state and queue.
	 */
	struct kref ref;
	/*
	 * The job's fence, a separate object the job holds one reference on.
	 * The fence holds only its queue (lock, names), never the job, so a
	 * fence kept in a dma_resv or a sync_file pins no surface or buffer.
	 *  Take your
	 * own reference to keep it past the job.
	 */
	struct dma_fence *fence;
	struct twod_queue *queue;
	struct twod_engine *eng;
	struct dma_fence_cb cb;
	/*
	 * Called once when the job ends, from the fence callback (atomic
	 * context, under the fence lock): status 0, or the error the job
	 * failed with (-ETIMEDOUT after a reset). Optional.
	 */
	void (*done)(struct twod_job *job, int status);
	void *client;			/* the client's own pointer, for done */
	struct twod_state *state;	/* twod_job_set_state(); put when the job is freed */
	/* twod_job_set_surface(), in the backend's slots; put when the job is freed */
	struct twod_surface *surf[TWOD_JOB_SURFACES];
	unsigned int timeout_ms;	/* the watchdog; 0 means 500 */
	u32 estimate_us;		/* estimated runtime in us (0 = fits / uncounted) */
	/*
	 * Strips (the core's, from the backend's split): the job runs in
	 * nr_strips starts and strip is the one to program next or running.
	 */
	u16 nr_strips;
	u16 strip;
	enum twod_sched_class cls;	/* the class it was queued in (the core's) */
	u64 table_id;			/* heavy table ID required (0 = none) */
	bool refuse_over_budget;	/* refuse with -EBUSY if active bucket is in debt */
	bool in_kernel;			/* an in-kernel client's (twod_kclient_job_alloc()) */
	bool from_drm;			/* submitted via twod_drm render node (surf[0]=src, surf[1]=dst) */
	size_t priv_size;		/* backend priv size (for per-queue job pool) */
	/* engines: queued, then in the running job/chain/ring (the core's) */
	struct list_head node;
	u64 ring_seq;			/* monotonic ring sequence (ring engines) */
	int end_status;
	bool precommitted;		/* precommit succeeded: release_job must run */
	u64 epoch;			/* queue error epoch when seqno was assigned */
	u64 bucket_gen;			/* bucket engagement gen when admitted */
	u64 bucket_charge_ns;		/* estimated charge deducted on admission */
	enum twod_sched_class bucket_cls;
	/* on the engine's leaked list, which holds a reference (the core's) */
	struct list_head leak_node;
	/* on its queue's retired list until its turn to signal (the core's) */
	struct list_head retire_node;
	int retire_status;
	u8 priv[] __aligned(8);		/* the backend's job data */
};

struct twod_engine *__devm_twod_engine_create(struct device *dev, const char *name,
						  const struct twod_backend_ops *ops,
						  void *priv, struct module *owner);
/*
 * @owner is the backend's own module, filled in here rather than passed by hand:
 * the macro expands at the backend's call site, so the module pinned is the one whose
 * ops the engine calls -- and not, as an explicit argument would allow, the core's.
 */
#define devm_twod_engine_create(dev, name, ops, priv) \
	__devm_twod_engine_create(dev, name, ops, priv, THIS_MODULE)
void *twod_engine_priv(struct twod_engine *eng);
struct device *twod_engine_dev(struct twod_engine *eng);
const struct twod_caps *twod_engine_caps(struct twod_engine *eng);
size_t twod_engine_job_priv_size(struct twod_engine *eng);
/*
 * A client that keeps the handle past its own probe -- a context that lives to
 * the user's close, which can be after the backend's module is gone -- takes a
 * reference. The engine is the core's object and outlives the backend; every
 * entry point on it refuses with -ENODEV once the backend went. The reference also
 * pins the backend's module, so removing that module cannot take the engine away
 * underneath a client that is still holding -- or still running on -- it.
 *
 */
struct twod_engine *twod_engine_get(struct twod_engine *eng);
void twod_engine_put(struct twod_engine *eng);
void twod_engine_set_irq(struct twod_engine *eng, int irq);
void twod_engine_publish(struct twod_engine *eng);
void twod_engine_job_done(struct twod_engine *eng);
void twod_engine_chain_done(struct twod_engine *eng, unsigned int finished);
void twod_engine_chain_error(struct twod_engine *eng, unsigned int finished,
			     int status);
void twod_engine_ring_done(struct twod_engine *eng);
void twod_engine_ring_error(struct twod_engine *eng, u64 failed_seq, int status);
void twod_engine_flush(struct twod_engine *eng);
void twod_engine_shutdown(struct twod_engine *eng);

/*
 * System sleep. A backend calls these from
 * its device's system-sleep callbacks, in place of pm_runtime_force_suspend()
 * and pm_runtime_force_resume(), which they call themselves: the core stops
 * starting jobs, drains the engine and only then lets the domain go off. A
 * V4L2 client in the same device pauses its m2m device before the suspend and
 * resumes it after the resume.
 */
int twod_engine_suspend(struct twod_engine *eng);
int twod_engine_resume(struct twod_engine *eng);

/* Granted reservation window */
void twod_engine_window_arm(struct twod_engine *eng, ktime_t next_vblank_ns,
			    u64 period_ns, u64 early_margin_ns);
void twod_engine_window_disarm(struct twod_engine *eng);
void twod_engine_window_set_token_interval(struct twod_engine *eng,
					   unsigned int interval);
void twod_engine_set_prime_state(struct twod_engine *eng,
				 struct twod_state *state);

/* Decoder-protection SFQ bandwidth bucket */
struct twod_bw_bucket *twod_bw_bucket_create(u64 capacity_ns);
void twod_bw_bucket_destroy(struct twod_bw_bucket *bucket);
int twod_bw_bucket_attach(struct twod_engine *eng, struct twod_bw_bucket *bucket);
void twod_bw_bucket_detach(struct twod_engine *eng);
void twod_bw_bucket_set_active(struct twod_bw_bucket *bucket, bool active,
			       u32 duty_ppm);
void twod_bw_bucket_register_global(struct twod_bw_bucket *bucket);
void twod_bw_bucket_unregister_global(struct twod_bw_bucket *bucket);

/* Decoder-protection in-kernel notifier */
struct twod_decoder_reg;
#if IS_ENABLED(CONFIG_DRM_TWOD)
struct twod_decoder_reg *twod_decoder_register(struct twod_bw_bucket *bucket,
					       const char *name,
					       u32 gap_ms, u32 duty_ppm);
struct twod_decoder_reg *twod_decoder_register_global(const char *name,
						      u32 gap_ms, u32 duty_ppm);
void twod_decoder_report_job(struct twod_decoder_reg *reg);
void twod_decoder_unregister(struct twod_decoder_reg *reg);
#else
static inline struct twod_decoder_reg *
twod_decoder_register(struct twod_bw_bucket *bucket, const char *name,
		      u32 gap_ms, u32 duty_ppm)
{
	return NULL;
}
static inline struct twod_decoder_reg *
twod_decoder_register_global(const char *name, u32 gap_ms, u32 duty_ppm)
{
	return NULL;
}
static inline void twod_decoder_report_job(struct twod_decoder_reg *reg) {}
static inline void twod_decoder_unregister(struct twod_decoder_reg *reg) {}
#endif

/*
 * In-kernel clients: a driver's handle
 * on the engine its device node names by phandle, which outlives the
 * engine. Between twod_kclient_lock() and twod_kclient_unlock() the caller
 * builds and submits jobs on the engine returned; it may wait on a job's
 * fence after the unlock. The engine's shutdown unbinds the client, after
 * its jobs end; its next lock binds it again once an engine is published.
 */
struct twod_kclient;
struct twod_kclient *devm_twod_kclient_get(struct device *dev, const char *prop,
					   const char *name, unsigned int credits);
struct twod_engine *twod_kclient_lock(struct twod_kclient *kc);
void twod_kclient_unlock(struct twod_kclient *kc);
struct twod_job *twod_kclient_job_alloc(struct twod_kclient *kc, gfp_t gfp);

/*
 * Clients as auxiliary devices of the engine's device:
 *  a subsystem driver (the V4L2 m2m device, later the DRM
 * render node) binds to "twod_core.<name>" and finds its engine with
 * twod_client_engine(). The clients go before the engine's watchdog, at
 * twod_engine_shutdown(). A client's own state (its v4l2_device, its
 * v4l2_m2m_device, the mutex its vb2 queues lock) belongs to the client and
 * must not be borrowed from the backend: an open file outlives the backend's
 * remove, and video_unregister_device() does not wait for its openers.
 */
int twod_engine_add_client(struct twod_engine *eng, const char *name);
struct twod_engine *twod_client_engine(struct auxiliary_device *adev);

struct twod_state *twod_state_create(struct twod_engine *eng, const void *params,
				     size_t size, gfp_t gfp);
void twod_state_put(struct twod_state *state);

static inline const void *twod_state_params(const struct twod_state *state)
{
	return state->params;
}

struct twod_surface *twod_surface_create_dmabuf(struct twod_engine *eng, dma_addr_t dma,
						size_t size, struct dma_buf *dmabuf,
						gfp_t gfp);
struct twod_surface *__twod_surface_create(struct twod_engine *eng, dma_addr_t dma,
					   size_t size, void (*unpin)(void *pin),
					   void *pin, struct module *owner, gfp_t gfp);
/* a surface pinned by the caller's object @pin, released by @unpin(@pin) */
#define twod_surface_create(eng, dma, size, unpin, pin, gfp) \
	__twod_surface_create(eng, dma, size, unpin, pin, THIS_MODULE, gfp)
void twod_surface_put(struct twod_surface *surf);

struct twod_queue *twod_queue_create(struct twod_engine *eng, const char *name,
				     unsigned int credits);
void twod_queue_set_class(struct twod_queue *queue, enum twod_sched_class cls);
void twod_queue_set_sticky_error(struct twod_queue *queue, bool enable);

/*
 * Usage accounting: a client's
 * counters, referenced by the client and by each queue charged to it.
 */
struct twod_stats;
struct twod_stats *twod_stats_alloc(void);
void twod_stats_put(struct twod_stats *stats);
u64 twod_stats_busy_ns(const struct twod_stats *stats);
void twod_queue_set_stats(struct twod_queue *queue, struct twod_stats *stats);
const char *twod_engine_name(const struct twod_engine *eng);
int twod_queue_ack_error(struct twod_queue *queue);
void twod_queue_destroy(struct twod_queue *queue);
bool twod_queue_leaked(struct twod_queue *queue);
unsigned int twod_queue_pool_hits(struct twod_queue *queue);
u64 twod_queue_boost_seqno(struct twod_queue *queue);
struct page *twod_queue_get_seqno_page(struct twod_queue *queue);

struct twod_job *twod_job_alloc(struct twod_queue *queue, size_t priv_size, gfp_t gfp);
void twod_job_set_state(struct twod_job *job, struct twod_state *state);
void twod_job_set_surface(struct twod_job *job, unsigned int slot,
			  struct twod_surface *surf);

/* The DMA address of the job's surface in @slot (0 if the slot is empty) */
static inline dma_addr_t twod_job_dma(const struct twod_job *job, unsigned int slot)
{
	return job->surf[slot] ? job->surf[slot]->dma : 0;
}
int twod_job_submit(struct twod_job *job);
int twod_job_submit_nowait(struct twod_job *job);

static inline void *twod_job_priv(struct twod_job *job)
{
	return job->priv;
}

void twod_job_put(struct twod_job *job);
void twod_test_set_end_delay(unsigned int ms);	/* TEST ONLY */

#endif /* __DRM_TWOD_H */
