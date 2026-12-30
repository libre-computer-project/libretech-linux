// SPDX-License-Identifier: GPL-2.0
/*
 * The init of the null2d QEMU run: load twod_core.ko (if the initramfs has
 * one) and null2d.ko, run every null2d arm (write "all" to /sys/kernel/debug/null2d/run;
 * the RESULT lines go to the kernel log, on the console), or the arms that
 * null2d_arms=<arm>[,<arm>...] on the kernel command line names, then power off.
 * Built static: aarch64-linux-gnu-gcc -static -O2 -o init init.c
 */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/mount.h>
#include <sys/reboot.h>
#include <sys/syscall.h>

/* Standalone copy of include/uapi/drm/twod_drm.h for ABI verification */
#define DRM_IOCTL_BASE			'd'
#define DRM_COMMAND_BASE		0x40
#define DRM_IOW(nr, type)		_IOW(DRM_IOCTL_BASE, nr, type)
#define DRM_IOWR(nr, type)		_IOWR(DRM_IOCTL_BASE, nr, type)
#define DRM_TWOD_SEQNO_PAGE_MAGIC	0x54574F44U
#define DRM_TWOD_SUBMIT_OUT_FENCE	(1U << 4)
#define DRM_TWOD_CAP_PREPARE		(1U << 0)

struct drm_twod_seqno_err {
	uint64_t epoch, first_err_seqno;
};

struct drm_twod_seqno_page {
	uint32_t live, seq_word;
	uint64_t retired_seqno, kicked_seqno, kick_ns, busy_until_ns;
	struct drm_twod_seqno_err err[2];
};

struct drm_twod_array {
	uint64_t ptr;
	uint32_t count;
	uint32_t stride;
};

struct drm_twod_get_caps {
	uint32_t version, seqno_page_version;
	uint32_t min_width, min_height, max_width, max_height;
	uint32_t quantum_us, max_rects, max_credits, features;
	uint32_t max_job_stride, reserved0;
	uint64_t extensions;
};

struct drm_twod_queue_create {
	uint32_t sched_class, credits, crtc_id, flags;
	uint32_t queue_id, reserved0;
	uint64_t seqno_mmap_offset;
	uint64_t extensions;
};

struct drm_twod_queue_destroy {
	uint32_t queue_id, flags;
};

struct drm_twod_state_create {
	uint64_t params_ptr;
	uint32_t params_size, flags, state_id, reserved0;
	uint64_t extensions;
};

struct drm_twod_state_destroy {
	uint32_t state_id, flags;
};

struct drm_twod_submit_job {
	uint32_t state_id, flags, estimate_us, timeout_ms;
	uint32_t src_surface_id, dst_surface_id;
	uint64_t table_id, seqno, epoch, extensions;
};

struct drm_twod_submit {
	uint32_t queue_id, flags;
	struct drm_twod_array jobs;
	int32_t in_fence_fd, out_fence_fd;
	uint64_t extensions;
};

struct drm_twod_wait {
	uint32_t queue_id, flags;
	uint64_t seqno, timeout_ns;
	int32_t status;
	uint32_t reserved0;
	uint64_t extensions;
};

struct drm_twod_grant {
	int32_t kms_fd;
	uint32_t flags;
};

struct drm_twod_surface_import {
	int32_t dmabuf_fd;
	uint32_t flags, surface_id, reserved0;
	uint64_t size, extensions;
};

#define DRM_IOCTL_TWOD_GET_CAPS		DRM_IOWR(DRM_COMMAND_BASE + 0x00, struct drm_twod_get_caps)
#define DRM_IOCTL_TWOD_QUEUE_CREATE	DRM_IOWR(DRM_COMMAND_BASE + 0x01, struct drm_twod_queue_create)
#define DRM_IOCTL_TWOD_QUEUE_DESTROY	DRM_IOW(DRM_COMMAND_BASE + 0x02, struct drm_twod_queue_destroy)
#define DRM_IOCTL_TWOD_STATE_CREATE	DRM_IOWR(DRM_COMMAND_BASE + 0x04, struct drm_twod_state_create)
#define DRM_IOCTL_TWOD_STATE_DESTROY	DRM_IOW(DRM_COMMAND_BASE + 0x05, struct drm_twod_state_destroy)
#define DRM_IOCTL_TWOD_SUBMIT		DRM_IOWR(DRM_COMMAND_BASE + 0x06, struct drm_twod_submit)
#define DRM_IOCTL_TWOD_WAIT		DRM_IOWR(DRM_COMMAND_BASE + 0x07, struct drm_twod_wait)
#define DRM_IOCTL_TWOD_GRANT		DRM_IOW(DRM_COMMAND_BASE + 0x08, struct drm_twod_grant)
struct drm_twod_prepare {
	uint32_t queue_id, flags;
	uint64_t next_vblank_ns, period_ns, early_margin_ns, extensions;
};

#define DRM_IOCTL_TWOD_SURFACE_IMPORT	DRM_IOWR(DRM_COMMAND_BASE + 0x09, struct drm_twod_surface_import)
#define DRM_IOCTL_TWOD_PREPARE		DRM_IOW(DRM_COMMAND_BASE + 0x0b, struct drm_twod_prepare)

static void kmsg(const char *s)
{
	int fd = open("/dev/kmsg", O_WRONLY);

	if (fd >= 0) {
		write(fd, s, strlen(s));
		close(fd);
	}
}

static int load(const char *path, const char *params)
{
	char msg[160];
	int fd, ret;

	/* twod_core is built in when another built-in driver selects it */
	if (access(path, R_OK))
		return 0;
	fd = open(path, O_RDONLY | O_CLOEXEC);
	ret = fd < 0 ? -1 : syscall(SYS_finit_module, fd, params, 0);
	snprintf(msg, sizeof(msg), "null2d-init: load %s %s\n", path, ret ? "FAILED" : "ok");
	kmsg(msg);
	if (fd >= 0)
		close(fd);
	return ret;
}

static void test_drm_render_node(const char *path)
{
	struct drm_twod_get_caps caps = {};
	struct drm_twod_queue_create qc = {};
	struct drm_twod_queue_destroy qd = {};
	struct drm_twod_state_create sc = {};
	struct drm_twod_state_destroy sd = {};
	struct drm_twod_submit sub = {};
	struct drm_twod_submit_job jobs[3] = {};
	struct {
		struct drm_twod_submit_job j;
		uint8_t tail[16];
	} ext_job = {};
	struct drm_twod_wait wt = {};
	struct drm_twod_grant gr = {};
	struct drm_twod_surface_import si = {};
	uint32_t st_param = 0x5a5a1234;
	char msg[256];
	int fd, caps_ok = 0, abi_ok = 0, seqno_ok = 0, fence_ok = 0, grant_ok = 0;

	fd = open(path, O_RDWR | O_CLOEXEC);
	if (fd < 0) {
		snprintf(msg, sizeof(msg),
			 "null2d-drm: RESULT %s open_err=%d verdict=FAIL\n",
			 path, errno);
		kmsg(msg);
		return;
	}

	/* 1. GET_CAPS */
	if (ioctl(fd, DRM_IOCTL_TWOD_GET_CAPS, &caps) == 0 &&
	    caps.version == 1 && caps.seqno_page_version == 1 &&
	    caps.quantum_us == 500 && caps.max_credits == 64 &&
	    caps.max_job_stride == sizeof(struct drm_twod_submit_job))
		caps_ok = 1;

	/* 2. GRANT + SURFACE_IMPORT error contracts */
	gr.kms_fd = -1;
	si.dmabuf_fd = -1;
	{
		int g1 = (ioctl(fd, DRM_IOCTL_TWOD_GRANT, &gr) < 0 && errno == EBADF);
		gr.kms_fd = fd; /* render node, not primary */
		int g2 = (ioctl(fd, DRM_IOCTL_TWOD_GRANT, &gr) < 0 && errno == EPERM);
		int s1 = (ioctl(fd, DRM_IOCTL_TWOD_SURFACE_IMPORT, &si) < 0 && errno == EBADF);
		grant_ok = g1 && g2 && s1;
	}

	/* 3. State + Queue create + seqno page mmap */
	sc.params_ptr = (uint64_t)(uintptr_t)&st_param;
	sc.params_size = sizeof(st_param);
	qc.sched_class = 2; /* BULK */
	qc.credits = 4;
	if (ioctl(fd, DRM_IOCTL_TWOD_STATE_CREATE, &sc) == 0 &&
	    ioctl(fd, DRM_IOCTL_TWOD_QUEUE_CREATE, &qc) == 0) {
		volatile struct drm_twod_seqno_page *sp;
		void *rw_map;
		int bad_res, bad_short, bad_tail, good_tail, rw_denied;

		rw_map = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED,
			      fd, qc.seqno_mmap_offset);
		rw_denied = (rw_map == MAP_FAILED && errno == EACCES);
		sp = mmap(NULL, 4096, PROT_READ, MAP_SHARED, fd,
			  qc.seqno_mmap_offset);

		/* 4. ABI checks: non-zero reserved, short stride, non-zero tail, zero tail */
		caps.reserved0 = 1;
		bad_res = (ioctl(fd, DRM_IOCTL_TWOD_GET_CAPS, &caps) < 0 &&
			   errno == EINVAL);

		sub.queue_id = qc.queue_id;
		sub.in_fence_fd = -1;
		sub.jobs.ptr = (uint64_t)(uintptr_t)jobs;
		sub.jobs.count = 1;
		sub.jobs.stride = 8;
		bad_short = (ioctl(fd, DRM_IOCTL_TWOD_SUBMIT, &sub) < 0 &&
			     errno == EINVAL);

		ext_job.j.state_id = sc.state_id;
		ext_job.tail[7] = 1;
		sub.jobs.ptr = (uint64_t)(uintptr_t)&ext_job;
		sub.jobs.count = 1;
		sub.jobs.stride = sizeof(ext_job);
		bad_tail = (ioctl(fd, DRM_IOCTL_TWOD_SUBMIT, &sub) < 0 &&
			    errno == EINVAL);

		ext_job.tail[7] = 0;
		good_tail = (ioctl(fd, DRM_IOCTL_TWOD_SUBMIT, &sub) == 0 &&
			     ext_job.j.seqno == 1);
		abi_ok = bad_res && bad_short && bad_tail && good_tail;

		/* 5. Batch submit with OUT_FENCE -> poll -> chain IN_FENCE + WAIT */
		jobs[0].state_id = sc.state_id;
		jobs[1].state_id = sc.state_id;
		jobs[1].table_id = 7;
		jobs[2].state_id = sc.state_id;
		sub.flags = DRM_TWOD_SUBMIT_OUT_FENCE;
		sub.in_fence_fd = -1;
		sub.out_fence_fd = -1;
		sub.jobs.ptr = (uint64_t)(uintptr_t)jobs;
		sub.jobs.count = 3;
		sub.jobs.stride = sizeof(jobs[0]);
		if (ioctl(fd, DRM_IOCTL_TWOD_SUBMIT, &sub) == 0 &&
		    sub.out_fence_fd >= 0 && jobs[2].seqno == 4) {
			struct pollfd pfd = { .fd = sub.out_fence_fd, .events = POLLIN };
			int out_fd = sub.out_fence_fd;

			if (poll(&pfd, 1, 2000) == 1 && (pfd.revents & POLLIN)) {
				struct drm_twod_submit_job j5 = { .state_id = sc.state_id };

				sub.flags = 0;
				sub.in_fence_fd = out_fd;
				sub.out_fence_fd = -1;
				sub.jobs.ptr = (uint64_t)(uintptr_t)&j5;
				sub.jobs.count = 1;
				sub.jobs.stride = sizeof(j5);
				if (ioctl(fd, DRM_IOCTL_TWOD_SUBMIT, &sub) == 0 &&
				    j5.seqno == 5) {
					wt.queue_id = qc.queue_id;
					wt.seqno = j5.seqno;
					wt.timeout_ns = 2000000000ULL;
					if (ioctl(fd, DRM_IOCTL_TWOD_WAIT, &wt) == 0 &&
					    wt.status == 0)
						fence_ok = 1;
				}
			}
			close(out_fd);
		}

		if (sp != MAP_FAILED) {
			seqno_ok = rw_denied &&
				   sp->live == DRM_TWOD_SEQNO_PAGE_MAGIC &&
				   sp->retired_seqno >= 5 &&
				   sp->kicked_seqno >= 5;
			munmap((void *)sp, 4096);
		}
		/* PREPARE feature bit + non-granted queue refusal (-EPERM) */
		{
			struct drm_twod_prepare prep = {
				.queue_id = qc.queue_id,
				.period_ns = 16666667ULL,
			};
			if ((caps.features & DRM_TWOD_CAP_PREPARE) &&
			    ioctl(fd, DRM_IOCTL_TWOD_PREPARE, &prep) == -1 &&
			    errno == EPERM)
				grant_ok = grant_ok && 1;
			else
				grant_ok = 0;
		}
		qd.queue_id = qc.queue_id;
		ioctl(fd, DRM_IOCTL_TWOD_QUEUE_DESTROY, &qd);
		sd.state_id = sc.state_id;
		ioctl(fd, DRM_IOCTL_TWOD_STATE_DESTROY, &sd);
	}

	close(fd);
	snprintf(msg, sizeof(msg),
		 "null2d-drm: RESULT %s caps=%d abi=%d seqno=%d fence=%d grant=%d verdict=%s\n",
		 path, caps_ok, abi_ok, seqno_ok, fence_ok, grant_ok,
		 (caps_ok && abi_ok && seqno_ok && fence_ok && grant_ok) ? "PASS" : "FAIL");
	kmsg(msg);
}

static void dump_f14_reset_stats(void)
{
	DIR *d = opendir("/sys/kernel/debug/twod");
	struct dirent *de;

	if (!d) {
		kmsg("null2d-f14: /sys/kernel/debug/twod ABSENT\n");
		return;
	}
	while ((de = readdir(d)) != NULL) {
		char path[256], buf[256], line[600];
		int fd;
		ssize_t n;

		if (de->d_name[0] == '.')
			continue;
		snprintf(path, sizeof(path), "/sys/kernel/debug/twod/%s/reset_stats",
			 de->d_name);
		fd = open(path, O_RDONLY);
		if (fd < 0)
			continue;
		n = read(fd, buf, sizeof(buf) - 1);
		close(fd);
		if (n > 0) {
			ssize_t i;

			buf[n] = '\0';
			for (i = 0; i < n; i++)
				if (buf[i] == '\n')
					buf[i] = ' ';
			snprintf(line, sizeof(line), "null2d-f14: RESULT dev=%s %s\n",
				 de->d_name, buf);
			kmsg(line);
		}
	}
	closedir(d);
}

/* The arms to run, comma-separated: null2d_arms= on the command line, or "all" */
static void run_arms(void)
{
	static char cmdline[4096];
	char *arms = NULL, *arm, msg[96];
	ssize_t n = 0;
	int fd;

	fd = open("/proc/cmdline", O_RDONLY);
	if (fd >= 0) {
		n = read(fd, cmdline, sizeof(cmdline) - 1);
		close(fd);
	}
	cmdline[n > 0 ? n : 0] = '\0';
	arms = strstr(cmdline, "null2d_arms=");
	if (arms) {
		arms += strlen("null2d_arms=");
		arms[strcspn(arms, " \n")] = '\0';
	} else {
		arms = "all";
	}
	snprintf(msg, sizeof(msg), "null2d-init: running %s arms\n",
		 strcmp(arms, "all") ? "the named" : "all");
	kmsg(msg);
	if (!strcmp(arms, "all"))
		arms = strdup(arms);
	for (arm = strtok(arms, ","); arm; arm = strtok(NULL, ",")) {
		fd = open("/sys/kernel/debug/null2d/run", O_WRONLY);
		if (fd < 0 || write(fd, arm, strlen(arm)) != (ssize_t)strlen(arm)) {
			snprintf(msg, sizeof(msg), "null2d-init: run %.40s FAILED\n", arm);
			kmsg(msg);
		}
		if (fd >= 0)
			close(fd);
	}
}

int main(void)
{
	int fd;

	mount("devtmpfs", "/dev", "devtmpfs", 0, NULL);
	mount("proc", "/proc", "proc", 0, NULL);
	mount("sysfs", "/sys", "sysfs", 0, NULL);
	mount("debugfs", "/sys/kernel/debug", "debugfs", 0, NULL);
	if (!load("/twod_core.ko", "") && !load("/null2d.ko", "")) {
		test_drm_render_node("/dev/dri/renderD128");
		test_drm_render_node("/dev/dri/renderD129");
		test_drm_render_node("/dev/dri/renderD130");
		/* the k3 arm's window: hold the watchdog's work 300 ms after its timer */
		fd = open("/sys/module/twod_core/parameters/twod_timeout_debug_delay", O_WRONLY);
		if (fd >= 0 && write(fd, "300", 3) == 3)
			kmsg("null2d-init: twod_timeout_debug_delay=300\n");
		else
			kmsg("null2d-init: twod_timeout_debug_delay ABSENT\n");
		if (fd >= 0)
			close(fd);
		run_arms();
		dump_f14_reset_stats();
	}
	kmsg("null2d-init: DONE\n");
	sync();
	reboot(RB_POWER_OFF);
	for (;;)
		pause();
}
