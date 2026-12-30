/* SPDX-License-Identifier: GPL-2.0-or-later */
/* meson-ge2d: what the hardware, V4L2 and kernel-API units share */
#ifndef __MESON_GE2D_PRIV_H
#define __MESON_GE2D_PRIV_H
/*
 * Copyright (C) 2020 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/dma-buf.h>
#include <linux/interrupt.h>
#include <linux/math.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/reset.h>
#include <linux/sched.h>
#include <linux/semaphore.h>
#include <linux/slab.h>
#include <linux/timer.h>
#include <linux/workqueue.h>
#include <linux/spinlock.h>
#include <linux/regmap.h>
#include <linux/soc/amlogic/meson-canvas.h>

#include <linux/pm_runtime.h>
#include <media/media-device.h>
#include <linux/platform_device.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/v4l2-ctrls.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>

#include <linux/completion.h>
#include <linux/of_platform.h>
#include <linux/soc/amlogic/meson-ge2d.h>
#include <drm/twod.h>

#include "ge2d-regs.h"


/*
 * SRC2 compositing ioctl (F-04).
 *
 * Custom ioctl to specify a second source buffer for hardware compositing.
 * When SRC2 is set, the GE2D ALU blends SRC1 and SRC2 per-pixel and writes
 * the result to DST.  The blend operation is defined by blend_op (packed
 * ALU factors matching the BSP blendop() layout).
 */
#define MESON_GE2D_SRC2_FLAG_FILL_COLOR		BIT(0)
#define MESON_GE2D_SRC2_FLAG_SRC2_X_REV	BIT(1)
#define MESON_GE2D_SRC2_FLAG_SRC2_Y_REV	BIT(2)
#define MESON_GE2D_SRC2_FLAG_SRC1_PREMULTIPLIED	BIT(3)
#define MESON_GE2D_SRC2_FLAG_SRC2_CMULT_ADMODE	BIT(4)
#define MESON_GE2D_SRC2_FLAG_SRC2_KEY_MODE	BIT(5)
#define MESON_GE2D_SRC2_FLAG_DST_ROUND		BIT(6)

struct meson_ge2d_src2_info {
	__s32 fd;		/* DMABUF fd, -1 disable, -2 keep current */
	__u32 pixelformat;	/* V4L2 fourcc (packed single-plane only) */
	__u32 width;		/* SRC2 surface width in pixels */
	__u32 height;		/* SRC2 surface height in pixels */
	__u32 bytesperline;	/* SRC2 stride in bytes */
	__s32 x_offset;		/* SRC2 read start X within the surface */
	__s32 y_offset;		/* SRC2 read start Y within the surface */
	__u32 blend_op;		/* packed ALU factors */
	__u32 src2_gb_alpha;	/* SRC2 global alpha 0-255 (G12B+, 0=off) */
	__u32 const_color;	/* ALU constant color ARGB8888 */
	__u32 def_color;	/* SRC2 default fill color 0xRRGGBBAA */
	__u32 color_key;	/* SRC2 color key value (0 = disabled) */
	__u32 color_key_mask;	/* SRC2 color key mask */
	__u32 repeat_x;		/* SRC2 X pixel repeat: 0=1x,1=2x,2=4x,3=8x */
	__u32 repeat_y;		/* SRC2 Y pixel repeat: 0=1x,1=2x,2=4x,3=8x */
	__u32 flags;		/* MESON_GE2D_SRC2_FLAG_* */
	__u32 reserved[2];	/* must be zero */
};

#define VIDIOC_MESON_GE2D_SET_SRC2 \
	_IOW('V', BASE_VIDIOC_PRIVATE + 0, struct meson_ge2d_src2_info)
#define VIDIOC_MESON_GE2D_GET_SRC2 \
	_IOR('V', BASE_VIDIOC_PRIVATE + 1, struct meson_ge2d_src2_info)

/*
 * CLUT8 palette ioctl (F-10).
 *
 * Uploads a 256-entry palette used when SRC1 format is V4L2_PIX_FMT_PAL8.
 * The hardware reads each SRC1 byte as an index, looks up the 32-bit
 * palette entry, and feeds it into the normal SRC1 path (CSC, scaler,
 * ALU).  The palette persists per file-handle across blits until
 * replaced or until the handle is closed.  Only SRC1 uses the LUT;
 * SRC2 has no equivalent.
 *
 * Palette entry byte layout (hardware-defined, probed on G12B
 * 2026-04-24):
 *
 *   bits [31:24] -> output B (blue)
 *   bits [23:16] -> output G (green)
 *   bits [15:8]  -> output R (red)
 *   bits [7:0]   -> ignored (no alpha representation in the LUT)
 *
 * The LUT pipeline has no alpha channel -- output alpha / unused-X is
 * fixed to 0xFF regardless of palette contents.  The LSB of each entry
 * is ignored; userspace should populate bits [31:8] of data[i] with a
 * 24-bit BGR color (blue in the MSB) and leave bits [7:0] zero.
 *
 * The palette is engaged automatically whenever SRC1 format is PAL8.
 * SET_CLUT8 must be issued before STREAMON on the OUTPUT queue or the
 * first PAL8 blit will use undefined palette contents.
 */
struct meson_ge2d_clut8_info {
	/*
	 * Palette entries.  Each is a 32-bit word; the hardware uses only
	 * bits [31:8]: [31:24]=B, [23:16]=G, [15:8]=R, [7:0] ignored.
	 * Output alpha is fixed to 0xFF by the LUT pipeline.
	 */
	__u32 data[256];
	__u32 count;		/* number of valid entries, 1-256 */
	__u32 flags;		/* reserved, must be 0 */
	__u32 reserved[3];	/* reserved, must be 0 */
};

#define VIDIOC_MESON_GE2D_SET_CLUT8 \
	_IOW('V', BASE_VIDIOC_PRIVATE + 2, struct meson_ge2d_clut8_info)

#define GE2D_NAME	"meson-ge2d"

#define DEFAULT_WIDTH	128
#define DEFAULT_HEIGHT	128
#define DEFAULT_STRIDE	512

#define MAX_WIDTH	8192

/*
 * The height axis is not the engine's to advertise freely: every surface this
 * driver accepts is programmed into a canvas LUT entry, and that entry holds
 * the height in the 13 bits between CANVAS_HEIGHT_BIT and CANVAS_WRAP_BIT
 * (meson-canvas.h). Past 8191 the value does not get a wider field -- it
 * shifts into the field above it, so an 8192-line surface ends up with wrap=1
 * and height=0 and blits nothing. The driver said 8191 until the 6.12-lc ->
 * 6.18 port rounded both maxima to the engine's own 8K bound; this is the
 * stride bound below, applied to the other axis.
 */
#define MAX_HEIGHT	MESON_CANVAS_MAX_HEIGHT

/* meson-canvas stride field is 12-bit: max (stride+7)/8 = 4095, max stride = 32760 */
#define MAX_STRIDE	32760

/*
 * Custom V4L2 control: GE2D ALU logic operation mode.
 *
 * Selects the bitwise logic operation applied when performing a blit
 * with no alpha blending (alpha == 255).  When alpha < 255, this
 * control is ignored and Porter-Duff source-over blending is used.
 *
 * Control ID: V4L2_CID_USER_MESON_GE2D_BASE + 0
 * Type: menu
 * Values: see GE2D_LOGIC_OP_* enum below.
 *
 * Default: GE2D_LOGIC_OP_COPY (standard copy blit, hardware default).
 *
 * Note: CLEAR (0x00) and SET (0xFF) do not use the source buffer data
 * and produce a uniform output regardless of source pixels.  XOR
 * produces the bitwise XOR of source and destination.  AND/OR operate
 * bitwise between source and destination pixels.
 */
#define V4L2_CID_USER_MESON_GE2D_LOGIC_OP	(V4L2_CID_USER_MESON_GE2D_BASE + 0)
#define V4L2_CID_USER_MESON_GE2D_COLORKEY	(V4L2_CID_USER_MESON_GE2D_BASE + 1)
#define V4L2_CID_USER_MESON_GE2D_COLORKEY_MASK	(V4L2_CID_USER_MESON_GE2D_BASE + 2)
#define V4L2_CID_USER_MESON_GE2D_FILLCOLOR	(V4L2_CID_USER_MESON_GE2D_BASE + 3)
#define V4L2_CID_USER_MESON_GE2D_SCALE_FILTER	(V4L2_CID_USER_MESON_GE2D_BASE + 4)
#define V4L2_CID_USER_MESON_GE2D_BITMASK	(V4L2_CID_USER_MESON_GE2D_BASE + 5)
#define V4L2_CID_USER_MESON_GE2D_ANTIFLICKER	(V4L2_CID_USER_MESON_GE2D_BASE + 6)

enum ge2d_logic_op_menu {
	GE2D_LOGIC_OP_COPY  = 0,	/* LOGIC_OPERATION_COPY  -- src copy (default) */
	GE2D_LOGIC_OP_CLEAR = 1,	/* LOGIC_OPERATION_CLEAR -- output zero */
	GE2D_LOGIC_OP_SET   = 2,	/* LOGIC_OPERATION_SET   -- output 0xFF */
	GE2D_LOGIC_OP_XOR   = 3,	/* LOGIC_OPERATION_XOR   -- src ^ dst */
	GE2D_LOGIC_OP_AND   = 4,	/* LOGIC_OPERATION_AND   -- src & dst */
	GE2D_LOGIC_OP_OR    = 5,	/* LOGIC_OPERATION_OR    -- src | dst */
};

/* Map from GE2D_LOGIC_OP_* menu index to hardware LOGIC_OPERATION_* value */
static const u8 ge2d_logic_op_hw[] = {
	[GE2D_LOGIC_OP_COPY]  = LOGIC_OPERATION_COPY,
	[GE2D_LOGIC_OP_CLEAR] = LOGIC_OPERATION_CLEAR,
	[GE2D_LOGIC_OP_SET]   = LOGIC_OPERATION_SET,
	[GE2D_LOGIC_OP_XOR]   = LOGIC_OPERATION_XOR,
	[GE2D_LOGIC_OP_AND]   = LOGIC_OPERATION_AND,
	[GE2D_LOGIC_OP_OR]    = LOGIC_OPERATION_OR,
};

static const char * const ge2d_logic_op_menu_items[] = {
	"Copy",
	"Clear",
	"Set",
	"XOR",
	"AND",
	"OR",
	NULL,
};

/*
 * Color space conversion (CSC) is supported for BT.601 and BT.709.
 * The V4L2 colorspace/ycbcr_enc fields on the source format select
 * the matrix.  ALU blending is supported via the V4L2 alpha component
 * control -- when alpha < 255, the hardware performs Porter-Duff
 * source-over blending using the global alpha value.
 * Logic op mode is exposed via V4L2_CID_USER_MESON_GE2D_LOGIC_OP and
 * applies only when alpha == 255.
 */

struct meson_ge2d_match_data {
	bool has_baddr;
	/*
	 * GE2D register base offset within the mapped region.
	 * GXL: registers at (0xa0 + x) * 4, so reg_base = 0xa0 * 4 = 0x280
	 *       minus the GE2D_REG(0) offset of 0x8a0 * 4 = 0x2280 gives -0x2000.
	 *       We add reg_base to the ioremap pointer so GE2D_REG(x) hits the
	 *       right physical address.
	 * G12A/SM1/AXG: registers at (0x8a0 + x) * 4, reg_base = 0 (no adjustment).
	 */
	int reg_base;
	/*
	 * has_src2_alp: GE2D_ALU_OP_CTRL uses the extended SRC2 alpha layout.
	 * When true (G12A/G12B/SM1): src2_cmult_asel is 2-bit [24:23] and
	 * src2_cmult_ad bit [27] is present.
	 * When false (GXL/AXG): src2_cmult_asel is 1-bit [24] only.
	 * (BSP ge2d_hw.c:1484-1486, ge2d.h:642-646)
	 */
	bool has_src2_alp;
	/*
	 * has_hang_flag: BSP sets GE2D_GEN_CTRL4 bit 0 (hang_flag) to 1 on
	 * G12A/G12B/SM1 per blit to disable the dp_out_done/scale_out_done
	 * hang fix that exists on those SoCs. GXL and AXG do not have the
	 * hang fix hardware, so they leave bit 0 = 0 (no effect).
	 * Register probe confirmed: GXL bits [15:0] live; G12B/SM1 bits [28:0] live.
	 * (BSP ge2d_hw.c: ge2d_set_gen() sets hang_flag from device data)
	 */
	bool has_hang_flag;
	/*
	 * has_deep_color: GEN_CTRL2 bit 2 switches the pixel pipeline to
	 * 10/12-bit processing. Available on GXM, G12A, G12B, SM1 and newer.
	 * Not available on GXBB or GXL. AXG has it per BSP but we have no
	 * AXG GE2D hardware to test, so leave disabled there for now.
	 */
	bool has_deep_color;
	/*
	 * has_canvas_swap: the engine's canvases take the 16-bit byte swap, which
	 * YUYV needs. Measured on G12B and SM1. AXG has no canvases; GXL untested.
	 */
	bool has_canvas_swap;
	unsigned long max_rate;	/* max VAPB clock rate (Hz) */
	unsigned long turbo_rate;	/* overclock rate (Hz), 0 = no turbo */
	/*
	 * own_domain: GE2D's power domain is its own (SM1's PWRC_SM1_GE2D_ID),
	 * so the domain going off stops the engine. GXL and G12A/G12B put GE2D
	 * in the VPU domain, which the display holds on: a runtime suspend
	 * there proves nothing about the engine.
	 */
	bool own_domain;
	/*
	 * is_a9: the A311Y3 (A9) block. It has no canvases: each plane has an
	 * address and a stride register (GE2D_PLANE_*), at other offsets than
	 * AXG's, and there is none for a third destination plane. SRC2 and the
	 * destination have a matrix of their own, busy is in STATUS2, and the
	 * memory port runs from a third clock. has_baddr is set as well: it says
	 * that no canvas is involved.
	 */
	bool is_a9;
};

static const struct meson_ge2d_match_data ge2d_axg  = { .has_baddr = true,  .reg_base = 0,       .has_src2_alp = false, .has_hang_flag = false, .has_deep_color = false, .max_rate = 400000000, .turbo_rate = 667000000 };
static const struct meson_ge2d_match_data ge2d_gxl  = { .has_baddr = false, .reg_base = -0x2000, .has_src2_alp = false, .has_hang_flag = false, .has_deep_color = false, .max_rate = 400000000, .turbo_rate = 667000000 };
static const struct meson_ge2d_match_data ge2d_g12a = { .has_baddr = false, .reg_base = 0,       .has_src2_alp = true,  .has_hang_flag = true,  .has_deep_color = true,  .has_canvas_swap = true,  .max_rate = 500000000, .turbo_rate = 667000000 };
static const struct meson_ge2d_match_data ge2d_sm1  = { .has_baddr = false, .reg_base = 0,       .has_src2_alp = true,  .has_hang_flag = true,  .has_deep_color = true,  .has_canvas_swap = true,  .max_rate = 500000000, .turbo_rate = 667000000, .own_domain = true };
/*
 * No max_rate: the engine's clock is VAPB behind a gate, the display and the
 * camera run from VAPB too, and its rate is set in the device tree.
 */
static const struct meson_ge2d_match_data ge2d_a9 = {
	.has_baddr = true,
	.reg_base = -0x2000,
	.has_src2_alp = true,
	.has_hang_flag = true,
	.has_deep_color = true,
	.is_a9 = true,
};

struct ge2d_fmt {
	u32 fourcc;
	bool alpha;
	bool yuv;
	bool le;
	bool nv;		/* NV12/NV21/NV16/NV61 semi-planar */
	bool planar;		/* 3-plane I420/YV12/YUV422P */
	bool deep_color;	/* requires GEN_CTRL2 bit 2 (10/12-bit pipeline) */
	unsigned int depth;	/* bits per pixel (Y plane for multi-plane) */
	unsigned int hw_fmt;
	unsigned int hw_map;
	/*
	 * For semi-planar (nv): UV plane height divisor relative to Y.
	 *   1 = same height (NV16/NV61), 2 = half height (NV12/NV21).
	 * For planar: Cb/Cr plane height divisor.
	 *   1 = same height (YUV422P), 2 = half height (I420/YV12).
	 * Unused (0) for single-plane formats.
	 */
	unsigned int uv_vdiv;
	/*
	 * For planar: Cb/Cr plane width divisor relative to Y.
	 *   2 = half width (I420/YV12/YUV422P).
	 * For semi-planar: unused (chroma is interleaved at full width).
	 * Unused (0) for single-plane formats.
	 */
	unsigned int uv_hdiv;
	unsigned int num_planes;
};

/* A port's layout: part of the parameters; its buffer is the job's */
struct ge2d_frame {
	/* Image Format */
	struct v4l2_pix_format_mplane pix_mp;

	/* Crop */
	struct v4l2_rect crop;

	/* Image format */
	const struct ge2d_fmt *fmt;
};

/*
 * A V4L2 job's parameters: everything the GE2D program reads except the
 * buffers and the context's canvas IDs. The ioctls and controls set them in
 * the context; each job carries a twod state holding a snapshot of them,
 * which is what the program reads (twod_state_params()).
 */
struct ge2d_params {
	struct ge2d_frame in;
	struct ge2d_frame out;

	/* Control values */
	u32 hflip;
	u32 vflip;
	u32 xy_swap;
	u32 alpha;
	/*
	 * logic_op: ALU logic operation for LOGIC mode blits.
	 * Set via V4L2_CID_USER_MESON_GE2D_LOGIC_OP control.
	 * LOGIC_OPERATION_COPY (1) is the default (standard blit behaviour).
	 * Only applies when alpha == 255 (no blend mode active).
	 */
	u32 logic_op;

	/* Color keying: key_enable derived from colorkey_mask != 0 */
	u32 colorkey;       /* SRC1 key color value (ARGB) */
	u32 colorkey_mask;  /* SRC1 key mask (0 = disabled) */
	u32 fillcolor;      /* SRC1 fill color (0 = disabled, nonzero = fill mode) */
	u32 scale_filter;   /* scaling filter: 0=bilinear 1=bicubic 2=triangle */
	u32 bitmask;        /* destination bitmask (0 = disabled) */
	u32 antiflicker;    /* anti-flicker filter (0 = disabled, 1 = enabled) */

	/* CLUT8 palette (F-10): 256-entry ARGB8888 LUT for SRC1 PAL8 */
	u32 clut8[256];
	u32 clut8_count;
	bool clut8_present;

	/* SRC2 compositing (F-04): its layout and the blend */
	const struct ge2d_fmt *src2_fmt;
	u32 src2_width, src2_height, src2_bytesperline;
	s32 src2_x_offset, src2_y_offset;
	u32 blend_op;
	u32 src2_gb_alpha;
	u32 const_color;		/* GE2D_ALU_CONST_COLOR ARGB8888 */
	u32 def_color;			/* GE2D_SRC2_DEF_COLOR 0xRRGGBBAA */
	u32 src2_color_key, src2_color_key_mask;
	u32 src2_repeat_x, src2_repeat_y;
	u32 src2_flags;			/* MESON_GE2D_SRC2_FLAG_* */
	bool blend_mode;
};

/*
 * The V4L2 m2m half's own state -- the twod client, an auxiliary driver bound
 * to the engine's client device (drivers/media/platform/amlogic/meson-ge2d/).
 * Everything an open file can still reach belongs here and not in struct
 * meson_ge2d: video_unregister_device() returns without waiting for openers
 * (no wait exists in v4l2-dev.c), so ge2d_release() runs after the engine's
 * platform driver unbound and its devm state went. The engine is held with
 * twod_engine_get() -- the core's object, which outlives the backend and
 * refuses every call once the backend is gone -- and the block's limits are
 * copies taken at bind, the same way the core copies engine names and
 * capacities at probe.
 */
struct ge2d_v4l2 {
	struct kref ref;		/* the bind's, and one per open file */
	bool bound;			/* the auxiliary driver's remove has not run */
	struct twod_engine *eng;	/* NULL once the bind's reference went */
	struct device *dev;		/* the platform device, for messages only */
	struct v4l2_device v4l2_dev;
#ifdef CONFIG_MEDIA_CONTROLLER
	struct media_device mdev;
#endif
	struct v4l2_m2m_dev *m2m_dev;	/* freed at the last reference, not at remove */
	struct video_device *vfd;
	struct mutex mutex;		/* the vb2 queues' lock, and open/release's */
	/* the block's limits, read while streaming: copied at bind */
	struct meson_canvas *canvas;
	u32 max_width;
	u32 max_height;
	bool has_baddr;
	bool has_deep_color;
	bool is_a9;
};

struct ge2d_ctx {
	struct v4l2_fh fh;
	/*
	 * The V4L2 half's own state, never the backend's: this is what a closing
	 * file dereferences, and it may close after the engine's module went.
	 */
	struct ge2d_v4l2 *ge2d;
	struct ge2d_params p;			/* as the ioctls and controls set them */
	/*
	 * p's generation, bumped after every handler that can write p
	 * (ge2d_params_changed()), and the generation state snapshots
	 */
	unsigned long p_gen, state_gen;
	struct twod_state *state;		/* the last job's snapshot of p */
	struct twod_queue *queue;		/* the context's queue on the engine */
	struct mutex submit_lock;		/* non-blocking device_run / submit_work (K101) */
	struct list_head submit_list;
	struct work_struct submit_work;
	bool submit_in_flight;
	bool stopping;
	struct vb2_v4l2_buffer *in_buf, *out_buf;	/* the running job's buffers */
	struct v4l2_ctrl_handler ctrl_handler;

	unsigned long sequence_out, sequence_cap;

	/* Canvas IDs for canvas mode cleanup */
	u8 src1_canvas, src2_canvas, dst1_canvas;
	/* Extra canvases for semi-planar chroma planes */
	u8 src1_canvas_uv, dst2_canvas;
	/* Extra canvases for 3-plane (planar) Cb and Cr */
	u8 src1_canvas_cb, src1_canvas_cr;
	u8 dst_canvas_cb, dst_canvas_cr;
	bool has_src_uv_canvas;
	bool has_dst2_canvas;
	bool has_src_planar_canvas;
	bool has_dst_planar_canvas;
	/*
	 * canvases_allocated: true after the first blit allocates canvas IDs.
	 * Canvas IDs are cached across blits within one streaming session;
	 * only the DMA addresses (meson_canvas_config) are updated per blit.
	 * Freed in ge2d_stop_streaming() on the OUTPUT queue.
	 */
	bool canvases_allocated;

	/* SRC2 compositing (F-04): the imported buffer */
	/*
	 * The import and its mapping, reference-counted (see
	 * struct ge2d_src2_map): the context holds one reference and the
	 * surface holds one, so a job that was built from this binding keeps
	 * the DMA addresses it was programmed with alive until it ends.
	 */
	struct ge2d_src2_map *src2_map;
	struct twod_surface *src2_surf;	/* the surface over that mapping (NULL if none) */
	/*
	 * How many of this context's jobs were submitted holding src2_surf, and
	 * have not ended yet: 0, or one per queued-or-running blit (v4l2-mem2mem
	 * runs one job of a context at a time). This is the number SET_SRC2
	 * refuses on -- see ge2d_src2_busy(). Counted here rather than read off
	 * the surface's kref because the core puts a job's surface references at
	 * its fence's release, after the job ended and after the buffers went
	 * back: a rebind waiting on that would be refused for a job the caller
	 * has already dequeued.
	 */
	atomic_t src2_jobs;
	int src2_bound_fd;		/* the fd the last import came from; the identity a
					 * re-bind is compared against is the dma-buf
					 * itself, so this one is for the readback only
					 */
};

/*
 * 6.18: v4l2_ioctl_ops handlers are dispatched with priv/fh == NULL
 * (v4l2-ioctl.c passes (file, NULL, ...) at every site), so the context
 * must be recovered from the struct file.  Mirrors upstream commit
 * "media: meson-ge2d: use file_to_v4l2_fh()".
 */
/*
 * After a handler wrote ctx->p: the next job snapshots it again. Bumped
 * after the writes (release), so a job that reads the new generation
 * (acquire) sees them all; one that snapshots mid-update keeps the old
 * generation and snapshots again next time.
 */
static inline void ge2d_params_changed(struct ge2d_ctx *ctx)
{
	smp_store_release(&ctx->p_gen, ctx->p_gen + 1);
}

static inline struct ge2d_ctx *file_to_ge2d_ctx(struct file *filp)
{
	return container_of(file_to_v4l2_fh(filp), struct ge2d_ctx, fh);
}

#define GE2D_SHADOW_N	0x100	/* GE2D_REG(0x00) .. GE2D_REG(0xff) */

/*
 * A job's register image, built by the backend's precommit and written by its
 * commit, in the order the program wrote it: plain writes, read-modify-writes
 * and the index/data port writes alike, so the commit puts the same sequence
 * on the bus the program did. The start bit is held apart as the kick.
 * 2 x 33 scaler entries + 257 CLUT writes + about 130 others fit.
 */
#define GE2D_IMG_MAX	512

enum ge2d_img_op {
	GE2D_IMG_WRITE,
	GE2D_IMG_RMW,
};

struct ge2d_img_entry {
	u32 reg;
	u32 mask;
	u32 val;
	u8 op;
};

struct ge2d_regimg {
	unsigned int n;
	bool kick_set;		/* the program wrote GE2D_CMD_CTRL */
	bool overflow;		/* more than GE2D_IMG_MAX entries: refused */
	u32 kick;
	struct ge2d_img_entry e[GE2D_IMG_MAX];
};

/* The canvases a kernel-API job's precommit allocates, freed by release_job */
struct ge2d_kapi_canvases {
	u8 src1, src1_uv, src2, dst1, dst2;
	bool src_nv, dst_nv;
};

struct ge2d_ctx;

/*
 * GE2D's job data in a twod job (twod_job_priv()). A V4L2 job names its
 * context (for the canvas cache); an in-kernel client's job (in_kernel) has
 * a struct meson_ge2d_job for its state and carries the canvases its
 * precommit allocates.
 */
struct ge2d_hwjob {
	struct ge2d_ctx *ctx;			/* V4L2 */
	struct twod_job *tj;			/* V4L2: self-link while on submit_list */
	struct list_head submit_node;		/* V4L2: on ctx->submit_list */
	bool src2_held;				/* V4L2: the job took ctx->src2_surf, so its
						 * end drops one src2_jobs reference
						 */
	struct ge2d_kapi_canvases cv;		/* in-kernel / drm: its canvases */
	struct meson_ge2d_job drm_kp;		/* drm render-node translated job */
	u32 strip_rows;				/* drm: rows per strip of a split job */
};

/*
 * The SRC2 import: the dma-buf, its attachment to the GE2D device, and the
 * mapping the block was given one address out of.
 *
 * Reference-counted, because two lifetimes meet here and only one of them is
 * the context's. The surface pins the memory -- twod.h's contract, and the
 * reason a job a dead engine leaked cannot have its buffer handed back under
 * it -- but the mapping is not the memory: unmap_dma_buf() returns the DMA
 * addresses, to the IOMMU code or to the swiotlb pool, and the next mapper gets
 * the slot. Unmapping when the context drops its binding, while a job built
 * from that binding is still fetching, therefore lets the engine blend memory
 * somebody else now owns into the caller's destination -- a cross-client read
 * the caller asked for by closing a file at the wrong moment. So the mapping is
 * held by whoever uses it: the context, and every surface built on it, and
 * through the surface every job.
 *
 * @unpin is the core's release hook and runs in process context, from the
 * core's surface-free work (__twod_surface_create()), which is what makes the
 * sleeping unmap legal there.
 */
struct ge2d_src2_map {
	struct kref ref;
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	/*
	 * The extent the mapping actually covers (see ge2d-src2.h): the window
	 * the geometry describes is compared with this, not with the exporter's
	 * size, because the block can only be pointed at what the mapping made
	 * reachable. 0 with no buffer bound.
	 */
	u64 extent;
};

/* A V4L2 buffer: the core surface of each of its planes, made at buf_init */
struct ge2d_buf {
	struct v4l2_m2m_buffer m2m;
	struct twod_surface *surf[2];
};

static inline struct ge2d_buf *to_ge2d_buf(struct vb2_v4l2_buffer *vbuf)
{
	return container_of(vbuf, struct ge2d_buf, m2m.vb);
}

struct meson_ge2d {
	/*
	 * The block's own state, allocated by the platform driver's devm group.
	 * What the V4L2 half needs from here is copied into struct ge2d_v4l2 at
	 * bind: an open file outlives this struct (video_unregister_device()
	 * does not wait for openers), so nothing a closing file reaches may live
	 * here.
	 */
	struct device *dev;
	struct regmap *map;
	struct clk *clk;
	struct clk *clk_gate;	/* HHI_GCLK_MPEG1 bus gate (optional) */
	struct clk *clk_arb;	/* A9: the memory port's clock, else NULL */
	struct reset_control *rst;


	/* CMA-constrained usable max resolution (<= MAX_WIDTH/HEIGHT), computed
	 * at probe from the board's CMA pool so a src/dst DMA buffer always fits.
	 */
	u32 max_width;
	u32 max_height;

	bool has_baddr;
	/*
	 * has_src2_alp: extended ALU SRC2 alpha layout (G12A/G12B/SM1+).
	 * When true, GE2D_ALU_OP_CTRL bits [27] and [24:23] are present.
	 * When false (GXL/AXG), only bit [24] exists.
	 */
	bool has_src2_alp;
	/*
	 * has_hang_flag: set GE2D_GEN_CTRL4 bit 0 to 1 per blit on G12A/G12B/SM1
	 * to disable the dp_out_done/scale_out_done hang fix. False for GXL/AXG
	 * which lack the hang fix hardware (bit 0 has no effect there).
	 */
	bool has_hang_flag;
	/*
	 * has_deep_color: GEN_CTRL2 bit 2 enables 10/12-bit pixel pipeline.
	 * G12A/G12B/SM1+. Not on GXL.
	 */
	bool has_deep_color;
	bool has_canvas_swap;	/* see struct meson_ge2d_match_data */
	bool is_a9;		/* see struct meson_ge2d_match_data */
	unsigned long max_rate;
	unsigned long turbo_rate;
	bool turbo;
	/* the rate the last resume asked for, and what the clock then read (0: none yet) */
	unsigned long rate_req, rate_got;
	/*
	 * The scaler table in the coefficient RAM since the last reset (NULL:
	 * unknown). Written under the engine semaphore, on the one job that
	 * owns the engine; a reset or a power-up forgets it.
	 */
	const u32 *coef_loaded;
	u32 burst_ctrl4;	/* GEN_CTRL4 bits [28:16] for AXI burst config */
	struct meson_canvas *canvas;

	/*
	 * The engine in the twod core, which owns the job on it: its slot,
	 * runtime-PM reference, watchdog and end. GE2D's interrupt reports a
	 * completion to it (twod_engine_job_done()).
	 */
	struct twod_engine *eng;
	struct twod_bw_bucket *bw_bucket;
	/*
	 * What each GE2D register holds, as last written through ge2d_write(),
	 * so a job writes only what differs from the job before (each write
	 * costs about 0.2 us on SM1, a full V4L2 program about 85 of them).
	 * Written under the engine semaphore; a reset or a power-up forgets it.
	 */
	u32 shadow[GE2D_SHADOW_N];
	DECLARE_BITMAP(shadow_valid, GE2D_SHADOW_N);
	/*
	 * While a precommit runs, the image its writes go to instead of the
	 * engine (NULL otherwise); img is the one job's image an atomic-slot
	 * engine needs, used under the engine semaphore.
	 */
	struct ge2d_regimg *rec;
	struct ge2d_regimg img;
};

/* GE2D_REG(0) .. GE2D_REG(GE2D_SHADOW_N - 1): the register's shadow slot, or -1 */
static inline int ge2d_shadow_slot(unsigned int reg)
{
	int i = (int)(reg / 4) - 0x8a0;

	switch (reg) {
	case GE2D_CMD_CTRL:		/* the start: every write acts */
	case GE2D_SCALE_COEF_IDX:	/* index and data ports: every write moves on */
	case GE2D_SCALE_COEF:
	case GE2D_SRC1_LUT_ADDR:
	case GE2D_SRC1_LUT_DAT:
		return -1;
	}
	return i >= 0 && i < GE2D_SHADOW_N ? i : -1;
}

/* Write @val to @reg unless the register already holds it */
/* During a precommit: append to its image instead of touching the engine */
static inline bool ge2d_img_record(struct meson_ge2d *ge2d, u8 op, unsigned int reg,
				   u32 mask, u32 val)
{
	struct ge2d_regimg *img = ge2d->rec;

	if (!img)
		return false;
	if (op == GE2D_IMG_WRITE && reg == GE2D_CMD_CTRL) {
		img->kick = val;
		img->kick_set = true;
		return true;
	}
	if (img->n >= GE2D_IMG_MAX) {
		img->overflow = true;
		return true;
	}
	img->e[img->n++] = (struct ge2d_img_entry){ .reg = reg, .mask = mask, .val = val, .op = op };
	return true;
}

static inline void ge2d_write(struct meson_ge2d *ge2d, unsigned int reg, u32 val)
{
	int i = ge2d_shadow_slot(reg);

	if (ge2d_img_record(ge2d, GE2D_IMG_WRITE, reg, 0, val))
		return;
	if (i >= 0 && test_bit(i, ge2d->shadow_valid) && ge2d->shadow[i] == val)
		return;
	regmap_write(ge2d->map, reg, val);
	if (i >= 0) {
		ge2d->shadow[i] = val;
		__set_bit(i, ge2d->shadow_valid);
	}
}

/* A read-modify-write the shadow does not follow: the register is forgotten */
static inline void ge2d_update_bits(struct meson_ge2d *ge2d, unsigned int reg, u32 mask, u32 val)
{
	int i = ge2d_shadow_slot(reg);

	if (ge2d_img_record(ge2d, GE2D_IMG_RMW, reg, mask, val))
		return;
	regmap_update_bits(ge2d->map, reg, mask, val);
	if (i >= 0)
		__clear_bit(i, ge2d->shadow_valid);
}

/* After a reset or a power-up: the registers hold their reset values, not the shadow's */
static inline void ge2d_shadow_forget(struct meson_ge2d *ge2d)
{
	bitmap_zero(ge2d->shadow_valid, GE2D_SHADOW_N);
}

/* ge2d-hw.c: the backend (registered with the twod engine at probe), clocks, probe */

/*
 * ge2d-v4l2.c: the V4L2 m2m device, its own module (ge2d_v4l2), bound to the
 * engine's "twod_core.meson_ge2d_v4l2" client device
 */

#endif /* __MESON_GE2D_PRIV_H */
