// SPDX-License-Identifier: GPL-2.0+
/*
 * Amlogic Meson DRM Writeback Connector
 *
 * Two backends, chosen once at creation:
 *
 * - VDIN0 loopback (SM1, G12B): VDIN0 captures the VPP post-blend output --
 *   every plane, blended -- through the WB0_POST_BLEND write-back point,
 *   converts it from YUV to RGB with its matrix and writes it into the
 *   writeback framebuffer. Needs the TF-A VDIN unlock SMC
 *   (<linux/soc/amlogic/meson-vdin.h>; G12B: TF-A master-lc a52c5fd37).
 *
 * - VDIN0 encoder tap (GXL): no write-back point on this generation, but VDIN0
 *   takes the active encoder's output (VPU_VIU_VENC_MUX_CTRL [11:4]), i.e. what
 *   the display shows. No TrustZone lock.
 *
 * Both VDIN backends hold VIU-B, VDIN's clock, through the clock framework for
 * the connector's life: the clock driver offers it as the "vpu_clkb" clkdev
 * lookup (the VPU node's binding has no clocks). It is the vendor's design for
 * VIU-B's other consumer, the deinterlacer, and it keeps writeback independent
 * of the CSI-2 capture, which holds the same clock through its own node.
 *
 * - GE2D (every other SoC): copies the OSD1 primary-plane buffer only.
 *   VD1/VD2 video, the OSD2 overlay, blending, CTM/gamma and PQ are absent
 *   from that capture (finding #22 of an internal HDMI/VPU gap review).
 *
 * Copyright (C) 2025 Libre Computer
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dma-fence.h>
#include <linux/dma-resv.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <linux/soc/amlogic/meson-canvas.h>
#include <linux/soc/amlogic/meson-ge2d.h>
#include <drm/twod.h>
#include <linux/soc/amlogic/meson-vdin.h>

#include <drm/drm_atomic.h>
#include <drm/drm_edid.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/drm_writeback.h>

#include "meson_drv.h"
#include "meson_registers.h"
#include "meson_writeback.h"
#include "meson_wb_geom.h"	/* last: it includes nothing, the types come from above */

static const u32 meson_wb_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
};

/* VDIN writes 24-bit 4:4:4: one packed RGB format. */
static const u32 meson_wb_vdin_formats[] = {
	DRM_FORMAT_RGB888,
	DRM_FORMAT_NV12,	/* the post-blend YUV as it is, limited-range BT.709 */
};

/*
 * VDIN0 registers (BSP vdin_regs.h; VDIN0 bank at VCBUS word 0x1200, 0xff904800)
 * and the VPU loopback words (BSP viuin.c). Word indices for _REG().
 */
#define VDIN0_COM_CTRL0			0x1202
#define VDIN0_ASFIFO_CTRL0		0x1208
#define VDIN0_WIDTHM1I_WIDTHM1O		0x120a
#define VDIN0_MATRIX_CTRL		0x1210
#define VDIN0_MATRIX_COEF00_01		0x1211
#define VDIN0_MATRIX_COEF02_10		0x1212
#define VDIN0_MATRIX_COEF11_12		0x1213
#define VDIN0_MATRIX_COEF20_21		0x1214
#define VDIN0_MATRIX_COEF22		0x1215
#define VDIN0_MATRIX_OFFSET0_1		0x1216
#define VDIN0_MATRIX_OFFSET2		0x1217
#define VDIN0_MATRIX_PRE_OFFSET0_1	0x1218
#define VDIN0_MATRIX_PRE_OFFSET2	0x1219
#define VDIN0_LFIFO_CTRL		0x121a
#define VDIN0_COM_GCLK_CTRL		0x121b
#define VDIN0_INTF_WIDTHM1		0x121c
#define VDIN0_WR_CTRL2			0x121f
#define VDIN0_WR_CTRL			0x1220
#define VDIN0_WR_H_START_END		0x1221
#define VDIN0_WR_V_START_END		0x1222
#define VDIN0_ASFIFO_CTRL3		0x126f
#define VDIN0_COM_GCLK_CTRL2		0x1270

/*
 * VDIN0's scalers, between the input and the write (BSP vdin_regs.h, programmed as
 * vdin_ctl.c vdin_set_hscale() / vdin_set_vscale() do). Horizontal: down only.
 */
#define VDIN0_SCALE_COEF_IDX		0x1200	/* 0x100: the horizontal filter, from tap 0 */
#define VDIN0_SCALE_COEF		0x1201	/* 33 writes: the filter's phases */
#define VDIN0_SC_MISC_CTRL		0x120b
#define VDIN_HSCL_EN			BIT(6)
#define VDIN_HSCL_SHORT_LN_OUT_EN	BIT(5)
#define VDIN_HSCL_NEAREST_EN		BIT(4)
#define VDIN_HSCL_BANK_LEN		GENMASK(2, 0)
#define VDIN0_HSC_PHASE_STEP		0x120c	/* input / output width, 4.24 fixed point */
#define VDIN0_HSC_INI_CTRL		0x120d
#define VDIN_HSCL_RPT_P0_NUM		GENMASK(30, 29)
#define VDIN_HSCL_INI_RCV_NUM		GENMASK(28, 24)
#define VDIN0_VSC_PHASE_STEP		0x1223	/* input / output height, 5.20 fixed point */
#define VDIN0_VSC_INI_CTRL		0x1224
#define VDIN_VSC_EN			BIT(23)
#define VDIN_VSC_PHASE0_ALWAYS_EN	BIT(21)	/* set when scaling up */
#define VDIN_VSC_INI_SKIP_LINES		GENMASK(20, 16)
#define VDIN_VSC_INI_PHASE		GENMASK(15, 0)
#define VDIN0_SCIN_HEIGHTM1		0x1225	/* [12:0] the scaler's input height - 1 */
#define VDIN0_DUMMY_DATA		0x1226

/* BSP vdin_set_hscale(): bicubic, 33 phases */
static const u32 vdin_hscale_bicubic[33] = {
	0x00800000, 0x007f0100, 0xff7f0200, 0xfe7f0300, 0xfd7e0500, 0xfc7e0600, 0xfb7d0800,
	0xfb7c0900, 0xfa7b0b00, 0xfa7a0dff, 0xf9790fff, 0xf97711ff, 0xf87613ff, 0xf87416fe,
	0xf87218fe, 0xf8701afe, 0xf76f1dfd, 0xf76d1ffd, 0xf76b21fd, 0xf76824fd, 0xf76627fc,
	0xf76429fc, 0xf7612cfc, 0xf75f2ffb, 0xf75d31fb, 0xf75a34fb, 0xf75837fa, 0xf7553afa,
	0xf8523cfa, 0xf8503ff9, 0xf84d42f9, 0xf84a45f9, 0xf84848f8,
};

#define VPU_VIU2VDIN_HDN_CTRL		0x2780	/* [13:0] input line width */
#define VPU_VDIN_MISC_CTRL		0x2782
#define VPU_VIU_VDIN_IF_MUX_CTRL	0x2783
#define VIU_WR_BACK_MISC_CTRL		0x1a0d	/* BSP WR_BACK_MISC_CTRL */
#define VPP_WR_BAK_CTRL			0x1df9

/* VDIN_COM_CTRL0: mux VIU1 (7), data input on, components as the CSI-2 capture sets them */
#define VDIN_COM_CTRL0_LOOPBACK		0x00000917
/* VDIN_COM_CTRL0 reset value (read on SM1 and GXL VDIN0): no input selected */
#define VDIN_COM_CTRL0_RESET		0x00800900
/* VDIN_ASFIFO_CTRL3 [7:0]: VDI6 (the loopback port) FIFO control, BSP value */
#define VDIN_ASFIFO_VDI6_LOOPBACK	0xe4
#define VDIN_LFIFO_CTRL_VAL		0x00000780
/*
 * VDIN_WR_CTRL2: [15:12] MIF burst mode, 2 = four words per burst; bit 16 purpose
 * unknown (not in BSP vdin_regs.h), set as the CSI-2 capture's VDIN1 runs it
 * (0x00012013 there, [7:0] being its NV12 chroma canvas, unused for 4:4:4).
 */
#define VDIN_WR_CTRL2_VAL		0x00012000
/* VPU_VDIN_MISC_CTRL: VDIN0 MIF enable and output to MIF (BSP vdin_regs.h) */
#define VDIN0_MIF_ENABLE		BIT(19)
#define VDIN0_OUT_MIF			BIT(20)
#define VDIN0_OUT_AFBCE			BIT(21)
/* VPU_VIU_VDIN_IF_MUX_CTRL: VIU_MUX_SEL_WB0 (8) in all four selects */
#define VIU_VDIN_IF_MUX_WB0		0x08080808
/* VPP_WR_BAK_CTRL [3:0]: 5 = post-blend output (BSP viuin_set_wr_bak_ctrl) */
#define VPP_WR_BAK_POST_BLEND		5
/* WR_BACK_MISC_CTRL: bit 0 vd0 write-back hsync on, bit 1 vd1 off */
#define WR_BACK_MISC_VD0_HSYNC		BIT(0)
#define WR_BACK_MISC_VD1_HSYNC		BIT(1)

/* VDIN_WR_CTRL fields (BSP vdin_regs.h) */
#define VDIN_WR_CANVAS			GENMASK(7, 0)
#define VDIN_WR_REQ_EN			BIT(8)
#define VDIN_WR_REQ_URGENT		BIT(9)
#define VDIN_WR_FMT_444			(1 << 12)	/* [13:12] 1 = 4:4:4 to one canvas */
#define VDIN_WR_FMT_NV12		(2 << 12)	/* [13:12] 2 = Y canvas + CbCr canvas */
/*
 * NV12 rides on VDIN_WR_CTRL_BASE's HCONV_MODE [31:30] = 2 (horizontal CbCr
 * average) and VCONV_MODE [17:16] = 0 (the even lines' CbCr), as the CSI-2
 * capture writes NV12. SWAP_CBCR [18] stays clear (NV12, Cb first), as there:
 * it was once set to undo a Cb/Cr swap that the canvas byte order made
 * (VDIN_CANVAS_ENDIAN_NV12), which also reversed every four luma pixels.
 */
#define VDIN_WR_SWAP_CBCR		BIT(18)
/* VCONV_MODE [17:16] (BSP vdin_regs.h): 0 every even line's CbCr, 1 every odd line's */
#define VDIN_WR_VCONV_MODE		GENMASK(17, 16)
#define VDIN_WR_VCONV_EVEN		(0 << 16)
#define VDIN_WR_VCONV_ODD		(1 << 16)
#define VDIN_WR_LFIFO_SOFT_RST_EN	BIT(22)
#define VDIN_WR_FRAME_SOFT_RST_EN	BIT(23)
#define VDIN0_WR_VCP_WR_EN		BIT(25)		/* VDIN0 only: VDIN -> MIF write path */

/*
 * VDIN_MATRIX_CTRL. G12A and later convert with matrix 1 (BSP vdin_set_matrix:
 * matrix_sel = VDIN_SEL_MATRIX1 from G12A on); on SM1 the loopback data passes
 * matrix 0 unchanged, measured. Both share the COEF/OFFSET registers, chosen by
 * the coefficient index.
 */
#define VDIN_MATRIX0_EN			BIT(0)
#define VDIN_MATRIX1_EN			BIT(1)
#define VDIN_MATRIX_COEF_INDEX		GENMASK(3, 2)
#define VDIN_MATRIX_COEF_INDEX_MAT1	(1 << 2)
#define VDIN_MATRIX1_BYPASS		BIT(8)
#define VDIN_MATRIX0_BYPASS		BIT(9)

/*
 * Limited-range BT.709 YUV to full-range RGB, the coefficients of BSP vdin_ctl.c
 * VDIN_MATRIX_YUV709_RGB (pre-offsets -16/-128/-128; R = 1.164Y + 1.793V,
 * G = 1.164Y - 0.213U - 0.534V, B = 1.164Y + 2.115U), with the rows in B, G, R
 * order: output row n lands in byte n of each 3-byte pixel (measured -- the
 * BSP's R, G, B rows write a red stripe as bytes 199, 40, 40), and DRM RGB888
 * is B, G, R in memory.
 */
static const u32 vdin_yuv709_bgr[9] = {
	0x07c00600, 0x00000600,		/* pre-offsets Y, U | V */
	0x04a80876, 0x000004a8,		/* B: 1.164, 2.115 | 0;     G: 1.164 */
	0x1f261ddd, 0x04a80000,		/* G: -0.213, -0.534;       R: 1.164, 0 */
	0x0000072c,			/* R: 1.793 */
	0x00000000, 0x00000000,		/* post-offsets */
};

/*
 * GXL (pre-G12A) VIU loopback: VDIN takes an encoder's output, selected in
 * VPU_VIU_VENC_MUX_CTRL [7:4] and [11:8] (BSP viuin.c viuin_open(); the codes
 * before G12A: ENCI 1, ENCP 2, ENCT 4, ENCL 8). [1:0] is the active encoder.
 */
#define VENC_MUX_VDIN_TAP		GENMASK(11, 4)
#define VENC_TAP_ENCI			0x1
#define VENC_TAP_ENCP			0x2
#define VENC_TAP_ENCT			0x4
#define VENC_TAP_ENCL_GXL		0x8
/* VDIN_ASFIFO_CTRL3 [7:0] for a plain VIU1 source before G12B (BSP vdin_set_top) */
#define VDIN_ASFIFO_VDI6_VIU1_OLD	0xf4

/*
 * Canvas byte order for VDIN's 4:4:4 write: the full 128-bit swap, as the CSI-2
 * capture uses for its non-raw formats. Its raw-Bayer order (SWAP128 ^ SWAP32)
 * reverses the bytes of every 32-bit word of a 3-byte-per-pixel stream, measured.
 */
#define VDIN_CANVAS_ENDIAN_444		MESON_CANVAS_ENDIAN_SWAP128
/*
 * NV12's 8-bit planes: the same full 128-bit swap, as the CSI-2 capture writes
 * its NV12 (non-raw formats). SWAP128 ^ SWAP32 reversed the bytes of every
 * 32-bit word: four luma pixels and two CbCr pairs each came out in reverse
 * (measured on SM1: a comb of one white pixel in eight read back at x % 8 = 3,
 * and console glyphs mirrored), which wide test bars do not show.
 */
#define VDIN_CANVAS_ENDIAN_NV12		MESON_CANVAS_ENDIAN_SWAP128

/*
 * VDIN_LCNT_STATUS (BSP vdin_regs.h:130): [28:16] go_line_cnt, [12:0]
 * active_line_cnt, which reads 0 outside VDIN0's active lines. The write
 * request goes on only there: on GXL the VENC vsync arrives with VDIN0
 * hundreds of lines into its input frame (active line 432 and 814 read at
 * two vsyncs), and setting VDIN_WR_REQ_EN mid-frame locked the SoC up hard.
 * The BSP's own write-MIF reset (vdin_vsync_reset_mif()) likewise refuses
 * to run with the line count non-zero.
 */
#define VDIN0_LCNT_STATUS		0x1204
#define VDIN_LCNT_ACTIVE_LINE		GENMASK(12, 0)
/* Polled while waiting for that: 200 us is under any mode's vertical blanking */
#define VDIN_WB_START_POLL_NS		(200 * NSEC_PER_USEC)

/*
 * VDIN_COM_STATUS0 (BSP vdin_regs.h:136) bit 0, VDIN_FLD_EVEN: the field VDIN0
 * takes in. Set, the field belongs on the odd lines, despite the name (see
 * meson_wb_vdin_field_poll(): a canvas change lands a field late, and the
 * vertical-ramp reading that once called it the even lines' field was made
 * through that delay). On an interlaced mode it follows the ENCI field. It is not
 * the field of every active line: it turns to the NEXT field's parity while
 * the line count still reads the field's last active line (sampled on SM1 at
 * 576i: the flip at active line 284, the last, in 7 fields of 7), and in the
 * blanking it can flip back and forth. So it is read only in the first half
 * of a field's active lines (meson_wb_vdin_field_parity()).
 */
#define VDIN0_COM_STATUS0		0x1205
#define VDIN_FLD_EVEN			BIT(0)
/* Fields an interlaced capture may take to get one of each parity */
#define VDIN_WB_FIELDS_MAX		4
/*
 * With no line time to account by, a poll this long after the one before may
 * have slept through a field's blanking: just under the shortest field
 * period, 16.7 ms at 1080i60 / 480i.
 */
#define VDIN_WB_FIELD_GAP_NS		(16 * NSEC_PER_MSEC)
/* Times an interlaced capture restarts its fields after a missed blanking */
#define VDIN_WB_FIELD_MISSES_MAX	3
/* 100 ms of polls, over two frames at 24 Hz; then the job fails, write never on */
#define VDIN_WB_START_POLLS		500
/*
 * Inside a progressive frame's active lines the poll timer sleeps to this long
 * before their end (meson_wb_vdin_poll_ns()): two polls, over the 330 us a GXL
 * timer was measured to wake late, so it still lands in the blanking.
 */
#define VDIN_WB_END_MARGIN_NS		(2 * VDIN_WB_START_POLL_NS)
/*
 * With VDIN0's interrupts (mwb->vdin_irqs) a progressive job's poll timer only
 * watches for a write that makes no progress: 50 ms counts as that many polls,
 * so the job still fails after VDIN_WB_START_POLLS' 100 ms.
 */
#define VDIN_WB_IRQ_WATCH_NS		(50 * NSEC_PER_MSEC)

/* 0: the polls even where VDIN0's interrupts are in the DT (read per job step) */
static bool vdin_irq = true;
module_param(vdin_irq, bool, 0644);
MODULE_PARM_DESC(vdin_irq, "VDIN writeback: run progressive jobs from VDIN0's vsync and write-done IRQs");

/* A mode's line time in ns, which VDIN0's input has too (it takes the VPU's output); 0 unknown */
static u32 meson_wb_line_ns(const struct drm_display_mode *mode)
{
	u32 htotal = mode->crtc_htotal ?: mode->htotal;
	int clock = mode->crtc_clock ?: mode->clock;	/* kHz */

	if (!htotal || clock <= 0)
		return 0;
	return div_u64((u64)htotal * 1000000, clock);
}

/*
 * #23 fix: the GE2D capture is deferred off the commit-tail synchronous
 * path (see meson_wb_atomic_commit()) until the vsync IRQ has actually
 * latched priv->viu.osd1_addr into the live OSD1 canvas (meson_crtc_irq(),
 * right after the osd1_commit block programs VIU_OSD1 canvas 0). Before
 * that latch priv->viu.osd1_addr is only a software shadow of the NEXT
 * frame meson_crtc_irq() will program -- reading it synchronously in the
 * commit tail (the previous implementation) could capture a buffer ahead
 * of what is actually driving the display, or race a following commit's
 * shadow write before this one's data had been consumed.
 *
 * One pending job is queued per meson_wb_atomic_commit() call, with its
 * destination fixed for the life of the job and the OSD1 buffers it may read
 * held (meson_wb_ge2d_hold()). meson_writeback_vsync_latched() fills in the
 * source side from the just-latched priv->viu.osd1_* shadow, with the format
 * of the held buffer the address falls in, then schedules
 * meson_wb_blit_work() to run the actual (sleeping) GE2D call, release the
 * held buffers and signal completion.
 */
struct meson_wb_pending_job {
	struct list_head node;
	struct drm_writeback_connector *wb_conn;
	/*
	 * An external job (meson_writeback_ext_queue(), the V4L2 capture node):
	 * no DRM writeback job behind it; @done is called with the status instead
	 * of drm_writeback_signal_completion(). VDIN backends only. @done is
	 * NULL once its user detached (meson_writeback_ext_detach()): the job
	 * still completes, telling nobody.
	 */
	bool ext;
	void (*done)(void *ctx, int status);
	void *done_ctx;

	/* Destination (writeback target fb): fixed at atomic_commit time. */
	dma_addr_t dst_addr;
	/*
	 * GE2D backend: the target fb, borrowed from the queued writeback job
	 * (whose reference holds it until drm_writeback_signal_completion());
	 * the blit's destination surface takes its own reference as its pin.
	 */
	struct drm_framebuffer *dst_fb;
	u32 dst_w, dst_h, dst_stride;
	/* VDIN backends: the CRTC's active size, which VDIN0 scales to dst_w x dst_h (0: the same) */
	u32 in_w, in_h;
	/* VDIN backends: the CRTC mode's line time, VDIN0's input's too (0: unknown) */
	u32 line_ns;
	/* NV12 (VDIN backends): the CbCr plane */
	bool dst_nv12;
	dma_addr_t dst_addr_uv;
	u32 dst_stride_uv;
	enum meson_ge2d_fmt dst_fmt;

	/*
	 * Source (OSD1): filled in by meson_writeback_vsync_latched() once
	 * priv->viu.osd1_addr is confirmed latched, not before.
	 */
	bool src_ready;
	bool src_fmt_supported;
	dma_addr_t src_addr;
	u32 src_w, src_h, src_stride;
	enum meson_ge2d_fmt src_fmt;

	/*
	 * GE2D backend: the OSD1 buffers the vsync may latch for this job (the
	 * commit's old and new primary framebuffers, or the current one), held
	 * from the commit until the blit has read the source, so a flip cannot
	 * free the buffer under the read; each also carries @read_fence as a
	 * read in its reservation, which a renderer writing into it waits on.
	 * The latched address is matched against them at the vsync.
	 */
	struct drm_gem_object *src_gem[2];
	dma_addr_t src_base[2];
	size_t src_size[2];
	u32 src_drm_fmt[2];
	struct dma_fence *read_fence;

	/*
	 * VDIN backend, all under meson_wb_connector.lock: VDIN0 is programmed
	 * for this job (vdin_setup), whether its write has started (vdin_vsyncs
	 * 0; -1 not yet), and the completion status once src_ready is set.
	 */
	bool vdin_setup;
	/*
	 * The job's commit has flushed its planes (meson_writeback_crtc_flushed()),
	 * so its write may start; external jobs belong to no commit and start
	 * with it set. The atomic helpers commit a writeback before the planes,
	 * so a job armed after a modeset's CRTC enable could otherwise capture
	 * the first frame without them.
	 */
	bool vdin_flushed;
	/*
	 * An external job waiting under the commit gate with its vblank reference
	 * dropped (meson_wb_park()); it takes one again when a commit or the
	 * park timer lets it go (meson_wb_unpark()). Under the connector's lock.
	 */
	bool parked;
	int vdin_vsyncs;
	int vdin_status;
	/* Polls left before the job fails with no progress (0: not on the timer) */
	int vdin_start_polls;
	/*
	 * Interlaced mode: VDIN0 gets one field per frame. Each field is written
	 * to its own canvas over the same buffer, every other line, by the poll
	 * timer: vdin_field is the field being written (1 or 2, 0 before the
	 * start), vdin_field_active whether its active lines have begun.
	 */
	bool interlaced;
	int vdin_field;
	bool vdin_field_active;
	/* the canvas the write goes to: the even lines' (else the odd lines') */
	bool vdin_canvas_even;
	/* the parity read during the field being written; fields done right, by parity */
	bool vdin_field_even;
	u8 vdin_fields_done;
	/*
	 * When the field poll last ran and the active line it read there (0: the
	 * blanking), and how often it found a blanking missed since.
	 */
	ktime_t vdin_poll_at;
	u16 vdin_poll_line;
	u8 vdin_field_misses;
	/* the canvas the field under way began with: where the next field lands */
	bool vdin_canvas_prev;
};

enum meson_wb_backend {
	MESON_WB_GE2D,
	MESON_WB_VDIN,		/* SM1, G12B: VDIN0 on the VPP post-blend write-back point */
	MESON_WB_VDIN_ENC,	/* GXL: VDIN0 on the encoder-output tap */
};

struct meson_wb_connector {
	struct drm_writeback_connector base;
	struct meson_drm *priv;
	enum meson_wb_backend backend;
	u8 vdin_canvas;
	u8 vdin_canvas_uv;	/* NV12 CbCr plane; interlaced RGB: the odd field */
	/* interlaced NV12: the odd field's Y rows and its CbCr rows */
	u8 vdin_canvas_odd, vdin_canvas_uv_odd;
	/*
	 * VIU-B ("vpu_clkb", a clkdev lookup from the clock driver): VDIN's clock.
	 * Held by this connector itself, not borrowed from the CSI-2 capture.
	 */
	struct clk *viub;

	/* Protects pending_jobs against meson_wb_atomic_commit() (process
	 * context) vs. meson_writeback_vsync_latched() (hard IRQ).
	 */
	spinlock_t lock;
	struct list_head pending_jobs;
	struct work_struct blit_work;
	/* GE2D backend: the source read fences' timeline (meson_wb_ge2d_hold()), under meson_wb_fence_lock */
	u64 fence_context;
	u64 fence_seqno;
	/* VDIN backends: serializes arming VDIN0 for a job against idling it */
	struct mutex vdin_mutex;
	/* VDIN backends: polls VDIN0's line count for the write's frame start */
	struct hrtimer vdin_start;
	/*
	 * VDIN backend with VDIN0's own interrupts in the DT ("vdin0-vsync",
	 * "vdin0-wr"): a progressive job starts at VDIN0's vsync and ends at its
	 * write done, and @vdin_start only watches, every VDIN_WB_IRQ_WATCH_NS.
	 */
	bool vdin_irqs;
	/*
	 * External jobs: held across each @done call and by
	 * meson_writeback_ext_detach(), so once a detach returns no @done of
	 * its runs or will run.
	 */
	struct mutex ext_mutex;
	/*
	 * The external user's going-away callback (meson_writeback_ext_set_gone()),
	 * held across its call. Lock order: gone_mutex, then the user's own locks
	 * (the callback takes them), then ext_mutex.
	 */
	struct mutex gone_mutex;
	void (*ext_gone)(void *ctx);
	void *ext_gone_ctx;
	/*
	 * Told at each CRTC enable (with its size) and disable
	 * (meson_writeback_ext_set_changed()), under gone_mutex too.
	 */
	void (*ext_changed)(void *ctx, bool on, u32 width, u32 height);
	void *ext_changed_ctx;
	/*
	 * Skip unchanged frames (meson_writeback_ext_set_skip_unchanged()): a job
	 * starts only once the VPP's frame CRC differs from the picture the last
	 * job captured. Everything below is under @lock and read only while
	 * @crc_gate is set, so with it clear a vsync pays one test.
	 */
	bool has_crc;		/* the VPP CRC works here (SM1) */
	bool crc_gate;
	bool crc_armed;		/* VPP_CRC_CHK written at vblank @crc_trig */
	bool crc_valid;		/* @crc_last holds a captured picture's CRC */
	bool crc_moving;	/* the last two frames' CRCs differed */
	bool crc_prev_ok;	/* @crc_prev holds the frame before's CRC */
	u32 crc_last;
	u32 crc_prev;
	u64 crc_trig;
	u64 crc_record;		/* the vsync that reads a started job's picture, or 0 */
	/*
	 * Commit gate, with @crc_gate: the picture changes only at a CRTC flush
	 * (meson_writeback_crtc_flushed(); an fbdev console and DIRTYFB flush
	 * too, through the framebuffers' .dirty). Once the CRC shows the picture
	 * the last job captured and no flush is unaccounted for, the queued jobs
	 * park: they drop their vblank references, so a still display takes no
	 * vsync interrupt for them. A flush lets them go. A change no commit
	 * announces (a client writing the scanned-out buffer without DIRTYFB) is
	 * found by @park_timer, which compares the CRC every
	 * MESON_WB_PARK_CHECK_MS without the vsync. Under @lock.
	 */
	bool commit_seen;	/* a flush the CRC has not yet been read after */
	bool commit_new;	/* ...whose vsync @commit_vbl is still to be noted */
	u64 commit_vbl;
	bool parked;		/* jobs are parked: @park_timer is running */
	bool park_reading;	/* VPP_CRC_CHK written: @park_timer reads next */
	/* the last job ended on an empty post-blend (meson_wb_postblend_empty()) */
	bool empty_sent;
	int vsync_line;		/* ENCP line the last vsync IRQ ran at, or -1 */
	struct hrtimer park_timer;
	/*
	 * The CRTC's mode as of its last enable or disable
	 * (meson_writeback_crtc_changed()), for meson_wb_ext_mode(): a queue
	 * that took the CRTC's modeset lock to read it waited behind every
	 * blocking commit holding it, up to a frame (an fbdev console's damage
	 * commits). Under @lock; @mode_known false until the first.
	 */
	bool mode_known, mode_on, mode_interlaced;
	u32 mode_w, mode_h, mode_line_ns;
};

/*
 * #22 fix (Option A -- see meson_wb_atomic_commit()): map the OSD1 plane's
 * ACTUAL live DRM format to the meson_ge2d kernel API's format enum,
 * instead of hardcoding GE2D_FMT_XRGB8888 for every source pixel layout.
 * Only the three formats meson-ge2d.h can represent with the correct
 * channel order/depth are mapped; meson_ge2d_fmt has no distinct
 * enumerator for the byte-swapped BGR variants, the alpha-first RGBA/BGRA
 * variants, or RGB565's different bit depth that OSD1 also advertises
 * (supported_drm_formats[] in meson_plane.c), so those report
 * "unsupported" rather than being silently reinterpreted as XRGB8888.
 */
static bool meson_wb_ge2d_src_fmt(u32 drm_fmt, enum meson_ge2d_fmt *out)
{
	switch (drm_fmt) {
	case DRM_FORMAT_XRGB8888:
		*out = GE2D_FMT_XRGB8888;
		return true;
	case DRM_FORMAT_ARGB8888:
		*out = GE2D_FMT_ARGB8888;
		return true;
	case DRM_FORMAT_RGB888:
		*out = GE2D_FMT_RGB888;
		return true;
	default:
		return false;
	}
}

/* ---- GE2D backend: holding the OSD1 source across the deferred blit ---- */

static const char *meson_wb_fence_driver_name(struct dma_fence *fence)
{
	return "meson-writeback";
}

static const char *meson_wb_fence_timeline_name(struct dma_fence *fence)
{
	return "ge2d-source-read";
}

/*
 * The read fences' lock. A fence can outlive the connector (a sync_file or a
 * dma_resv_get_fences() snapshot taken from a source buffer), and a waiter
 * takes fence->lock, so it lives as long as the module, not in the
 * devm-allocated connector.
 */
static DEFINE_SPINLOCK(meson_wb_fence_lock);

static const struct dma_fence_ops meson_wb_read_fence_ops = {
	.get_driver_name = meson_wb_fence_driver_name,
	.get_timeline_name = meson_wb_fence_timeline_name,
};

/*
 * Hold the OSD1 buffers the vsync after this commit may latch for @pjob:
 * the commit's old and new primary framebuffers when the commit changes the
 * primary plane (the commit's writeback runs before its planes are
 * programmed, so the first vsync may come either side of the flip), else
 * the current one. Each buffer's GEM object is referenced and gets a read
 * fence, signalled once the blit has read the source. Commit tail, process
 * context: the plane states cannot be swapped by a later commit until this
 * one is done. A fence that cannot be reserved, or whose reservation is
 * locked, is skipped: the reference still keeps the memory, only a
 * renderer's wait is lost.
 */
static void meson_wb_ge2d_hold(struct meson_wb_connector *mwb,
			       struct drm_atomic_commit *state,
			       struct meson_wb_pending_job *pjob)
{
	struct drm_plane *primary = mwb->priv->primary_plane;
	struct drm_plane_state *old_ps, *new_ps;
	struct drm_framebuffer *fbs[2] = { NULL, NULL };
	unsigned long flags;
	int i, n = 0;

	new_ps = drm_atomic_get_new_plane_state(state, primary);
	if (new_ps) {
		old_ps = drm_atomic_get_old_plane_state(state, primary);
		fbs[0] = old_ps ? old_ps->fb : NULL;
		fbs[1] = new_ps->fb;
	} else {
		fbs[0] = primary->state ? primary->state->fb : NULL;
	}

	for (i = 0; i < 2; i++) {
		struct drm_gem_dma_object *gem;

		if (!fbs[i] || (i == 1 && fbs[1] == fbs[0]))
			continue;
		gem = drm_fb_dma_get_gem_obj(fbs[i], 0);
		if (!gem)
			continue;
		drm_gem_object_get(&gem->base);
		pjob->src_gem[n] = &gem->base;
		pjob->src_base[n] = gem->dma_addr;
		pjob->src_size[n] = gem->base.size;
		pjob->src_drm_fmt[n] = fbs[i]->format->format;
		n++;
	}
	if (!n)
		return;

	pjob->read_fence = kzalloc(sizeof(*pjob->read_fence), GFP_KERNEL);
	if (!pjob->read_fence)
		return;
	spin_lock_irqsave(&meson_wb_fence_lock, flags);
	dma_fence_init(pjob->read_fence, &meson_wb_read_fence_ops, &meson_wb_fence_lock,
		       mwb->fence_context, ++mwb->fence_seqno);
	spin_unlock_irqrestore(&meson_wb_fence_lock, flags);

	for (i = 0; i < n; i++) {
		struct dma_resv *resv = pjob->src_gem[i]->resv;

		/*
		 * Never wait for the lock here: this commit's out-fences signal
		 * only once its tail has run, and a holder may wait on one of
		 * them. A held lock means no read fence on that buffer, as
		 * before the sources were held; the reference still keeps it.
		 */
		if (!dma_resv_trylock(resv))
			continue;
		if (!dma_resv_reserve_fences(resv, 1))
			dma_resv_add_fence(resv, pjob->read_fence, DMA_RESV_USAGE_READ);
		dma_resv_unlock(resv);
	}
}

/* The source of the address the vsync latched, among the held ones; false if none */
static bool meson_wb_ge2d_match(struct meson_wb_pending_job *pjob, dma_addr_t addr,
				u32 *drm_fmt)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(pjob->src_gem); i++) {
		if (pjob->src_gem[i] && addr >= pjob->src_base[i] &&
		    addr < pjob->src_base[i] + pjob->src_size[i]) {
			*drm_fmt = pjob->src_drm_fmt[i];
			return true;
		}
	}
	return false;
}

/*
 * After the blit (or instead of it): the sources are free to be written and
 * released. The signalled fence is swapped for the stub in each reservation
 * where it is still this job's (a later job's fence of the same context
 * replaces it there), so no fence whose ops live in this module outlives it
 * in a buffer that does. Process context.
 */
static void meson_wb_ge2d_release(struct meson_wb_connector *mwb,
				  struct meson_wb_pending_job *pjob)
{
	int i;

	if (pjob->read_fence)
		dma_fence_signal(pjob->read_fence);
	for (i = 0; i < ARRAY_SIZE(pjob->src_gem); i++) {
		struct dma_resv_iter cursor;
		struct dma_fence *f;
		bool ours = false;

		if (!pjob->src_gem[i])
			continue;
		if (pjob->read_fence) {
			struct dma_resv *resv = pjob->src_gem[i]->resv;

			dma_resv_lock(resv, NULL);
			dma_resv_for_each_fence(&cursor, resv, DMA_RESV_USAGE_READ, f) {
				if (f == pjob->read_fence) {
					ours = true;
					break;
				}
			}
			dma_resv_iter_end(&cursor);
			if (ours) {
				struct dma_fence *stub = dma_fence_get_stub();

				dma_resv_replace_fences(resv, mwb->fence_context, stub,
							DMA_RESV_USAGE_READ);
				dma_fence_put(stub);
			}
			dma_resv_unlock(resv);
		}
		drm_gem_object_put(pjob->src_gem[i]);
		pjob->src_gem[i] = NULL;
	}
	if (pjob->read_fence) {
		dma_fence_put(pjob->read_fence);
		pjob->read_fence = NULL;
	}
}

static const struct drm_connector_funcs meson_wb_connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_create_state = drm_atomic_helper_connector_create_state,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static int meson_wb_atomic_check(struct drm_connector *connector,
				 struct drm_atomic_commit *state)
{
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct drm_crtc_state *crtc_state;
	struct drm_framebuffer *fb;
	int ret;

	if (!conn_state->writeback_job || !conn_state->writeback_job->fb)
		return 0;

	if (!conn_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
	fb = conn_state->writeback_job->fb;

	/* Writeback FB must match display mode dimensions */
	if (fb->width != crtc_state->mode.hdisplay ||
	    fb->height != crtc_state->mode.vdisplay)
		return -EINVAL;

	/* A canvas line is a whole number of 64-bit words */
	if (fb->pitches[0] % 8)
		return -EINVAL;
	if (fb->format->format == DRM_FORMAT_NV12 &&
	    (fb->pitches[1] % 8 || fb->width % 2 || fb->height % 2))
		return -EINVAL;
	/*
	 * VDIN0's NV12 write puts every odd row at a 64-byte pitch: at a pitch 32
	 * bytes past a multiple of 64 those rows land 32 pixels off and leave a
	 * band unwritten (measured on SM1, 720 wide at 736 and 1280 at 1312).
	 */
	if (fb->format->format == DRM_FORMAT_NV12 &&
	    container_of(connector, struct meson_wb_connector, base.base)->backend != MESON_WB_GE2D &&
	    (fb->pitches[0] % 64 || fb->pitches[1] % 64))
		return -EINVAL;
	/*
	 * Interlaced: the two fields interleave line by line, NV12's CbCr rows
	 * too (each field's own 4:2:0 chroma on every other CbCr row,
	 * meson_wb_vdin_canvases()): whole line pairs, and whole CbCr row pairs.
	 */
	if (crtc_state->mode.flags & DRM_MODE_FLAG_INTERLACE &&
	    (fb->height % (fb->format->format == DRM_FORMAT_NV12 ? 4 : 2)))
		return -EINVAL;

	ret = drm_atomic_helper_check_wb_connector_state(connector, state);
	if (ret < 0)
		return ret;

	return 0;
}

static int meson_wb_get_modes(struct drm_connector *connector)
{
	struct drm_device *dev = connector->dev;

	return drm_add_modes_noedid(connector, dev->mode_config.max_width,
				    dev->mode_config.max_height);
}

static int meson_wb_prepare_job(struct drm_writeback_connector *wb_connector,
				struct drm_writeback_job *job)
{
	struct drm_gem_dma_object *gem;

	if (!job->fb)
		return 0;

	gem = drm_fb_dma_get_gem_obj(job->fb, 0);
	if (!gem)
		return -EINVAL;

	/* Store DMA address for use in commit */
	job->priv = (void *)(uintptr_t)gem->dma_addr;

	return 0;
}

static void meson_wb_cleanup_job(struct drm_writeback_connector *wb_connector,
				 struct drm_writeback_job *job)
{
	/* Nothing to clean up — we used the DMA address directly */
}

/* ---- VDIN0 loopback backends ---- */

static bool meson_wb_is_vdin(struct meson_wb_connector *mwb)
{
	return mwb->backend == MESON_WB_VDIN || mwb->backend == MESON_WB_VDIN_ENC;
}

/*
 * VDIN_WR_CTRL as the CSI-2 capture runs VDIN1 (0x82c02f0e on SM1), less the
 * canvas, the write format and the request enable: bits 31, 23 (frame soft
 * reset), 22 (line FIFO soft reset), 11, 10 and 9 (urgent).
 */
#define VDIN_WR_CTRL_BASE		0x80c00e00

static u32 vpu_rd(struct meson_drm *priv, u32 reg)
{
	return readl(priv->io_base + _REG(reg));
}

static void vpu_wr(struct meson_drm *priv, u32 reg, u32 val)
{
	writel(val, priv->io_base + _REG(reg));
}

static void vpu_rmw(struct meson_drm *priv, u32 reg, u32 clr, u32 set)
{
	vpu_wr(priv, reg, (vpu_rd(priv, reg) & ~clr) | set);
}

/*
 * Point VDIN0's canvases at @pjob's buffer. meson_canvas_config() takes its
 * own spinlock and does not sleep, so this also runs from the poll timer,
 * where a job takes over a running write (meson_wb_vdin_frame_poll()).
 *
 * Returns the provider's refusal (finding K77): the write must not be enabled
 * on a canvas the provider would not program, because the entry VDIN0 then
 * reads is whatever was last written to it -- someone else's address, at
 * someone else's stride. The caller fails the job instead, and meson_wb_vdin_
 * setup() returns before it touches VDIN0_WR_CTRL.
 */
static int meson_wb_vdin_canvases(struct meson_wb_connector *mwb,
				  struct meson_wb_pending_job *pjob)
{
	struct meson_drm *priv = mwb->priv;
	u32 h = pjob->dst_h;
	int ret;

	if (pjob->dst_nv12 && pjob->interlaced) {
		/*
		 * Each field on its own lines, Y and CbCr both: a field's h / 2 Y
		 * rows every other row, its h / 4 CbCr rows every other CbCr row
		 * (the even field's on the even ones). The even field writes its
		 * even lines' CbCr, the odd field its odd lines' (VCONV_MODE,
		 * meson_wb_vdin_field_canvas()): the frame's CbCr row 2k is taken
		 * from frame line 4k and row 2k + 1 from line 4k + 3, each inside
		 * the line pair it covers. With the even lines' CbCr in both
		 * fields, row 2k + 1 would come from line 4k + 1, the pair above.
		 */
		u32 s = pjob->dst_stride, s_uv = pjob->dst_stride_uv;

		ret = meson_canvas_config(priv->canvas, mwb->vdin_canvas, pjob->dst_addr,
					  s * 2, h / 2, MESON_CANVAS_WRAP_NONE,
					  MESON_CANVAS_BLKMODE_LINEAR, VDIN_CANVAS_ENDIAN_NV12);
		if (!ret)
			ret = meson_canvas_config(priv->canvas, mwb->vdin_canvas_odd,
						  pjob->dst_addr + s, s * 2, h / 2,
						  MESON_CANVAS_WRAP_NONE, MESON_CANVAS_BLKMODE_LINEAR,
						  VDIN_CANVAS_ENDIAN_NV12);
		if (!ret)
			ret = meson_canvas_config(priv->canvas, mwb->vdin_canvas_uv,
						  pjob->dst_addr_uv, s_uv * 2, h / 4,
						  MESON_CANVAS_WRAP_NONE, MESON_CANVAS_BLKMODE_LINEAR,
						  VDIN_CANVAS_ENDIAN_NV12);
		if (!ret)
			ret = meson_canvas_config(priv->canvas, mwb->vdin_canvas_uv_odd,
						  pjob->dst_addr_uv + s_uv, s_uv * 2, h / 4,
						  MESON_CANVAS_WRAP_NONE, MESON_CANVAS_BLKMODE_LINEAR,
						  VDIN_CANVAS_ENDIAN_NV12);
		return ret;
	} else if (pjob->dst_nv12) {
		ret = meson_canvas_config(priv->canvas, mwb->vdin_canvas, pjob->dst_addr,
					  pjob->dst_stride, h, MESON_CANVAS_WRAP_NONE,
					  MESON_CANVAS_BLKMODE_LINEAR, VDIN_CANVAS_ENDIAN_NV12);
		if (ret)
			return ret;
		return meson_canvas_config(priv->canvas, mwb->vdin_canvas_uv, pjob->dst_addr_uv,
					   pjob->dst_stride_uv, h / 2, MESON_CANVAS_WRAP_NONE,
					   MESON_CANVAS_BLKMODE_LINEAR, VDIN_CANVAS_ENDIAN_NV12);
	} else if (pjob->interlaced) {
		/* the even field on the even lines, the odd one on the odd lines */
		h /= 2;
		ret = meson_canvas_config(priv->canvas, mwb->vdin_canvas, pjob->dst_addr,
					  pjob->dst_stride * 2, h, MESON_CANVAS_WRAP_NONE,
					  MESON_CANVAS_BLKMODE_LINEAR, VDIN_CANVAS_ENDIAN_444);
		if (ret)
			return ret;
		return meson_canvas_config(priv->canvas, mwb->vdin_canvas_uv,
					   pjob->dst_addr + pjob->dst_stride,
					   pjob->dst_stride * 2, h, MESON_CANVAS_WRAP_NONE,
					   MESON_CANVAS_BLKMODE_LINEAR, VDIN_CANVAS_ENDIAN_444);
	}

	return meson_canvas_config(priv->canvas, mwb->vdin_canvas, pjob->dst_addr,
				   pjob->dst_stride, h, MESON_CANVAS_WRAP_NONE,
				   MESON_CANVAS_BLKMODE_LINEAR, VDIN_CANVAS_ENDIAN_444);
}

/*
 * Program VDIN0 to write the post-blend output into the job's framebuffer,
 * with the write request still off: meson_wb_vdin_vsync() turns it on in
 * VDIN0's next blanking after a vsync, and the poll timer turns it off in the
 * blanking after the frame (meson_wb_vdin_frame_poll()). Process context.
 */
/*
 * VDIN0's scalers from the input size to the written size, or off where they
 * match (BSP vdin_set_hscale(), vdin_set_vscale()). Horizontal scales down only;
 * the caller has checked that.
 */
static void meson_wb_vdin_scale(struct meson_drm *priv, u32 in_w, u32 in_h, u32 w, u32 h)
{
	int i;

	vpu_rmw(priv, VDIN0_SC_MISC_CTRL, VDIN_HSCL_EN, 0);
	vpu_rmw(priv, VDIN0_VSC_INI_CTRL, VDIN_VSC_EN, 0);

	if (w != in_w) {
		vpu_wr(priv, VDIN0_SCALE_COEF_IDX, 0x0100);
		for (i = 0; i < ARRAY_SIZE(vdin_hscale_bicubic); i++)
			vpu_wr(priv, VDIN0_SCALE_COEF, vdin_hscale_bicubic[i]);
		vpu_wr(priv, VDIN0_HSC_PHASE_STEP, ((in_w << 20) / w) << 4);
		vpu_wr(priv, VDIN0_HSC_INI_CTRL, FIELD_PREP(VDIN_HSCL_RPT_P0_NUM, 1) |
		       FIELD_PREP(VDIN_HSCL_INI_RCV_NUM, 4));
		vpu_rmw(priv, VDIN0_SC_MISC_CTRL,
			VDIN_HSCL_EN | VDIN_HSCL_SHORT_LN_OUT_EN | VDIN_HSCL_NEAREST_EN |
			VDIN_HSCL_BANK_LEN,
			VDIN_HSCL_EN | VDIN_HSCL_SHORT_LN_OUT_EN | VDIN_HSCL_NEAREST_EN |
			FIELD_PREP(VDIN_HSCL_BANK_LEN, 4));
	}

	if (h != in_h) {
		u32 step = (in_h << 20) / h;

		vpu_wr(priv, VDIN0_VSC_PHASE_STEP, step);
		/* scaling up: phase 0 always, from phase 0; down: from half a line */
		vpu_rmw(priv, VDIN0_VSC_INI_CTRL,
			VDIN_VSC_PHASE0_ALWAYS_EN | VDIN_VSC_INI_PHASE | VDIN_VSC_INI_SKIP_LINES,
			step >> 20 ? FIELD_PREP(VDIN_VSC_INI_PHASE, 0x8000) :
				     VDIN_VSC_PHASE0_ALWAYS_EN);
		vpu_rmw(priv, VDIN0_SCIN_HEIGHTM1, GENMASK(12, 0), in_h - 1);
		vpu_wr(priv, VDIN0_DUMMY_DATA, 0x008080);
		vpu_rmw(priv, VDIN0_VSC_INI_CTRL, VDIN_VSC_EN, VDIN_VSC_EN);
	}
}

static int meson_wb_vdin_setup(struct meson_wb_connector *mwb,
			       struct meson_wb_pending_job *pjob)
{
	struct meson_drm *priv = mwb->priv;
	u32 w = pjob->dst_w, h = pjob->interlaced ? pjob->dst_h / 2 : pjob->dst_h;
	/* the input: the CRTC's size, which an external job may scale from (a field's lines, interlaced) */
	u32 in_w = pjob->in_w ?: w;
	u32 in_h = pjob->in_h ? (pjob->interlaced ? pjob->in_h / 2 : pjob->in_h) : h;
	u64 res;
	int i, ret;

	/*
	 * VIU-B runs for as long as the connector exists (mwb->viub, held since
	 * meson_writeback_create()). GXL has no TrustZone lock on VDIN; SM1's
	 * unlock writes its VIU-B words only with VIU-B running.
	 */
	if (mwb->backend == MESON_WB_VDIN) {
		res = meson_vdin_secure_cfg();
		if (!meson_vdin_secure_open(res)) {
			dev_warn_once(priv->dev, "writeback: VDIN unlock refused (0x%llx)\n", res);
			return -EPERM;
		}
	}

	ret = meson_wb_vdin_canvases(mwb, pjob);
	if (ret)
		return ret;	/* the provider would not program it: no write */

	if (mwb->backend == MESON_WB_VDIN_ENC) {
		/* GXL: the tap on the active encoder's output (VPU_VIU_VENC_MUX_CTRL [1:0]) */
		static const u8 tap[4] = { VENC_TAP_ENCL_GXL, VENC_TAP_ENCI, VENC_TAP_ENCP, VENC_TAP_ENCT };
		u32 sel = vpu_rd(priv, VPU_VIU_VENC_MUX_CTRL) & 0x3;

		vpu_rmw(priv, VPU_VIU_VENC_MUX_CTRL, VENC_MUX_VDIN_TAP,
			(tap[sel] << 4) | (tap[sel] << 8));
	} else {
		/* VPU side: the post-blend write-back point into the VIU loopback port */
		vpu_rmw(priv, VPU_VIU2VDIN_HDN_CTRL, GENMASK(13, 0), in_w);
		vpu_wr(priv, VPU_VIU_VDIN_IF_MUX_CTRL, VIU_VDIN_IF_MUX_WB0);
		vpu_rmw(priv, VPP_WR_BAK_CTRL, GENMASK(3, 0), VPP_WR_BAK_POST_BLEND);
		vpu_rmw(priv, VIU_WR_BACK_MISC_CTRL, WR_BACK_MISC_VD1_HSYNC, WR_BACK_MISC_VD0_HSYNC);
		vpu_rmw(priv, VPU_VDIN_MISC_CTRL, VDIN0_OUT_AFBCE, VDIN0_MIF_ENABLE | VDIN0_OUT_MIF);
	}

	/* VDIN0: loopback input, full window, YUV709 -> RGB, 4:4:4 write */
	vpu_wr(priv, VDIN0_WR_CTRL, 0);
	vpu_wr(priv, VDIN0_COM_CTRL0, VDIN_COM_CTRL0_LOOPBACK);
	vpu_wr(priv, VDIN0_ASFIFO_CTRL0, 0);
	vpu_rmw(priv, VDIN0_ASFIFO_CTRL3, GENMASK(7, 0),
		mwb->backend == MESON_WB_VDIN_ENC ? VDIN_ASFIFO_VDI6_VIU1_OLD :
						    VDIN_ASFIFO_VDI6_LOOPBACK);
	vpu_wr(priv, VDIN0_WIDTHM1I_WIDTHM1O, ((in_w - 1) << 16) | (w - 1));
	vpu_wr(priv, VDIN0_INTF_WIDTHM1, in_w - 1);
	meson_wb_vdin_scale(priv, in_w, in_h, w, h);
	vpu_wr(priv, VDIN0_LFIFO_CTRL, VDIN_LFIFO_CTRL_VAL);
	vpu_wr(priv, VDIN0_COM_GCLK_CTRL, 0);
	vpu_wr(priv, VDIN0_COM_GCLK_CTRL2, 0);
	/* [7:0]: the NV12 CbCr plane's canvas */
	vpu_wr(priv, VDIN0_WR_CTRL2, VDIN_WR_CTRL2_VAL |
	       (pjob->dst_nv12 ? mwb->vdin_canvas_uv : 0));
	vpu_wr(priv, VDIN0_WR_H_START_END, w - 1);
	vpu_wr(priv, VDIN0_WR_V_START_END, h - 1);

	/* Matrix 1 from G12A on (SM1, measured), matrix 0 before (BSP vdin_set_matrix) */
	if (mwb->backend == MESON_WB_VDIN_ENC)
		vpu_rmw(priv, VDIN0_MATRIX_CTRL, VDIN_MATRIX_COEF_INDEX | VDIN_MATRIX1_EN, 0);
	else
		vpu_rmw(priv, VDIN0_MATRIX_CTRL, VDIN_MATRIX_COEF_INDEX | VDIN_MATRIX0_EN,
			VDIN_MATRIX_COEF_INDEX_MAT1);
	vpu_wr(priv, VDIN0_MATRIX_PRE_OFFSET0_1, vdin_yuv709_bgr[0]);
	vpu_wr(priv, VDIN0_MATRIX_PRE_OFFSET2, vdin_yuv709_bgr[1]);
	for (i = 0; i < 5; i++)
		vpu_wr(priv, VDIN0_MATRIX_COEF00_01 + i, vdin_yuv709_bgr[2 + i]);
	vpu_wr(priv, VDIN0_MATRIX_OFFSET0_1, vdin_yuv709_bgr[7]);
	vpu_wr(priv, VDIN0_MATRIX_OFFSET2, vdin_yuv709_bgr[8]);
	if (pjob->dst_nv12)	/* the post-blend YUV goes out unconverted */
		vpu_rmw(priv, VDIN0_MATRIX_CTRL, VDIN_MATRIX0_EN | VDIN_MATRIX1_EN, 0);
	else if (mwb->backend == MESON_WB_VDIN_ENC)
		vpu_rmw(priv, VDIN0_MATRIX_CTRL, VDIN_MATRIX0_BYPASS, VDIN_MATRIX0_EN);
	else
		vpu_rmw(priv, VDIN0_MATRIX_CTRL, VDIN_MATRIX1_BYPASS, VDIN_MATRIX1_EN);

	vpu_wr(priv, VDIN0_WR_CTRL, VDIN_WR_CTRL_BASE | VDIN0_WR_VCP_WR_EN |
	       (pjob->dst_nv12 ? VDIN_WR_FMT_NV12 : VDIN_WR_FMT_444) |
	       mwb->vdin_canvas);
	return 0;
}

static void meson_wb_vdin_write(struct meson_drm *priv, bool on)
{
	vpu_rmw(priv, VDIN0_WR_CTRL, VDIN_WR_REQ_EN, on ? VDIN_WR_REQ_EN : 0);
}

/*
 * Program VDIN0 for @pjob, the head of the queue. On success the vsync hook
 * takes it from there; on failure the job is completed with the error.
 */
static void meson_wb_vdin_arm(struct meson_wb_connector *mwb,
			      struct meson_wb_pending_job *pjob)
{
	unsigned long flags;
	int ret;

	mutex_lock(&mwb->vdin_mutex);
	ret = meson_wb_vdin_setup(mwb, pjob);

	spin_lock_irqsave(&mwb->lock, flags);
	if (ret) {
		pjob->vdin_status = ret;
		pjob->src_ready = true;
	} else {
		pjob->vdin_vsyncs = -1;
		pjob->vdin_setup = true;
	}
	spin_unlock_irqrestore(&mwb->lock, flags);
	mutex_unlock(&mwb->vdin_mutex);

	if (ret)
		queue_work(system_dfl_wq, &mwb->blit_work);
}

/*
 * No capture pending: detach VDIN0 from its source, as the vendor does when a
 * VIU source closes (BSP viuin_close(): the VENC mux tap cleared): VDIN0's
 * input back to its reset state, and on GXL the encoder tap cleared, so no
 * encoder output stays wired into VDIN across a modeset's clock changes.
 */
static void meson_wb_vdin_idle(struct meson_wb_connector *mwb)
{
	struct meson_drm *priv = mwb->priv;
	unsigned long flags;
	bool empty;

	mutex_lock(&mwb->vdin_mutex);
	spin_lock_irqsave(&mwb->lock, flags);
	empty = list_empty(&mwb->pending_jobs);
	spin_unlock_irqrestore(&mwb->lock, flags);
	if (empty) {
		vpu_wr(priv, VDIN0_WR_CTRL, 0);
		vpu_wr(priv, VDIN0_COM_CTRL0, VDIN_COM_CTRL0_RESET);
		if (mwb->backend == MESON_WB_VDIN_ENC)
			vpu_rmw(priv, VPU_VIU_VENC_MUX_CTRL, VENC_MUX_VDIN_TAP, 0);
	}
	mutex_unlock(&mwb->vdin_mutex);
}

/* Process context: complete finished VDIN jobs, then arm the next one. */
static void meson_wb_vdin_work(struct meson_wb_connector *mwb)
{
	for (;;) {
		struct meson_wb_pending_job *pjob = NULL, *next = NULL;
		unsigned long flags;
		bool running = false;

		/*
		 * from taking the job off the list to its @done: a detach
		 * (meson_wb_ext_detach()) sees every external job not yet told
		 */
		mutex_lock(&mwb->ext_mutex);
		spin_lock_irqsave(&mwb->lock, flags);
		pjob = list_first_entry_or_null(&mwb->pending_jobs,
						struct meson_wb_pending_job, node);
		if (pjob && pjob->src_ready) {
			list_del(&pjob->node);
			next = list_first_entry_or_null(&mwb->pending_jobs,
							struct meson_wb_pending_job, node);
			/* already writing: it took over this job's write */
			running = next && next->vdin_setup;
		} else {
			pjob = NULL;
		}
		spin_unlock_irqrestore(&mwb->lock, flags);

		if (!pjob) {
			mutex_unlock(&mwb->ext_mutex);
			return;
		}

		if (pjob->ext && pjob->done)
			pjob->done(pjob->done_ctx, pjob->vdin_status);
		mutex_unlock(&mwb->ext_mutex);
		if (pjob->ext) {
			/* the vblank reference meson_writeback_ext_queue() took, unless parked */
			if (!pjob->parked)
				drm_crtc_vblank_put(mwb->priv->crtc);
		} else
			drm_writeback_signal_completion(pjob->wb_conn, pjob->vdin_status);
		kfree(pjob);
		if (running)
			continue;
		if (next)
			meson_wb_vdin_arm(mwb, next);
		else
			meson_wb_vdin_idle(mwb);
	}
}

/*
 * Under mwb->lock, hard IRQ: turn the head job's write on if VDIN0 is outside
 * its active lines (VDIN0_LCNT_STATUS above). Returns whether it did.
 */
/* Interlaced: point the write at the even lines' canvas, or the odd lines' */
static void meson_wb_vdin_field_canvas(struct meson_wb_connector *mwb,
				       struct meson_wb_pending_job *pjob, bool even)
{
	if (pjob->dst_nv12) {
		/*
		 * The Y canvas and, in WR_CTRL2 [7:0], the CbCr one: both the
		 * field's. VCONV_MODE: the even field's CbCr from its even lines,
		 * the odd field's from its odd ones (meson_wb_vdin_canvases()).
		 * It takes effect a field later than the canvas does (measured on
		 * SM1 at 576i with a vertical Cr ramp: written for this field, each
		 * odd CbCr row read about half a level below the even row above it,
		 * the modes swapped), so this writes the next field's, the other
		 * parity's: the fields alternate.
		 */
		vpu_rmw(mwb->priv, VDIN0_WR_CTRL, VDIN_WR_CANVAS | VDIN_WR_VCONV_MODE,
			(even ? mwb->vdin_canvas : mwb->vdin_canvas_odd) |
			(even ? VDIN_WR_VCONV_ODD : VDIN_WR_VCONV_EVEN));
		vpu_rmw(mwb->priv, VDIN0_WR_CTRL2, GENMASK(7, 0),
			even ? mwb->vdin_canvas_uv : mwb->vdin_canvas_uv_odd);
	} else {
		vpu_rmw(mwb->priv, VDIN0_WR_CTRL, VDIN_WR_CANVAS,
			even ? mwb->vdin_canvas : mwb->vdin_canvas_uv);
	}
	pjob->vdin_canvas_even = even;
}

static bool meson_wb_vdin_try_start(struct meson_wb_connector *mwb,
				    struct meson_wb_pending_job *pjob)
{
	/*
	 * The line count read and the write enable are one step: on PREEMPT_RT
	 * the poll timer is preemptible, and an enable that lands in the active
	 * lines it was read outside of locks GXL up (see VDIN0_LCNT_STATUS).
	 */
	guard(irqsave)();

	if (vpu_rd(mwb->priv, VDIN0_LCNT_STATUS) & VDIN_LCNT_ACTIVE_LINE)
		return false;
	if (pjob->interlaced) {
		/* a guess, read in the blanking: the field's active lines confirm it */
		meson_wb_vdin_field_canvas(mwb, pjob,
					   vpu_rd(mwb->priv, VDIN0_COM_STATUS0) & VDIN_FLD_EVEN);
		pjob->vdin_fields_done = 0;
		pjob->vdin_field_misses = 0;
		pjob->vdin_poll_at = ktime_get();
		pjob->vdin_poll_line = 0;	/* read 0 just above */
		/* read at the start's own field, which is not counted */
		pjob->vdin_canvas_prev = pjob->vdin_canvas_even;
	}
	pjob->vdin_field = 1;
	pjob->vdin_field_active = false;
	meson_wb_vdin_write(mwb->priv, true);
	mwb->empty_sent = false;
	pjob->vdin_vsyncs = 0;
	pjob->vdin_start_polls = VDIN_WB_START_POLLS;
	return true;
}

/* A queued job that can take over a running write: same layout, buffer aside */
static bool meson_wb_vdin_same_layout(const struct meson_wb_pending_job *a,
				      const struct meson_wb_pending_job *b)
{
	return !a->interlaced && !b->interlaced && a->dst_w == b->dst_w &&
	       a->dst_h == b->dst_h && a->dst_stride == b->dst_stride &&
	       a->in_w == b->in_w && a->in_h == b->in_h &&
	       a->dst_nv12 == b->dst_nv12 &&
	       (!a->dst_nv12 || a->dst_stride_uv == b->dst_stride_uv);
}

static void meson_wb_crc_handed_over(struct meson_wb_connector *mwb);

/*
 * Under mwb->lock, from the poll timer: a progressive job's write, once
 * started in a blanking. One frame: it ends in the blanking after VDIN0's
 * active lines. If the next queued job has the same layout and is not armed
 * yet, it takes the write over there, by moving the canvases to its buffer
 * (a canvas change takes effect at once), so back-to-back jobs capture
 * consecutive frames. Returns true when @pjob is done.
 */
static bool meson_wb_vdin_frame_end(struct meson_wb_connector *mwb,
				    struct meson_wb_pending_job *pjob);

static bool meson_wb_vdin_frame_poll(struct meson_wb_connector *mwb,
				     struct meson_wb_pending_job *pjob)
{
	if (vpu_rd(mwb->priv, VDIN0_LCNT_STATUS) & VDIN_LCNT_ACTIVE_LINE) {
		pjob->vdin_field_active = true;
		return false;
	}
	if (!pjob->vdin_field_active)
		return false;
	return meson_wb_vdin_frame_end(mwb, pjob);
}

/*
 * Under mwb->lock: @pjob's frame is in memory and VDIN0 is past its active
 * lines (the poll saw the blanking, or VDIN0's write done came): the job ends,
 * and the next one takes the write over or the write goes off. True.
 */
static bool meson_wb_vdin_frame_end(struct meson_wb_connector *mwb,
				    struct meson_wb_pending_job *pjob)
{
	struct meson_wb_pending_job *next;
	bool handed_over = false;

	next = list_is_last(&pjob->node, &mwb->pending_jobs) ? NULL :
	       list_next_entry(pjob, node);
	/*
	 * Skipping unchanged frames: while the frames keep changing the next job
	 * takes over as without the gate, so motion keeps every frame (waiting
	 * for the vsync instead started each job a frame late, at half the
	 * rate). So does a flush during this job's frame: its planes are in the
	 * next frame, and the CRC cannot show that yet (an fbdev console flushes
	 * a key's echo as two commits on consecutive frames; the second's
	 * capture started a frame late). Otherwise it waits for the vsync's CRC.
	 */
	if (next && (!mwb->crc_gate || mwb->crc_moving || mwb->commit_new) && !next->vdin_setup &&
	    next->vdin_flushed && !next->parked && meson_wb_vdin_same_layout(pjob, next))
		/* Taking the write over means pointing the canvases at the next
		 * job's buffer: declined when the provider would not program the
		 * entry, which leaves that job to be armed in the usual way. */
		handed_over = !meson_wb_vdin_canvases(mwb, next);

	if (handed_over) {
		if (mwb->crc_gate) {
			meson_wb_crc_handed_over(mwb);
			/* the flush, if one let it take over, is this capture's */
			if (mwb->commit_new) {
				mwb->commit_new = false;
				mwb->commit_seen = true;
				mwb->commit_vbl = drm_crtc_vblank_count(mwb->priv->crtc);
			}
		}
		next->vdin_setup = true;
		next->vdin_vsyncs = 0;
		next->vdin_field = 1;
		next->vdin_field_active = false;
		next->vdin_start_polls = VDIN_WB_START_POLLS;
	} else {
		meson_wb_vdin_write(mwb->priv, false);
	}
	pjob->vdin_status = 0;
	pjob->src_ready = true;
	return true;
}

/*
 * Under mwb->lock, from the poll timer: an interlaced job's write, once
 * started. A field lands on the canvas VDIN_WR_CTRL named when the field
 * BEFORE it began, not the one it names during the field: a canvas change
 * takes effect a field late (traced on SM1 at 576i: a capture whose canvas
 * moved to the odd lines only for its last field never wrote them, though
 * the register read the odd canvas all through that field; and a capture's
 * first field goes to the canvas the write had before the start). So the
 * switch made in the blanking after a field is for the field after next,
 * of that field's own parity: the write alternates as the fields do. At a
 * field's first active line its parity is read, and the canvas it lands on
 * is the one the field before it began with (vdin_canvas_prev); it counts
 * when that is its parity's canvas. The job ends once both canvases hold
 * their parity, normally three fields. Returns true when the job is done.
 *
 * VDIN_FLD_EVEN set is the field of the canvas at dst_addr + stride, the odd
 * lines; clear, the even lines (the capture's rows come out in source order
 * when placed so: fb-row-pattern through 576i, measured). The flag's name
 * says the opposite; the vertical-ramp reading behind VDIN0_COM_STATUS0's
 * comment was made through the one-field delay and agrees once that is
 * counted.
 *
 * A done bit means: that canvas holds a field of its parity, written since
 * the start. A field of the other parity on it, or of a parity the poll could
 * not read, clears it again.
 *
 * Each step depends on the poll seeing every blanking. One that sleeps
 * through a blanking leaves the canvas where it was, so the fields after it
 * land on the same canvas whatever their parity, while a done bit from
 * before still stands; the job then completed with status 0 and lines in the
 * wrong place (PREEMPT_RT review 3, W2: on RT the poll timer runs in ktimers
 * at FIFO 1, below every IRQ thread, so a poll later than a 576i blanking's
 * 1.8 ms is expected there). A missed blanking is found by line accounting
 * (meson_wb_vdin_field_missed()), never by the parity flag, which reads the
 * next field's parity on a field's last active line. No write happened while
 * the fields went unseen, so they, and the field under way, landed on the
 * canvas the write is on: its bit is cleared. The register reads and writes
 * of one poll are one step with interrupts off, so a switch decided in the
 * blanking is not made in the next field's lines (on RT the timer callback is
 * preemptible).
 */
static bool meson_wb_vdin_field_end(struct meson_wb_connector *mwb,
				    struct meson_wb_pending_job *pjob, int status)
{
	meson_wb_vdin_write(mwb->priv, false);
	pjob->vdin_status = status;
	pjob->src_ready = true;
	return true;
}

/*
 * Did a field boundary pass between the poll before and this one, at active
 * line @line (0: the blanking), @gap_ns later? Without one, the two reads are
 * at most the lines between them apart, plus a blanking where one was
 * crossed; with one, a field more. So the line count running backwards, or a
 * gap over half a field beyond the fewest lines between the reads, is a
 * boundary. With no line time, a gap of VDIN_WB_FIELD_GAP_NS.
 */
static bool meson_wb_vdin_field_missed(const struct meson_wb_pending_job *pjob,
				       u32 line, u64 gap_ns)
{
	u32 prev = pjob->vdin_poll_line;
	u32 fld = (pjob->in_h ?: pjob->dst_h) / 2;	/* active lines of a field */
	u32 lines;

	if (!pjob->line_ns || !fld)
		return gap_ns >= VDIN_WB_FIELD_GAP_NS;
	if (line && prev) {
		if (line < prev)
			return true;
		lines = line - prev;
	} else if (prev) {
		lines = fld > prev ? fld - prev : 0;	/* to the field's end */
	} else {
		lines = line;				/* from the blanking */
	}
	return gap_ns > (u64)(lines + fld / 2) * pjob->line_ns;
}

/*
 * The parity of the field under way, read at its active line @line: only in
 * the first half of the field, before the flag turns to the next field's.
 * Returns -1 when the line is too late to say.
 */
static int meson_wb_vdin_field_parity(struct meson_wb_connector *mwb,
				      const struct meson_wb_pending_job *pjob, u32 line)
{
	u32 fld = (pjob->in_h ?: pjob->dst_h) / 2;

	if (fld && line >= fld / 2)
		return -1;
	return !!(vpu_rd(mwb->priv, VDIN0_COM_STATUS0) & VDIN_FLD_EVEN);
}

static bool meson_wb_vdin_field_poll(struct meson_wb_connector *mwb,
				     struct meson_wb_pending_job *pjob)
{
	/* the canvas the register names, which only this poll writes */
	bool canvas = pjob->vdin_canvas_even;
	bool landed;
	ktime_t now;
	u64 gap_ns;
	u32 line;
	int even;

	guard(irqsave)();

	now = ktime_get();
	gap_ns = ktime_to_ns(ktime_sub(now, pjob->vdin_poll_at));
	line = vpu_rd(mwb->priv, VDIN0_LCNT_STATUS) & VDIN_LCNT_ACTIVE_LINE;
	if (meson_wb_vdin_field_missed(pjob, line, gap_ns)) {
		if (pjob->vdin_field_misses++ >= VDIN_WB_FIELD_MISSES_MAX)
			return meson_wb_vdin_field_end(mwb, pjob, -EIO);
		/*
		 * No write while they went by: the unseen fields began with this
		 * canvas, so the ones after them, the field under way among them,
		 * land on it, of a parity not read.
		 */
		pjob->vdin_fields_done &= ~BIT(canvas);
		pjob->vdin_canvas_prev = canvas;
		/*
		 * Past the start's field, so the field under way counts as any
		 * other; and the VDIN_WB_FIELDS_MAX budget counts again from here
		 * (the misses bound how often).
		 */
		pjob->vdin_field = 2;
		pjob->vdin_field_active = false;
		pjob->vdin_start_polls = VDIN_WB_START_POLLS;
	}
	pjob->vdin_poll_at = now;
	pjob->vdin_poll_line = line;

	if (line) {
		if (pjob->vdin_field_active)
			return false;
		pjob->vdin_field_active = true;
		even = meson_wb_vdin_field_parity(mwb, pjob, line);
		/* where this field lands: the canvas the field before it began with */
		landed = pjob->vdin_canvas_prev;
		pjob->vdin_canvas_prev = canvas;
		/* (the start's own field: on the canvas from before the start) */
		if (pjob->vdin_field > 1) {
			/* VDIN_FLD_EVEN set belongs on the odd lines' canvas */
			if (even >= 0 && landed == !even)
				pjob->vdin_fields_done |= BIT(landed);
			else
				pjob->vdin_fields_done &= ~BIT(landed);
		}
		/* unread: the fields alternate */
		pjob->vdin_field_even = even < 0 ? !pjob->vdin_field_even : even;
		return false;
	}
	if (!pjob->vdin_field_active)
		return false;

	if (pjob->vdin_fields_done == (BIT(0) | BIT(1)))
		return meson_wb_vdin_field_end(mwb, pjob, 0);
	meson_wb_vdin_field_canvas(mwb, pjob, !pjob->vdin_field_even);
	if (++pjob->vdin_field > VDIN_WB_FIELDS_MAX)
		return meson_wb_vdin_field_end(mwb, pjob, -EIO);
	pjob->vdin_field_active = false;
	pjob->vdin_start_polls = VDIN_WB_START_POLLS;
	return false;
}

/*
 * Poll hrtimer (hard IRQ; the softirq thread on PREEMPT_RT), every
 * VDIN_WB_START_POLL_NS from a job's arming to its end:
 * start its write in VDIN0's blanking, then follow the frame (or an
 * interlaced job's fields) to its end, and carry on with a job that took the
 * write over. A job fails once VDIN_WB_START_POLLS pass with no progress
 * (VDIN0's input is not running).
 */
/*
 * Under mwb->lock: the job VDIN0 is working for -- the first one not done.
 * Done jobs stay at the head until meson_wb_vdin_work() completes them, in
 * process context, while the job that took the write over is already
 * running behind them.
 */
static struct meson_wb_pending_job *meson_wb_vdin_active(struct meson_wb_connector *mwb)
{
	struct meson_wb_pending_job *pjob;

	list_for_each_entry(pjob, &mwb->pending_jobs, node)
		if (!pjob->src_ready)
			return pjob;
	return NULL;
}

/*
 * Under mwb->lock: how long the poll timer waits next for @pjob, the job VDIN0
 * works for. Only VDIN0's blanking needs the VDIN_WB_START_POLL_NS polls:
 * a write starts there and a frame ends there. Inside a progressive frame's
 * active lines the timer sleeps to VDIN_WB_END_MARGIN_NS before their end, by
 * the mode's line time; at 200 us all through, an idle session on GXL took
 * about 5000 timer IRQs a second. Interlaced fields keep the polls.
 * Returns the delay; *polls is how many polls' time it spans.
 */
/* Whether VDIN0's interrupts drive the progressive jobs now */
static bool meson_wb_vdin_irq_mode(const struct meson_wb_connector *mwb)
{
	return mwb->vdin_irqs && READ_ONCE(vdin_irq);
}

static u64 meson_wb_vdin_poll_ns(struct meson_wb_connector *mwb,
				 struct meson_wb_pending_job *pjob, u32 *polls)
{
	u32 line, lines;
	u64 left;

	*polls = 1;
	if (meson_wb_vdin_irq_mode(mwb) && pjob && !pjob->interlaced) {
		*polls = VDIN_WB_IRQ_WATCH_NS / VDIN_WB_START_POLL_NS;
		return VDIN_WB_IRQ_WATCH_NS;
	}
	if (!pjob || pjob->interlaced || !pjob->line_ns)
		return VDIN_WB_START_POLL_NS;
	line = vpu_rd(mwb->priv, VDIN0_LCNT_STATUS) & VDIN_LCNT_ACTIVE_LINE;
	lines = pjob->in_h ?: pjob->dst_h;
	if (!line || line >= lines)
		return VDIN_WB_START_POLL_NS;
	left = (u64)(lines - line) * pjob->line_ns;
	if (left < VDIN_WB_END_MARGIN_NS + VDIN_WB_START_POLL_NS)
		return VDIN_WB_START_POLL_NS;
	left -= VDIN_WB_END_MARGIN_NS;
	*polls = div_u64(left, VDIN_WB_START_POLL_NS);
	return left;
}

static enum hrtimer_restart meson_wb_vdin_start_timer(struct hrtimer *t)
{
	struct meson_wb_connector *mwb = container_of(t, struct meson_wb_connector, vdin_start);
	struct meson_wb_pending_job *pjob;
	bool again = false, failed = false, done = false;
	u64 delay = VDIN_WB_START_POLL_NS;

	spin_lock(&mwb->lock);
	/*
	 * Not the head: a job that took the write over runs while the one before
	 * it waits for meson_wb_vdin_work(), which can take longer than a poll;
	 * following the head alone stopped the timer there, with the running job
	 * started and so never picked up by the vsync hook again -- the queue
	 * stalled for good (SM1, a capture loop under CPU load).
	 */
	pjob = meson_wb_vdin_active(mwb);
	if (pjob && pjob->vdin_setup && pjob->vdin_start_polls > 0) {
		bool started = pjob->vdin_vsyncs >= 0;

		if (started && (pjob->interlaced ? meson_wb_vdin_field_poll(mwb, pjob) :
						   meson_wb_vdin_frame_poll(mwb, pjob))) {
			struct meson_wb_pending_job *next;

			done = true;
			/* a job that took the write over stays on the timer */
			next = list_is_last(&pjob->node, &mwb->pending_jobs) ? NULL :
			       list_next_entry(pjob, node);
			again = next && next->vdin_setup && next->vdin_vsyncs >= 0;
		} else if (!started && meson_wb_vdin_try_start(mwb, pjob)) {
			again = true;
		} else if (--pjob->vdin_start_polls == 0) {
			if (pjob->vdin_vsyncs >= 0)
				meson_wb_vdin_write(mwb->priv, false);
			pjob->vdin_status = -ETIMEDOUT;
			pjob->src_ready = true;
			failed = true;
		} else {
			again = true;
		}
	}
	if (again) {
		/* the job VDIN0 now works for: this one, or the one that took the write over */
		struct meson_wb_pending_job *next = meson_wb_vdin_active(mwb);
		u32 polls;

		delay = meson_wb_vdin_poll_ns(mwb, next, &polls);
		/* the job's 100 ms without progress count in time, not in wakes */
		if (next && polls > 1 && next->vdin_start_polls > 1)
			next->vdin_start_polls -= min_t(int, polls - 1, next->vdin_start_polls - 1);
	}
	spin_unlock(&mwb->lock);

	if (failed)
		dev_warn_ratelimited(mwb->priv->dev,
				     "writeback: VDIN0 line count never left the active lines\n");
	if (failed || done)
		queue_work(system_dfl_wq, &mwb->blit_work);
	if (!again)
		return HRTIMER_NORESTART;
	hrtimer_forward_now(t, ns_to_ktime(delay));
	return HRTIMER_RESTART;
}

/* The first wait on the poll timer for @pjob, from the vsync hook */
static u64 meson_wb_vdin_first_ns(const struct meson_wb_connector *mwb,
				  const struct meson_wb_pending_job *pjob)
{
	return meson_wb_vdin_irq_mode(mwb) && !pjob->interlaced ? VDIN_WB_IRQ_WATCH_NS :
								    VDIN_WB_START_POLL_NS;
}

/*
 * Under mwb->lock: the progressive job VDIN0 works for, if it is on the poll
 * timer (armed by the vsync hook, or running), for VDIN0's interrupts.
 */
static struct meson_wb_pending_job *meson_wb_vdin_irq_job(struct meson_wb_connector *mwb)
{
	struct meson_wb_pending_job *pjob = meson_wb_vdin_active(mwb);

	if (!meson_wb_vdin_irq_mode(mwb) || !pjob || !pjob->vdin_setup || pjob->interlaced ||
	    pjob->vdin_start_polls <= 0)
		return NULL;
	return pjob;
}

/*
 * VDIN0's vsync (its go-field), in its vertical blanking: an armed job not
 * yet writing starts here, as the poll would in this blanking; a writing one
 * counts it, so that the write done after it is its own frame's. A job
 * started here counts this vsync: its frame is the next active lines.
 */
static irqreturn_t meson_wb_vdin_vsync_irq(int irq, void *data)
{
	struct meson_wb_connector *mwb = data;
	struct meson_wb_pending_job *pjob;

	spin_lock(&mwb->lock);
	pjob = meson_wb_vdin_irq_job(mwb);
	if (pjob && pjob->vdin_vsyncs >= 0)
		pjob->vdin_vsyncs++;
	else if (pjob && meson_wb_vdin_try_start(mwb, pjob))
		pjob->vdin_vsyncs = 1;
	spin_unlock(&mwb->lock);
	return IRQ_HANDLED;
}

/*
 * VDIN0's write done: the active lines of a frame are in memory, and VDIN0 is
 * at the start of its blanking. A writing job with a vsync since its start
 * ends here, as the poll ends it in this blanking (and the next job takes the
 * write over). A write done with no vsync since the start is the frame before
 * the start's, finishing late. Should the next frame's lines have begun by
 * the time this runs, the job is left for that frame's write done: the write
 * stayed on its buffer, so it then holds that whole frame.
 */
static irqreturn_t meson_wb_vdin_wr_irq(int irq, void *data)
{
	struct meson_wb_connector *mwb = data;
	struct meson_wb_pending_job *pjob;
	bool done = false;

	spin_lock(&mwb->lock);
	pjob = meson_wb_vdin_irq_job(mwb);
	if (pjob && pjob->vdin_vsyncs > 0) {
		u32 line = vpu_rd(mwb->priv, VDIN0_LCNT_STATUS) & VDIN_LCNT_ACTIVE_LINE;

		/*
		 * At the write done the count still reads the frame's last line
		 * (720 of 720 at 720p, measured on SM1), not 0: that or the
		 * blanking is the frame's end. A line inside the frame means
		 * the next one is under way: its own write done ends the job.
		 */
		if (!line || line >= (pjob->in_h ?: pjob->dst_h))
			done = meson_wb_vdin_frame_end(mwb, pjob);
	}
	spin_unlock(&mwb->lock);
	if (done)
		queue_work(system_dfl_wq, &mwb->blit_work);
	return IRQ_HANDLED;
}

/* VDIN0's vsync and write-done interrupts, when the DT names both; else the polls */
static int meson_wb_vdin_irqs(struct meson_drm *priv, struct meson_wb_connector *mwb)
{
	struct platform_device *pdev = to_platform_device(priv->dev);
	int vs, wr, ret;

	vs = platform_get_irq_byname_optional(pdev, "vdin0-vsync");
	wr = platform_get_irq_byname_optional(pdev, "vdin0-wr");
	if (vs == -EPROBE_DEFER || wr == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (vs < 0 || wr < 0)
		return 0;
	ret = devm_request_irq(priv->dev, vs, meson_wb_vdin_vsync_irq, 0, "meson-wb-vdin-vsync", mwb);
	if (ret)
		return ret;
	ret = devm_request_irq(priv->dev, wr, meson_wb_vdin_wr_irq, 0, "meson-wb-vdin-wr", mwb);
	if (ret)
		return ret;
	mwb->vdin_irqs = true;
	return 0;
}

/*
 * Hard IRQ, every vsync: an armed head job that is not on the poll timer yet
 * starts its write now if VDIN0 is in its blanking, and goes on the timer,
 * which waits for the blanking if not and then follows the write to its end.
 */
/*
 * Under mwb->lock, hard IRQ, every vsync while skipping unchanged frames:
 * whether the frame that just ended shows the picture the last job captured.
 * VPP_RO_CRCSUM holds the CRC of the frame after the last VPP_CRC_CHK write,
 * so a read counts only one vblank after that write (a vblank that was off
 * in between leaves an older frame's CRC there). The CRC read at the vsync
 * after a job's start is its picture's, or an earlier one's when the start
 * slipped into the next frame: older can only cost a capture, never miss a
 * change. A job that took the write over names its own vsync
 * (meson_wb_crc_handed_over()); one whose vsync went by unread leaves no
 * picture to compare with. Also notes whether this frame differs from the
 * one before (@crc_moving), which keeps the hand-over going. Answers
 * "changed" whenever it cannot tell.
 */
static bool meson_wb_crc_unchanged(struct meson_wb_connector *mwb)
{
	struct meson_drm *priv = mwb->priv;
	u64 now = drm_crtc_vblank_count(priv->crtc);
	bool fresh = mwb->crc_armed && now == mwb->crc_trig + 1;
	u32 crc = fresh ? vpu_rd(priv, VPP_RO_CRCSUM) : 0;

	vpu_wr(priv, VPP_CRC_CHK, 1);
	mwb->crc_armed = true;
	mwb->crc_trig = now;
	mwb->crc_moving = fresh && mwb->crc_prev_ok && crc != mwb->crc_prev;
	mwb->crc_prev = crc;
	mwb->crc_prev_ok = fresh;
	if (mwb->crc_record && now >= mwb->crc_record) {
		mwb->crc_valid = fresh && now == mwb->crc_record;
		mwb->crc_last = crc;
		mwb->crc_record = 0;
	}
	return fresh && mwb->crc_valid && crc == mwb->crc_last;
}

/*
 * Under mwb->lock, from the poll timer: the job that just took the write
 * over captures the frame after this blanking. Its CRC is read at the vsync
 * that ends that frame: the next one when this vblank's IRQ has already
 * run (the last vblank is under half a frame ago), else the one after.
 */
static void meson_wb_crc_handed_over(struct meson_wb_connector *mwb)
{
	struct drm_crtc *crtc = mwb->priv->crtc;
	int frame = drm_crtc_vblank_crtc(crtc)->framedur_ns;
	ktime_t at;
	u64 n = drm_crtc_vblank_count_and_time(crtc, &at);
	s64 since = ktime_to_ns(ktime_sub(ktime_get(), at));

	/* no frame time to tell by: record nothing, so the next frame is captured */
	if (frame <= 0) {
		mwb->crc_valid = false;
		mwb->crc_record = 0;
		return;
	}
	mwb->crc_record = n + (since < frame / 2 ? 1 : 2);
}

/* How often a parked gate compares the picture's CRC without the vsync */
#define MESON_WB_PARK_CHECK_MS		250

/* Lines after the vsync's own line that still count as the vsync's phase */
#define MESON_WB_PARK_LINES		16

/* The line ENCP scans now (INFO_READ bits 28:16), or -1 when ENCP does not drive VIU1 */
static int meson_wb_encp_line(struct meson_drm *priv)
{
	/* VPU_VIU_VENC_MUX_CTRL [1:0]: 0 ENCL, 1 ENCI, 2 ENCP, 3 ENCT */
	if ((vpu_rd(priv, VPU_VIU_VENC_MUX_CTRL) & 0x3) != 2)
		return -1;
	return (vpu_rd(priv, ENCP_INFO_READ) >> 16) & 0x1fff;
}

/*
 * Under mwb->lock, from @park_timer: whether ENCP is at the vsync's phase,
 * the lines the vsync IRQ runs at, where a VPP_CRC_CHK write and the
 * VPP_RO_CRCSUM read one frame later behave as the vsync's own do. If not,
 * @wait is how long until it is. False with @wait 0 when it cannot tell (no
 * vsync line seen, ENCP not the encoder now).
 */
static bool meson_wb_park_phase(struct meson_wb_connector *mwb, ktime_t *wait)
{
	struct meson_drm *priv = mwb->priv;
	int frame = drm_crtc_vblank_crtc(priv->crtc)->framedur_ns;
	int lines = (vpu_rd(priv, ENCP_VIDEO_MAX_LNCNT) & 0x1fff) + 1;
	int line = meson_wb_encp_line(priv);
	int d;

	*wait = 0;
	if (mwb->vsync_line < 0 || line < 0 || lines < 2 || frame <= 0 ||
	    mwb->vsync_line >= lines || line >= lines)
		return false;
	d = (line - mwb->vsync_line + lines) % lines;
	if (d < MESON_WB_PARK_LINES)
		return true;
	/* aim two lines past the vsync's, inside the window */
	*wait = ns_to_ktime(div_s64((s64)frame * (lines - d + 2), lines));
	return false;
}

/*
 * Whether the VPP post-blend has no source: no OSD and no video plane on the
 * CRTC, as when a DRM client went away while another opener kept fbdev from
 * being restored. The screen then shows the post-blend's dummy colour (black),
 * and the post-blend write-back point gives VDIN0 no lines. Only the VDIN
 * backend reads that point; GXL's taps the encoder, which runs regardless.
 */
static bool meson_wb_postblend_empty(struct meson_wb_connector *mwb)
{
	const struct meson_drm *priv = mwb->priv;

	return mwb->backend == MESON_WB_VDIN && !priv->viu.osd1_enabled &&
	       !priv->viu.osd2_enabled && !priv->viu.osd3_enabled &&
	       !priv->viu.vd1_enabled && !priv->viu.vd2_enabled;
}

/*
 * Under mwb->lock: every queued external job not yet writing drops its vblank
 * reference (DRM turns the vsync interrupt off once none is left), and
 * @park_timer starts checking the CRC.
 */
static void meson_wb_park(struct meson_wb_connector *mwb)
{
	struct meson_wb_pending_job *pjob;

	list_for_each_entry(pjob, &mwb->pending_jobs, node) {
		if (!pjob->ext || pjob->parked || pjob->src_ready ||
		    (pjob->vdin_setup && (pjob->vdin_vsyncs >= 0 || pjob->vdin_start_polls)))
			continue;
		pjob->parked = true;
		drm_crtc_vblank_put(mwb->priv->crtc);
	}
	if (!mwb->parked) {
		int frame = drm_crtc_vblank_crtc(mwb->priv->crtc)->framedur_ns;

		/*
		 * The vsync that parks has just written VPP_CRC_CHK: the timer
		 * reads it at the next vsync's phase, as that vsync would have.
		 */
		mwb->parked = true;
		mwb->park_reading = true;
		mwb->crc_armed = false;
		/* a callback still running (waiting for the lock) sees @parked and goes on */
		if (!hrtimer_active(&mwb->park_timer))
			hrtimer_start(&mwb->park_timer,
				      ns_to_ktime(frame > 0 ? frame : 20 * NSEC_PER_MSEC),
				      HRTIMER_MODE_REL);
	}
}

/*
 * Under mwb->lock: the parked jobs take their vblank references back, so the
 * vsync starts them again. A job whose reference cannot be had (the CRTC is
 * off) stays parked: no vsync would come for it, and its user detaches it.
 * The vsyncs while parked went unread, so the CRC starts over.
 */
static void meson_wb_unpark(struct meson_wb_connector *mwb)
{
	struct meson_wb_pending_job *pjob;

	if (!mwb->parked)
		return;
	list_for_each_entry(pjob, &mwb->pending_jobs, node)
		if (pjob->parked && !drm_crtc_vblank_get(mwb->priv->crtc))
			pjob->parked = false;
	mwb->parked = false;
	mwb->park_reading = false;
	mwb->crc_armed = false;
	hrtimer_try_to_cancel(&mwb->park_timer);
}

/*
 * The parked gate's check, in place of the vsyncs it turned off: VPP_CRC_CHK
 * written at the vsync's phase (ENCP's line), then read at that phase one
 * frame later, which gives the CRC the vsync would have read. Written or read
 * anywhere else in the frame, a still picture's CRC differs from check to
 * check. A CRC other than the last capture's lets the jobs go, as a flush
 * would; so does a phase it cannot find.
 */
static enum hrtimer_restart meson_wb_park_timer(struct hrtimer *t)
{
	struct meson_wb_connector *mwb = container_of(t, struct meson_wb_connector, park_timer);
	struct meson_drm *priv = mwb->priv;
	ktime_t next = ms_to_ktime(MESON_WB_PARK_CHECK_MS);
	bool again = false;

	spin_lock(&mwb->lock);
	/* an empty post-blend gets a plane back only by a commit, whose flush unparks */
	if (mwb->parked && meson_wb_postblend_empty(mwb)) {
		mwb->park_reading = false;
		again = true;
	} else if (mwb->parked && !meson_wb_park_phase(mwb, &next)) {
		again = next != 0;
		if (!again) {
			mwb->commit_seen = true;
			mwb->commit_new = true;
			meson_wb_unpark(mwb);
		}
	} else if (mwb->parked && !mwb->park_reading) {
		int frame = drm_crtc_vblank_crtc(priv->crtc)->framedur_ns;

		vpu_wr(priv, VPP_CRC_CHK, 1);
		mwb->park_reading = true;
		next = ns_to_ktime(frame);
		again = true;
	} else if (mwb->parked) {
		u32 crc = vpu_rd(priv, VPP_RO_CRCSUM);

		mwb->park_reading = false;
		if (mwb->crc_valid && crc == mwb->crc_last) {
			next = ms_to_ktime(MESON_WB_PARK_CHECK_MS);
			again = true;
		} else {
			mwb->commit_seen = true;
			mwb->commit_new = true;
			/* the timer stops by returning; its cancel in here does nothing */
			meson_wb_unpark(mwb);
		}
	}
	if (again)
		hrtimer_forward_now(t, next);
	spin_unlock(&mwb->lock);
	return again ? HRTIMER_RESTART : HRTIMER_NORESTART;
}

static void meson_wb_vdin_vsync(struct meson_wb_connector *mwb)
{
	struct meson_wb_pending_job *pjob;
	bool hold = false;

	spin_lock(&mwb->lock);
	/*
	 * An empty post-blend: a job started on it found no lines and timed out
	 * every 100 ms, and within minutes the board stopped (SM1: no console
	 * output, no RCU report). The waiting job ends at this vsync without
	 * VDIN0, with -ENODATA, which says the picture is the dummy colour; the
	 * V4L2 node fills it black. With the gate on, after one such frame the
	 * jobs park, for a flush to bring a plane back.
	 *
	 * Only once the job's own commit has flushed (vdin_flushed), as for a
	 * start below: the writeback connector's atomic_commit queues and arms
	 * the job during the modeset enables, before the commit's planes are
	 * updated, and a modeset's CRTC disable has cleared the plane flags
	 * meson_wb_postblend_empty() reads. A vsync in that window would end a
	 * capture of a live screen as empty.
	 */
	pjob = meson_wb_vdin_active(mwb);
	if (pjob && meson_wb_postblend_empty(mwb) && pjob->vdin_setup &&
	    pjob->vdin_flushed && pjob->vdin_vsyncs < 0 && !pjob->parked) {
		if (mwb->crc_gate && mwb->empty_sent && pjob->ext && !pjob->vdin_start_polls) {
			meson_wb_park(mwb);
		} else {
			pjob->vdin_status = -ENODATA;
			pjob->src_ready = true;
			mwb->empty_sent = true;
			queue_work(system_dfl_wq, &mwb->blit_work);
		}
		spin_unlock(&mwb->lock);
		return;
	}
	if (mwb->crc_gate)
		mwb->vsync_line = meson_wb_encp_line(mwb->priv);
	/* parked: @park_timer owns VPP_CRC_CHK until a flush or a change */
	if (mwb->crc_gate && !mwb->parked)
		hold = meson_wb_crc_unchanged(mwb);
	pjob = meson_wb_vdin_active(mwb);
	if (mwb->crc_gate && !mwb->parked && pjob && pjob->ext && pjob->vdin_setup &&
	    pjob->vdin_flushed && pjob->vdin_vsyncs < 0 && !pjob->vdin_start_polls &&
	    !pjob->interlaced) {
		u64 now = drm_crtc_vblank_count(mwb->priv->crtc);

		/*
		 * A flush's planes went on screen at this vsync: the job captures
		 * the next frame, theirs, now. Waiting for the CRC to show the
		 * change started it a frame later (SM1, typing on the console:
		 * echo p95 47 ms against 33 ungated).
		 */
		if (mwb->commit_new) {
			mwb->commit_new = false;
			mwb->commit_vbl = now;
			hold = false;
		}
		/*
		 * A flush's planes are on screen from the vsync after it; a fresh
		 * CRC two vsyncs after the one that noted it has read them. Until
		 * then an unchanged CRC may be the frame before the commit.
		 */
		if (mwb->commit_seen && hold && now >= mwb->commit_vbl + 2)
			mwb->commit_seen = false;
		if (hold && !mwb->commit_seen) {
			meson_wb_park(mwb);
			spin_unlock(&mwb->lock);
			return;
		}
	}
	/* an interlaced picture's CRC alternates by field: never held */
	/* a parked job waits for its reference back (the vsync goes on a while after the last put) */
	if (pjob && pjob->vdin_setup && pjob->vdin_flushed && pjob->vdin_vsyncs < 0 &&
	    !pjob->vdin_start_polls && !pjob->parked && !(hold && !pjob->interlaced)) {
		if (mwb->crc_gate)
			mwb->crc_record = drm_crtc_vblank_count(mwb->priv->crtc) + 1;
		if (!meson_wb_vdin_try_start(mwb, pjob))
			pjob->vdin_start_polls = VDIN_WB_START_POLLS;
		hrtimer_start(&mwb->vdin_start, ns_to_ktime(meson_wb_vdin_first_ns(mwb, pjob)),
			      HRTIMER_MODE_REL);
	} else if (pjob && pjob->vdin_setup && pjob->vdin_start_polls > 0 &&
		   !hrtimer_active(&mwb->vdin_start)) {
		/* a running job off the timer: put it back on */
		hrtimer_start(&mwb->vdin_start, ns_to_ktime(meson_wb_vdin_first_ns(mwb, pjob)),
			      HRTIMER_MODE_REL);
	}
	spin_unlock(&mwb->lock);
}

static void meson_wb_atomic_commit(struct drm_connector *connector,
				   struct drm_atomic_commit *state)
{
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct meson_drm *priv = connector->dev->dev_private;
	struct meson_wb_connector *mwb =
		container_of(connector, struct meson_wb_connector, base.base);
	struct drm_writeback_connector *wb_conn = &mwb->base;
	struct drm_framebuffer *fb = conn_state->writeback_job->fb;
	dma_addr_t dst_addr = (dma_addr_t)(uintptr_t)conn_state->writeback_job->priv;
	struct meson_wb_pending_job *pjob;
	unsigned long flags;

	/*
	 * Queue the job before any early return so that every
	 * drm_writeback_signal_completion() below is balanced by exactly one
	 * queued job -- drm_writeback_signal_completion() does WARN_ON(!job)
	 * and pops from an empty queue otherwise. fb/dst_addr are captured
	 * above before drm_writeback_queue_job() clears conn_state->writeback_job.
	 * (Previously the -ENODEV path signalled an unqueued job, tripping the
	 * WARN whenever the ge2d module was not loaded.)
	 */
	drm_writeback_queue_job(wb_conn, conn_state);

	if (meson_wb_is_vdin(mwb)) {
		bool first;

		pjob = kzalloc(sizeof(*pjob), GFP_KERNEL);
		if (!pjob) {
			drm_writeback_signal_completion(wb_conn, -ENOMEM);
			return;
		}
		pjob->wb_conn = wb_conn;
		pjob->dst_addr = dst_addr;
		pjob->dst_w = fb->width;
		pjob->dst_h = fb->height;
		pjob->dst_stride = fb->pitches[0];
		if (conn_state->crtc) {
			struct drm_crtc_state *crtc_state =
				drm_atomic_get_new_crtc_state(state, conn_state->crtc) ?:
				conn_state->crtc->state;

			pjob->interlaced = crtc_state &&
					   crtc_state->mode.flags & DRM_MODE_FLAG_INTERLACE;
			if (crtc_state)
				pjob->line_ns = meson_wb_line_ns(&crtc_state->adjusted_mode);
			/* a commit without the CRTC flushes nothing: nothing to wait for */
			pjob->vdin_flushed = !drm_atomic_get_new_crtc_state(state,
									     conn_state->crtc);
		}
		if (fb->format->format == DRM_FORMAT_NV12) {
			struct drm_gem_dma_object *uv = drm_fb_dma_get_gem_obj(fb, 1);

			pjob->dst_nv12 = true;
			pjob->dst_addr += fb->offsets[0];
			pjob->dst_addr_uv = uv ? uv->dma_addr + fb->offsets[1] : 0;
			pjob->dst_stride_uv = fb->pitches[1];
		}

		/* Jobs complete in order; only the head of the queue owns VDIN0 */
		spin_lock_irqsave(&mwb->lock, flags);
		first = list_empty(&mwb->pending_jobs);
		list_add_tail(&pjob->node, &mwb->pending_jobs);
		spin_unlock_irqrestore(&mwb->lock, flags);
		if (first)
			meson_wb_vdin_arm(mwb, pjob);
		return;
	}

	/* the device tree names no GE2D (its engine itself may come later) */
	if (!priv->ge2d) {
		drm_writeback_signal_completion(wb_conn, -ENODEV);
		return;
	}

	/*
	 * #23: do NOT read priv->viu.osd1_addr or blit here. It is only a
	 * software shadow of the next VIU_OSD1 canvas write, which
	 * meson_crtc_irq() performs at most once per vsync, gated on
	 * osd1_commit -- see meson_writeback_vsync_latched() below, called
	 * from meson_crtc_irq() right after that canvas write. Stash the
	 * destination side (fixed for this job, independent of OSD1) and
	 * let the post-latch hook fill in and dispatch the source side.
	 *
	 * #22 (Option A -- honest OSD1-plane capture, not full-CRTC): this
	 * writeback path captures ONLY the OSD1 primary-plane buffer. See
	 * the file banner and finding #22 in the VPU/plane audit doc.
	 */
	pjob = kzalloc(sizeof(*pjob), GFP_KERNEL);
	if (!pjob) {
		drm_writeback_signal_completion(wb_conn, -ENOMEM);
		return;
	}

	pjob->wb_conn = wb_conn;
	pjob->dst_addr = dst_addr;
	pjob->dst_fb = fb;
	pjob->dst_w = fb->width;
	pjob->dst_h = fb->height;
	pjob->dst_stride = fb->pitches[0];
	pjob->dst_fmt = (fb->format->format == DRM_FORMAT_ARGB8888) ?
			 GE2D_FMT_ARGB8888 : GE2D_FMT_XRGB8888;
	meson_wb_ge2d_hold(mwb, state, pjob);

	spin_lock_irqsave(&mwb->lock, flags);
	list_add_tail(&pjob->node, &mwb->pending_jobs);
	spin_unlock_irqrestore(&mwb->lock, flags);
}

/*
 * The surfaces' pins: the destination framebuffer (it holds its GEM objects,
 * whose DMA memory the engine writes) and the held source GEM object the
 * vsync latched. Run by the twod core in process context, since both puts
 * may sleep (the framebuffer's free takes the fb lock).
 */
static void meson_wb_fb_unpin(void *pin)
{
	drm_framebuffer_put(pin);
}

static void meson_wb_gem_unpin(void *pin)
{
	drm_gem_object_put(pin);
}

/* The held source GEM object the latched address is in (NULL if none) */
static struct drm_gem_object *meson_wb_ge2d_src_gem(const struct meson_wb_pending_job *pjob)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(pjob->src_gem); i++)
		if (pjob->src_gem[i] && pjob->src_addr >= pjob->src_base[i] &&
		    pjob->src_addr < pjob->src_base[i] + pjob->src_size[i])
			return pjob->src_gem[i];
	return NULL;
}

/*
 * One GE2D blit through the twod core: a job on the writeback's in-kernel
 * client, its state the formats, sizes and strides, the source and the
 * destination its surfaces. Submitted without waiting for a credit (the one
 * credit is free: the work blits one job at a time), then the job's fence
 * waited on after the unlock, so a GE2D unbind meanwhile waits only for the
 * job to end. -ENODEV while no GE2D engine is bound.
 */
static int meson_wb_ge2d_blit(struct meson_drm *priv,
			      const struct meson_wb_pending_job *pjob)
{
	const struct meson_ge2d_job params = {
		.src_w = pjob->src_w,
		.src_h = pjob->src_h,
		.src_stride = pjob->src_stride,
		.src_fmt = pjob->src_fmt,
		.dst_w = pjob->dst_w,
		.dst_h = pjob->dst_h,
		.dst_stride = pjob->dst_stride,
		.dst_fmt = pjob->dst_fmt,
	};
	struct twod_surface *src = NULL, *dst = NULL;
	struct drm_gem_object *src_gem;
	struct twod_state *state;
	struct twod_engine *eng;
	struct dma_fence *fence = NULL;
	struct twod_job *tj;
	int ret;

	eng = twod_kclient_lock(priv->ge2d);
	if (IS_ERR(eng))
		return PTR_ERR(eng);
	state = twod_state_create(eng, &params, sizeof(params), GFP_KERNEL);
	if (IS_ERR(state)) {
		twod_kclient_unlock(priv->ge2d);
		return PTR_ERR(state);
	}
	tj = twod_kclient_job_alloc(priv->ge2d, GFP_KERNEL);
	/* each surface pins its memory */
	src_gem = meson_wb_ge2d_src_gem(pjob);
	if (src_gem) {
		drm_gem_object_get(src_gem);
		src = twod_surface_create(eng, pjob->src_addr,
					  (size_t)pjob->src_stride * pjob->src_h,
					  meson_wb_gem_unpin, src_gem, GFP_KERNEL);
		if (!src)
			drm_gem_object_put(src_gem);
	}
	drm_framebuffer_get(pjob->dst_fb);
	dst = twod_surface_create(eng, pjob->dst_addr,
				  (size_t)pjob->dst_stride * pjob->dst_h,
				  meson_wb_fb_unpin, pjob->dst_fb, GFP_KERNEL);
	if (!dst)
		drm_framebuffer_put(pjob->dst_fb);
	if (!src_gem) {
		ret = -EINVAL;
	} else if (!tj || !src || !dst) {
		ret = -ENOMEM;
	} else {
		twod_job_set_state(tj, state);
		twod_job_set_surface(tj, GE2D_SURF_SRC1, src);
		twod_job_set_surface(tj, GE2D_SURF_DST, dst);
		tj->timeout_ms = 500;
		/* the wait holds the fence, not the job (X8) */
		fence = dma_fence_get(tj->fence);
		ret = twod_job_submit_nowait(tj);
	}
	twod_surface_put(src);
	twod_surface_put(dst);
	twod_state_put(state);
	if (tj)
		twod_job_put(tj);
	twod_kclient_unlock(priv->ge2d);

	/*
	 * The job ends exactly once: completed by the interrupt, or failed by
	 * the core's watchdog after the engine was reset, so the engine has
	 * stopped reading the source and writing the destination before they
	 * are released.
	 */
	if (!ret) {
		dma_fence_wait(fence, false);
		ret = fence->error;
	}
	dma_fence_put(fence);
	return ret;
}

/*
 * Runs the deferred GE2D blit + drm_writeback_signal_completion() for
 * every job meson_writeback_vsync_latched() has marked src_ready. Process
 * context (workqueue) -- the blit sleeps (the client's lock, the engine's
 * slot, the job's fence), which meson_writeback_vsync_latched()'s hard-IRQ
 * caller cannot do.
 */
static void meson_wb_blit_work(struct work_struct *work)
{
	struct meson_wb_connector *mwb =
		container_of(work, struct meson_wb_connector, blit_work);
	struct meson_drm *priv = mwb->priv;

	if (meson_wb_is_vdin(mwb)) {
		meson_wb_vdin_work(mwb);
		return;
	}

	for (;;) {
		struct meson_wb_pending_job *pjob = NULL, *iter;
		unsigned long flags;
		int ret;

		spin_lock_irqsave(&mwb->lock, flags);
		list_for_each_entry(iter, &mwb->pending_jobs, node) {
			if (iter->src_ready) {
				pjob = iter;
				list_del(&pjob->node);
				break;
			}
		}
		spin_unlock_irqrestore(&mwb->lock, flags);

		if (!pjob)
			break;

		if (!pjob->src_fmt_supported)
			ret = -EINVAL;
		else
			ret = meson_wb_ge2d_blit(priv, pjob);

		/*
		 * Complete the writeback before taking the sources' reservation
		 * locks in the release: a holder of one of them may be waiting on
		 * this job's out-fence. The release's read fence signal and GEM
		 * puts do not depend on the completion.
		 */
		drm_writeback_signal_completion(pjob->wb_conn, ret);
		meson_wb_ge2d_release(mwb, pjob);
		kfree(pjob);
	}
}

/*
 * From meson_crtc_atomic_flush(), process context: the commit's planes are
 * programmed (latched at the next vsync), so the VDIN jobs queued so far may
 * start. Commit tails on the CRTC run in order, so a later commit's job is
 * not queued yet. The GE2D backend matches its source at the latch instead.
 */
void meson_writeback_crtc_flushed(struct meson_drm *priv)
{
	struct meson_wb_connector *mwb;
	struct meson_wb_pending_job *pjob;
	unsigned long flags;

	if (!priv->writeback)
		return;
	mwb = container_of(priv->writeback, struct meson_wb_connector, base);
	if (!meson_wb_is_vdin(mwb))
		return;
	spin_lock_irqsave(&mwb->lock, flags);
	list_for_each_entry(pjob, &mwb->pending_jobs, node)
		pjob->vdin_flushed = true;
	/* the commit gate: this commit may change the picture; parked jobs go */
	if (mwb->crc_gate) {
		mwb->commit_seen = true;
		mwb->commit_new = true;
		meson_wb_unpark(mwb);
	}
	spin_unlock_irqrestore(&mwb->lock, flags);
}

/*
 * Called from meson_crtc_irq() (hard IRQ) immediately after it programs
 * priv->viu.osd1_addr into the live OSD1 canvas (the osd1_commit block) --
 * i.e. exactly when priv->viu.osd1_* stops being a pending shadow and
 * becomes the buffer actually driving OSD1 scanout. Snapshots that state
 * into every not-yet-ready pending writeback job, with the format of the
 * held source buffer the address falls in (meson_wb_ge2d_hold(); none, or
 * OSD1 off, fails the job), then hands them to meson_wb_blit_work() to
 * actually capture (GE2D sleeps, so it cannot run here). Two held
 * framebuffers on one GEM object are told apart by neither address nor
 * offset (OSD1 scans from the object's start): the first one's format is
 * taken.
 *
 * Hard-IRQ safe: only field reads and queue_work(), no allocation, no
 * sleeping, and no plane state read (it may already be a later commit's).
 */
void meson_writeback_vsync_latched(struct meson_drm *priv)
{
	struct meson_wb_connector *mwb;
	struct meson_wb_pending_job *iter;
	unsigned long flags;
	bool any_ready = false;

	if (!priv->writeback)
		return;

	mwb = container_of(priv->writeback, struct meson_wb_connector, base);
	if (meson_wb_is_vdin(mwb)) {
		meson_wb_vdin_vsync(mwb);
		return;
	}
	spin_lock_irqsave(&mwb->lock, flags);
	list_for_each_entry(iter, &mwb->pending_jobs, node) {
		u32 drm_fmt;

		if (iter->src_ready)
			continue;

		iter->src_addr = priv->viu.osd1_addr;
		iter->src_stride = priv->viu.osd1_stride;
		iter->src_w = priv->viu.osd1_width;
		iter->src_h = priv->viu.osd1_height;
		/*
		 * Read only a buffer the job holds (meson_wb_ge2d_hold()), with
		 * that buffer's own format: the plane state's fb may already be
		 * a later commit's, not the one latched.
		 */
		iter->src_fmt_supported = priv->viu.osd1_enabled &&
			meson_wb_ge2d_match(iter, iter->src_addr, &drm_fmt) &&
			meson_wb_ge2d_src_fmt(drm_fmt, &iter->src_fmt);
		iter->src_ready = true;
		any_ready = true;
	}
	spin_unlock_irqrestore(&mwb->lock, flags);

	if (any_ready)
		queue_work(system_dfl_wq, &mwb->blit_work);
}

static const struct drm_connector_helper_funcs meson_wb_conn_helper_funcs = {
	.get_modes = meson_wb_get_modes,
	.prepare_writeback_job = meson_wb_prepare_job,
	.cleanup_writeback_job = meson_wb_cleanup_job,
	.atomic_commit = meson_wb_atomic_commit,
	.atomic_check = meson_wb_atomic_check,
};

/*
 * What the VDIN backends need: VIU-B running (VDIN's clock -- on GXL a VDIN
 * register access without it hangs the bus), held for the connector's life,
 * and four canvases (RGB888 / NV12 Y and NV12 CbCr, then the odd field's
 * pair for an interlaced capture), also held for the connector's life and
 * given back at unbind. Fails cleanly so the caller can fall back to GE2D.
 */
static void meson_wb_vdin_free_canvases(void *data)
{
	struct meson_wb_connector *mwb = data;
	struct meson_canvas *canvas = mwb->priv->canvas;

	meson_canvas_free(canvas, mwb->vdin_canvas_uv_odd);
	meson_canvas_free(canvas, mwb->vdin_canvas_odd);
	meson_canvas_free(canvas, mwb->vdin_canvas_uv);
	meson_canvas_free(canvas, mwb->vdin_canvas);
}

static int meson_wb_vdin_resources(struct meson_drm *priv, struct meson_wb_connector *mwb)
{
	int ret;

	mwb->viub = devm_clk_get_enabled(priv->dev, "vpu_clkb");
	if (IS_ERR(mwb->viub)) {
		ret = PTR_ERR(mwb->viub);
		mwb->viub = NULL;
		dev_warn(priv->dev, "writeback: no VIU-B clock (%d), keeping GE2D\n", ret);
		return ret;
	}
	ret = meson_canvas_alloc(priv->canvas, &mwb->vdin_canvas);
	if (ret)
		goto put_clk;
	ret = meson_canvas_alloc(priv->canvas, &mwb->vdin_canvas_uv);
	if (ret)
		goto free_y;
	ret = meson_canvas_alloc(priv->canvas, &mwb->vdin_canvas_odd);
	if (ret)
		goto free_uv;
	ret = meson_canvas_alloc(priv->canvas, &mwb->vdin_canvas_uv_odd);
	if (ret)
		goto free_odd;
	/* on failure the action has run: the four are free already */
	ret = devm_add_action_or_reset(priv->dev, meson_wb_vdin_free_canvases, mwb);
	if (ret)
		goto put_clk;
	return 0;

free_odd:
	meson_canvas_free(priv->canvas, mwb->vdin_canvas_odd);
free_uv:
	meson_canvas_free(priv->canvas, mwb->vdin_canvas_uv);
free_y:
	meson_canvas_free(priv->canvas, mwb->vdin_canvas);

put_clk:
	devm_clk_put(priv->dev, mwb->viub);
	mwb->viub = NULL;
	return ret;
}

static void meson_wb_vdin_cancel_start(void *data)
{
	struct meson_wb_connector *mwb = data;

	hrtimer_cancel(&mwb->vdin_start);
	hrtimer_cancel(&mwb->park_timer);
}

/*
 * External captures (the V4L2 node in meson_wb_v4l2.c): the same VDIN job
 * queue as the DRM writeback connector, without an atomic commit and so
 * without DRM master. A job captures the CRTC's next frame into an NV12
 * buffer laid out as one plane (CbCr after the Y rows, or wherever @uv
 * points); jobs queued back to back capture consecutive frames. VDIN
 * backends (SM1, G12B, GXL) only.
 */
static struct meson_wb_connector *meson_wb_ext;

struct meson_wb_connector *meson_writeback_ext_get(void)
{
	return meson_wb_ext;
}
EXPORT_SYMBOL_GPL(meson_writeback_ext_get);

struct device *meson_writeback_ext_device(struct meson_wb_connector *mwb)
{
	return mwb->priv->dev;
}
EXPORT_SYMBOL_GPL(meson_writeback_ext_device);

/* As meson_writeback_ext_mode(), and the mode's line time when @line_ns is not NULL */
static int meson_wb_ext_mode(struct meson_wb_connector *mwb, u32 *width, u32 *height,
			     bool *interlaced, u32 *line_ns)
{
	struct drm_crtc *crtc = mwb->priv->crtc;
	struct drm_crtc_state *state;
	unsigned long flags;
	int ret = -ENODEV;

	spin_lock_irqsave(&mwb->lock, flags);
	if (mwb->mode_known) {
		if (mwb->mode_on) {
			*width = mwb->mode_w;
			*height = mwb->mode_h;
			*interlaced = mwb->mode_interlaced;
			if (line_ns)
				*line_ns = mwb->mode_line_ns;
			ret = 0;
		}
		spin_unlock_irqrestore(&mwb->lock, flags);
		return ret;
	}
	spin_unlock_irqrestore(&mwb->lock, flags);

	/* no enable seen yet (the CRTC lit before the connector came): the state itself */
	drm_modeset_lock(&crtc->mutex, NULL);
	state = crtc->state;
	if (state && state->active) {
		*width = state->adjusted_mode.hdisplay;
		*height = state->adjusted_mode.vdisplay;
		*interlaced = state->adjusted_mode.flags & DRM_MODE_FLAG_INTERLACE;
		if (line_ns)
			*line_ns = meson_wb_line_ns(&state->adjusted_mode);
		ret = 0;
	}
	drm_modeset_unlock(&crtc->mutex);
	return ret;
}

/* The CRTC's active size, which a capture has; -ENODEV with the CRTC off. */
int meson_writeback_ext_mode(struct meson_wb_connector *mwb, u32 *width, u32 *height,
			     bool *interlaced)
{
	return meson_wb_ext_mode(mwb, width, height, interlaced, NULL);
}
EXPORT_SYMBOL_GPL(meson_writeback_ext_mode);

/*
 * Queue a capture of the next frame into @y (Y rows, @stride apart) and @uv
 * (CbCr rows, @stride apart). @done(@ctx, status) is called from process
 * context once it is written (0) or failed (negative errno: the CRTC stopped,
 * or VDIN0 never saw a frame). VDIN0 scales the CRTC's picture to @width x
 * @height, down only (up to the mode's size on both axes). @size is the
 * length of the buffer @y points into -- @uv sits inside it, wherever the
 * caller laid the CbCr rows out -- and the whole write, the Y rows and the
 * CbCr rows together, is bounded against it here, because this is the last
 * place the geometry and the memory are both in hand (finding K77: nothing
 * compared them, and a 1 KiB buffer was accepted for a frame-wide write).
 * Returns non-zero, without calling @done, when the job cannot be queued: no
 * memory, the CRTC off, a mode smaller than @width x @height, at an interlaced
 * mode a @height not a multiple of 4 (each field's CbCr rows on every other
 * one), a @stride under @width or not a
 * multiple of 64, a stride or height past what the canvas LUT can express, or
 * a @size too short for the write. A caller that stops cancels
 * (meson_writeback_ext_cancel()) and waits for its @done calls, or detaches
 * (meson_writeback_ext_detach()). Process context.
 */
int meson_writeback_ext_queue(struct meson_wb_connector *mwb, dma_addr_t y, dma_addr_t uv,
			      u32 width, u32 height, u32 stride, u64 size,
			      void (*done)(void *ctx, int status), void *ctx)
{
	struct meson_wb_pending_job *pjob;
	u32 mode_w, mode_h, line_ns;
	unsigned long flags;
	bool interlaced, first;
	int ret;

	ret = meson_wb_ext_mode(mwb, &mode_w, &mode_h, &interlaced, &line_ns);
	if (ret)
		return ret;
	/*
	 * VDIN0's NV12 write needs a 64-byte stride: at 32 past a multiple of 64
	 * every odd row lands 32 pixels off (meson_wb_atomic_check()). Its
	 * scalers only shrink: scaling up down the frame writes garbage. An
	 * interlaced capture writes each field's Y and CbCr rows on every other
	 * row (meson_wb_vdin_canvases()): a height of whole CbCr row pairs.
	 */
	if (!width || !height || width > mode_w || height > mode_h || mode_h >= 32 * height ||
	    (interlaced && height % 4) || stride < width || !IS_ALIGNED(stride, 64))
		return -EINVAL;
	/*
	 * The write against the memory it was given. The geometry is the
	 * caller's, the buffer's length is the caller's too, and until now
	 * neither was compared with the other: the Y rows reach stride * height
	 * bytes past @y and the CbCr rows half an area again after them, the
	 * stride goes into the canvas LUT's 12-bit width field and the height
	 * into its 13-bit height field, so out of either field it rewrites the
	 * fields above it (meson_canvas_config()) -- finding K77. The same
	 * arithmetic the node's S_FMT gate uses, so the format that was
	 * accepted and the write that is queued cannot have disagreed about the
	 * length (meson_wb_geom.h).
	 */
	if (!size || !meson_wb_nv12_fits(stride, height, MESON_CANVAS_MAX_STRIDE, size))
		return -EINVAL;
	/* And the second canvas' rows: wherever the caller put @uv, they are
	 * height / 2 rows of @stride and they have to sit in the same buffer. */
	if (uv < y || (u64)(uv - y) + (u64)stride * (height / 2) > size)
		return -EINVAL;

	pjob = kzalloc(sizeof(*pjob), GFP_KERNEL);
	if (!pjob)
		return -ENOMEM;
	pjob->ext = true;
	pjob->vdin_flushed = true;
	pjob->done = done;
	pjob->done_ctx = ctx;
	pjob->dst_addr = y;
	pjob->dst_addr_uv = uv;
	pjob->dst_w = width;
	pjob->dst_h = height;
	pjob->dst_stride = stride;
	pjob->dst_stride_uv = stride;
	pjob->dst_nv12 = true;
	pjob->in_w = mode_w;
	pjob->in_h = mode_h;
	pjob->interlaced = interlaced;
	pjob->line_ns = line_ns;

	/* as meson_wb_atomic_commit(): jobs complete in order, the head owns VDIN0 */
	spin_lock_irqsave(&mwb->lock, flags);
	/*
	 * The job is started and followed from the vsync interrupt, which DRM
	 * turns off when nobody holds a vblank reference: a writeback commit
	 * holds one, an external job has to take its own until it completes.
	 * Under a parked commit gate it joins the parked jobs without one.
	 */
	if (mwb->parked) {
		pjob->parked = true;
	} else {
		ret = drm_crtc_vblank_get(mwb->priv->crtc);
		if (ret) {
			spin_unlock_irqrestore(&mwb->lock, flags);
			kfree(pjob);
			return ret;
		}
	}
	first = list_empty(&mwb->pending_jobs);
	list_add_tail(&pjob->node, &mwb->pending_jobs);
	spin_unlock_irqrestore(&mwb->lock, flags);
	if (first)
		meson_wb_vdin_arm(mwb, pjob);
	return 0;
}
EXPORT_SYMBOL_GPL(meson_writeback_ext_queue);

/*
 * Fail every queued external job whose completion is @done with -ECANCELED:
 * a job writing has its write turned off first, so no buffer of the caller's
 * is written once this returns. @done is still called for each, from the
 * queue's work, in order. Returns how many were cancelled. Process context.
 */
int meson_writeback_ext_cancel(struct meson_wb_connector *mwb, void (*done)(void *ctx, int status))
{
	struct meson_wb_pending_job *pjob;
	unsigned long flags;
	int n = 0;

	spin_lock_irqsave(&mwb->lock, flags);
	list_for_each_entry(pjob, &mwb->pending_jobs, node) {
		if (!pjob->ext || pjob->done != done || pjob->src_ready)
			continue;
		/* writing, or holding the write a finished job handed over */
		if (pjob->vdin_setup && pjob->vdin_vsyncs >= 0)
			meson_wb_vdin_write(mwb->priv, false);
		pjob->vdin_status = -ECANCELED;
		pjob->src_ready = true;
		n++;
	}
	spin_unlock_irqrestore(&mwb->lock, flags);
	if (n)
		queue_work(system_dfl_wq, &mwb->blit_work);
	return n;
}
EXPORT_SYMBOL_GPL(meson_writeback_ext_cancel);

/* meson_writeback_ext_detach(), and with @done NULL every external user's jobs */
static int meson_wb_ext_detach(struct meson_wb_connector *mwb, void (*done)(void *ctx, int status))
{
	struct meson_wb_pending_job *pjob;
	unsigned long flags;
	bool fail = false;
	int n = 0;

	/* the job work holds ext_mutex from taking a job off the list to its @done */
	mutex_lock(&mwb->ext_mutex);
	spin_lock_irqsave(&mwb->lock, flags);
	list_for_each_entry(pjob, &mwb->pending_jobs, node) {
		if (!pjob->ext || !pjob->done || (done && pjob->done != done))
			continue;
		if (!pjob->src_ready) {
			if (pjob->vdin_setup && pjob->vdin_vsyncs >= 0)
				meson_wb_vdin_write(mwb->priv, false);
			pjob->vdin_status = -ECANCELED;
			pjob->src_ready = true;
			fail = true;
		}
		/* a V4L2 buffer's completion, vb2_buffer_done(), may run in atomic context */
		pjob->done(pjob->done_ctx, -ECANCELED);
		pjob->done = NULL;
		n++;
	}
	spin_unlock_irqrestore(&mwb->lock, flags);
	mutex_unlock(&mwb->ext_mutex);
	if (fail)
		queue_work(system_dfl_wq, &mwb->blit_work);
	return n;
}

/*
 * Complete every queued external job whose completion is @done at once, with
 * -ECANCELED, and forget it: once this returns, @done is not called again for
 * any job queued before it. A job's write is turned off first, as in
 * meson_writeback_ext_cancel(); the jobs themselves leave the queue later, in
 * order. For a user that cannot wait for its completions (a display that is
 * off never gives the vsync a job before them waits for). Returns how many
 * there were. Process context.
 */
int meson_writeback_ext_detach(struct meson_wb_connector *mwb, void (*done)(void *ctx, int status))
{
	return meson_wb_ext_detach(mwb, done);
}
EXPORT_SYMBOL_GPL(meson_writeback_ext_detach);

/*
 * @gone(@ctx) is called when the writeback connector goes (meson-drm unbinds),
 * before its jobs are failed; after it the user queues nothing and never calls
 * in again. NULL unsets it (a user going first). Process context.
 */
void meson_writeback_ext_set_gone(struct meson_wb_connector *mwb, void (*gone)(void *ctx), void *ctx)
{
	mutex_lock(&mwb->gone_mutex);
	mwb->ext_gone = gone;
	mwb->ext_gone_ctx = ctx;
	mutex_unlock(&mwb->gone_mutex);
}
EXPORT_SYMBOL_GPL(meson_writeback_ext_set_gone);

/*
 * @changed(@ctx, on, width, height) is called at each enable of the CRTC
 * (@on, with its active size) and each disable, in process context from the
 * commit, so a user can report the display going off or resizing without
 * waiting for a capture to fail. It must take no DRM lock. NULL unsets it.
 */
void meson_writeback_ext_set_changed(struct meson_wb_connector *mwb,
				     void (*changed)(void *ctx, bool on, u32 width, u32 height),
				     void *ctx)
{
	mutex_lock(&mwb->gone_mutex);
	mwb->ext_changed = changed;
	mwb->ext_changed_ctx = ctx;
	mutex_unlock(&mwb->gone_mutex);
}
EXPORT_SYMBOL_GPL(meson_writeback_ext_set_changed);

/* Whether meson_writeback_ext_set_skip_unchanged() can be turned on here */
bool meson_writeback_ext_has_crc(struct meson_wb_connector *mwb)
{
	return mwb->has_crc;
}
EXPORT_SYMBOL_GPL(meson_writeback_ext_has_crc);

/*
 * @on: a queued job waits until the picture differs, by the VPP's frame CRC,
 * from the one the last job captured (progressive modes; an interlaced job
 * is never held). While the last two frames differ, a job still hands the
 * write over to the next as without the gate, so motion keeps every frame;
 * otherwise a job starts at a vsync. Off: as before, and the next vsync starts a held job. The CRC runs only
 * while this is on, and the jobs' own vblank references keep the vsyncs it
 * reads coming: nothing is held or written for it otherwise.
 */
int meson_writeback_ext_set_skip_unchanged(struct meson_wb_connector *mwb, bool on)
{
	unsigned long flags;

	if (on && !mwb->has_crc)
		return -EOPNOTSUPP;
	spin_lock_irqsave(&mwb->lock, flags);
	if (!on)
		meson_wb_unpark(mwb);
	/* the first job captures: no picture to compare with yet */
	mwb->commit_seen = true;
	mwb->commit_new = true;
	mwb->crc_gate = on;
	mwb->crc_armed = false;
	mwb->crc_record = 0;
	mwb->crc_valid = false;
	mwb->crc_moving = false;
	mwb->crc_prev_ok = false;
	mwb->empty_sent = false;
	spin_unlock_irqrestore(&mwb->lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(meson_writeback_ext_set_skip_unchanged);

/* The CRTC was enabled (@on) or disabled: note its mode, tell the external user (meson_crtc.c) */
void meson_writeback_crtc_changed(struct meson_drm *priv, bool on)
{
	const struct drm_display_mode *mode = &priv->crtc->state->adjusted_mode;
	struct meson_wb_connector *mwb;
	unsigned long flags;

	if (!priv->writeback)
		return;
	mwb = container_of(priv->writeback, struct meson_wb_connector, base);
	spin_lock_irqsave(&mwb->lock, flags);
	mwb->mode_known = true;
	mwb->mode_on = on;
	mwb->mode_w = mode->hdisplay;
	mwb->mode_h = mode->vdisplay;
	mwb->mode_interlaced = mode->flags & DRM_MODE_FLAG_INTERLACE;
	mwb->mode_line_ns = meson_wb_line_ns(mode);
	spin_unlock_irqrestore(&mwb->lock, flags);
	mutex_lock(&mwb->gone_mutex);
	if (mwb->ext_changed)
		mwb->ext_changed(mwb->ext_changed_ctx, on, on ? mode->hdisplay : 0,
				 on ? mode->vdisplay : 0);
	mutex_unlock(&mwb->gone_mutex);
}

void meson_writeback_destroy(struct meson_drm *priv)
{
	struct meson_wb_connector *mwb;

	if (!priv->writeback)
		return;
	mwb = container_of(priv->writeback, struct meson_wb_connector, base);
	if (meson_wb_ext == mwb)
		meson_wb_ext = NULL;
	mutex_lock(&mwb->gone_mutex);
	if (mwb->ext_gone)
		mwb->ext_gone(mwb->ext_gone_ctx);
	mwb->ext_gone = NULL;
	mwb->ext_changed = NULL;
	mutex_unlock(&mwb->gone_mutex);
	/* a user with no callback, or jobs its callback left: nothing of theirs is called after this */
	meson_wb_ext_detach(mwb, NULL);
	/*
	 * the failed jobs out of the queue, with their vblank references, while
	 * the CRTC is whole (behind a DRM writeback job still waiting they stay).
	 * The vsync interrupt can still start the timer, and the timer queue the
	 * work, until meson_drv_unbind() frees it: meson_writeback_stop() then
	 * stops both
	 */
	flush_work(&mwb->blit_work);
}

/*
 * From meson_drv_unbind(), after free_irq(): with no vsync left to start it,
 * the timer is cancelled, so nothing queues the work again (the work itself
 * never starts the timer: only the vsync does), then the work is. The
 * connector is devm-allocated, freed after the unbind returns, so nothing of
 * it may run after this.
 */
void meson_writeback_stop(struct meson_drm *priv)
{
	struct meson_wb_connector *mwb;

	if (!priv->writeback)
		return;
	mwb = container_of(priv->writeback, struct meson_wb_connector, base);
	hrtimer_cancel(&mwb->vdin_start);
	hrtimer_cancel(&mwb->park_timer);
	cancel_work_sync(&mwb->blit_work);

	/*
	 * A GE2D job the work never reached (no vsync latched it, or its blit
	 * was cancelled) still holds its sources: signal its read fence and
	 * drop them, so no buffer is pinned and no writer waits on a fence that
	 * would never signal. The job itself stays where it was.
	 */
	if (!meson_wb_is_vdin(mwb)) {
		struct meson_wb_pending_job *pjob;

		list_for_each_entry(pjob, &mwb->pending_jobs, node)
			meson_wb_ge2d_release(mwb, pjob);
	}
}

int meson_writeback_create(struct meson_drm *priv)
{
	struct meson_wb_connector *mwb;
	struct drm_writeback_connector *wb;
	const u32 *formats = meson_wb_formats;
	int n_formats = ARRAY_SIZE(meson_wb_formats);
	int ret;

	/*
	 * The handle on the GE2D engine the node names: it binds when the
	 * engine is published (the module may load later) and survives a GE2D
	 * unbind/bind. None without the phandle: the GE2D backend fails its jobs.
	 */
	priv->ge2d = devm_twod_kclient_get(priv->dev, "amlogic,ge2d", "meson-wb", 1);
	if (IS_ERR(priv->ge2d))
		priv->ge2d = NULL;

	mwb = devm_kzalloc(priv->dev, sizeof(*mwb), GFP_KERNEL);
	if (!mwb)
		return -ENOMEM;

	mwb->priv = priv;
	mwb->backend = MESON_WB_GE2D;

	/* VDIN0 loopback where our TF-A opens VDIN: SM1, G12B (see the file banner) */
	if ((of_machine_is_compatible("amlogic,sm1") ||
	     of_machine_is_compatible("amlogic,g12b")) &&
	    !meson_wb_vdin_resources(priv, mwb)) {
		mwb->backend = MESON_WB_VDIN;
		formats = meson_wb_vdin_formats;
		n_formats = ARRAY_SIZE(meson_wb_vdin_formats);
		/* the VPP CRC: G12B reads 0 (meson_crtc_set_crc_source()) */
		mwb->has_crc = of_machine_is_compatible("amlogic,sm1");
	} else if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXL) &&
		   !meson_wb_vdin_resources(priv, mwb)) {
		/* GXL (S905X/S805X): the encoder-output tap; GXM is unmeasured */
		mwb->backend = MESON_WB_VDIN_ENC;
		formats = meson_wb_vdin_formats;
		n_formats = ARRAY_SIZE(meson_wb_vdin_formats);
	}
	dev_info(priv->dev, "writeback: %s backend\n",
		 mwb->backend == MESON_WB_VDIN ? "VDIN0 post-blend" :
		 mwb->backend == MESON_WB_VDIN_ENC ? "VDIN0 encoder tap" : "GE2D OSD1");
	spin_lock_init(&mwb->lock);
	INIT_LIST_HEAD(&mwb->pending_jobs);
	INIT_WORK(&mwb->blit_work, meson_wb_blit_work);
	mwb->fence_context = dma_fence_context_alloc(1);
	mutex_init(&mwb->vdin_mutex);
	mutex_init(&mwb->ext_mutex);
	mutex_init(&mwb->gone_mutex);
	/*
	 * Not _HARD: the callback takes mwb->lock and the canvas lock, both
	 * spinlock_t. Without the flag it still expires in hard IRQ, except on
	 * PREEMPT_RT, where it moves to the softirq thread and those locks may
	 * sleep.
	 */
	hrtimer_setup(&mwb->vdin_start, meson_wb_vdin_start_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	/* the same: its callback takes mwb->lock */
	hrtimer_setup(&mwb->park_timer, meson_wb_park_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	mwb->vsync_line = -1;
	ret = devm_add_action_or_reset(priv->dev, meson_wb_vdin_cancel_start, mwb);
	if (ret)
		return ret;
	/* after the cancel action: devm frees the IRQs first, then stops the timers */
	if (mwb->backend == MESON_WB_VDIN) {
		ret = meson_wb_vdin_irqs(priv, mwb);
		if (ret)
			return ret;
		dev_info(priv->dev, "writeback: VDIN0 %s\n",
			 mwb->vdin_irqs ? "vsync and write-done IRQs" : "polled (no vdin0 IRQs in the DT)");
	}

	wb = &mwb->base;

	drm_connector_helper_add(&wb->base, &meson_wb_conn_helper_funcs);

	ret = drm_writeback_connector_init(priv->drm, wb,
					   &meson_wb_connector_funcs,
					   NULL,
					   formats, n_formats, 1);
	if (ret)
		return ret;

	/*
	 * The writeback encoder must be cloneable with all other encoders
	 * on the same CRTC, otherwise drm_atomic_helper_check_modeset()
	 * rejects the commit. Set possible_clones on all encoders sharing
	 * this CRTC to include each other, including each encoder's own bit.
	 */
	{
		struct drm_encoder *enc;
		u32 wb_mask = drm_encoder_mask(&wb->encoder);

		wb->encoder.possible_clones = 0;
		drm_for_each_encoder(enc, priv->drm) {
			if (enc->possible_crtcs & wb->encoder.possible_crtcs) {
				wb->encoder.possible_clones |=
					drm_encoder_mask(enc);
				enc->possible_clones |=
					drm_encoder_mask(enc) | wb_mask;
			}
		}
	}

	priv->writeback = wb;
	if (meson_wb_is_vdin(mwb))
		meson_wb_ext = mwb;

	return 0;
}
