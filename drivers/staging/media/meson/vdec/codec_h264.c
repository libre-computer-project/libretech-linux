// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2019 BayLibre, SAS
 * Author: Maxime Jourdan <mjourdan@baylibre.com>
 */

#include <linux/module.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include <media/v4l2-ctrls.h>

/*
 * Module parameter: I-frame-only decode mode (overrides V4L2 control).
 * 0 = normal decode (default), 1 = I-frames only.
 * BSP reference: vmh264.c i_only_flag module_param.
 */
static unsigned int i_only_flag;
module_param(i_only_flag, uint, 0644);
MODULE_PARM_DESC(i_only_flag, "H.264 I-frame-only decode: 0=normal, 1=I-only");

/*
 * H.264 MMU mode: power on HEVC SAO pipeline for compressed references.
 * 0 = disabled (default), 1 = enable HEVC SAO register init (G12A+ only).
 * Phase 1: register init only, no decode path change.
 */
static bool h264_mmu_enable;
module_param(h264_mmu_enable, bool, 0644);
MODULE_PARM_DESC(h264_mmu_enable, "H.264 MMU: 0=off (default), 1=HEVC SAO init (G12A+)");

/*
 * KI-152: after the KI-091 harvest has delivered the held last frame at the
 * EOS drain, keep the stall watchdog from aborting the session while the
 * firmware stays parked at that last macroblock.  1 = hold (default),
 * 0 = previous behaviour (reset ladder, then abort), kept for A/B runs.
 */
static bool h264_drain_hold = true;
module_param(h264_drain_hold, bool, 0644);
MODULE_PARM_DESC(h264_drain_hold, "H.264 KI-152: hold (do not abort) at the harvested last MB during drain: 1=on (default), 0=off");

/*
 * KI-170 (N23): a client that queues all input and sends EOS early (codec2
 * does, ~0.75 s into a 30-frame clip) sets should_stop while the firmware is
 * still mid-stream.  If the check timer then catches the firmware at a
 * picture's last MB, the KI-091 harvest delivers a frame the firmware would
 * still emit itself, under a fallback timestamp the client has no Work for.
 * 1 = harvest only when all the VIFIFO still holds is the driver's own EOS
 * sequence (the stream's input is exhausted, i.e. the real EOS wedge);
 * 0 = previous behaviour, kept for A/B runs.
 */
static bool h264_harvest_guard = true;
module_param(h264_harvest_guard, bool, 0644);
MODULE_PARM_DESC(h264_harvest_guard, "H.264 KI-170: harvest the held frame only once the stream's input is consumed: 1=on (default), 0=off");

/*
 * KI-152 / KI-VDEC-ARCH-001: halt the VDEC_1 firmware at the end of the EOS
 * drain (drain_finalize), so the session ends neither aborted (queue error)
 * nor with the engine left running parked at the last macroblock while the
 * client reclaims its CAPTURE buffers.  1 = halt (default), 0 = previous
 * behaviour (firmware left running until STREAMOFF), kept for A/B runs.
 */
static bool h264_drain_halt = true;
module_param(h264_drain_halt, bool, 0644);
MODULE_PARM_DESC(h264_drain_halt, "H.264: halt the firmware at drain completion: 1=on (default), 0=off");

#include "vdec_helpers.h"
#include "vdec_debugfs.h"
#include "dos_regs.h"
#include "hevc_regs.h"
#include "codec_h264.h"
#include "vdec_hevc.h"
#include "vdec_1.h"

#define SIZE_EXT_FW	(20 * SZ_1K)
#define SIZE_WORKSPACE	0x1ee000
#define SIZE_SEI	(8 * SZ_1K)

/*
 * Canvas IDs allocated per NV12 capture buffer (Y + interleaved U/V), matching
 * NUM_CANVAS_NV12 in vdec_helpers.c.  amvdec_set_canvases() fills
 * sess->canvas_alloc[] this many entries per buffer, in fw_idx order, so the
 * recon Y canvas ID reverse-maps to a fw_idx via canvas_alloc[fw_idx * 2].
 */
#define H264_CANVAS_PER_BUF	2

/*
 * POWER_CTL_VLD bits (VLD = Variable Length Decoder power control).
 * BSP vmh264.c sets (0 << 10) | (1 << 9) | (1 << 6) at init and
 * chunk-feed time.  Bit 10 is documented as disabled (always 0).
 */
#define POWER_CTL_VLD_MEM_GATE		BIT(9)	/* VLD memory clock gate */
#define POWER_CTL_VLD_PSCALE_CLK	BIT(6)	/* PSCALE clock enable */

/*
 * AV_SCRATCH_F error-recovery control bits, passed to firmware.
 * BSP vmh264.c masks with 0xffffffc3 (clears bits [5:2]), then sets:
 *   bit 4: error_recovery_mode (1 = skip-to-IDR on error)
 *   bit 7: ucode IP-only mode flag (set for IP_ONLY_PARAM ucode)
 *   bit 6: IP-only decode enable (BSP conditionally sets/clears)
 */
#define ERR_RECOVERY_MODE		BIT(4)
#define ERR_RECOVERY_IP_ONLY		BIT(7)

/*
 * AV_SCRATCH_F bit 6: the firmware does not reorder.  It hands each picture out
 * as soon as it is decoded, in decode order, instead of keeping it until its
 * store holds more pictures than SCRATCH0_REF_MINUS1.  It decodes every kind of
 * picture either way.  The BSP's name for it is "IP only" (vmh264.c
 * UCODE_IP_ONLY_PARAM): a stream without B pictures needs no reordering.
 */
#define NO_REORDER_FW_MODE		BIT(6)

/*
 * MDEC_PIC_DC_THRESH threshold value.  Set identically in BSP for
 * Meson8+ SoCs (vmh264.c:9946,10016).  The four bytes pack DC prediction
 * thresholds for the picture-layer decoder:
 *   [31:24] = 0x40  intra luma threshold
 *   [23:16] = 0x40  intra chroma threshold
 *   [15:8]  = 0x38  inter threshold
 *   [7:0]   = 0xaa  blend/mix threshold
 * These values are hardware tuning constants, not user-configurable.
 */
#define MDEC_PIC_DC_THRESH_DEFAULT	0x404038aa

/*
 * MDEC_PIC_DC_CTRL reset pulse mask.  BSP vmh264.c:9929-9930 writes
 * 0xbf << 24 then immediately clears it, resetting the DC control
 * logic in bits [30:24].  0xBF = all bits in [30:24] except bit 30.
 */
#define MDEC_PIC_DC_CTRL_RESET_MASK	(0xbf << 24)

/*
 * IQIDCT_CONTROL initial value.  BSP vmh264.c:10025-10027 writes 0x200
 * when CSD data is not yet available (GXL+).  This sets bit 9, which
 * enables the default quantization matrix path.
 */
#define IQIDCT_CONTROL_INIT		0x200

/*
 * IQIDCT_CONTROL bit 16: disable DCAC DDR read cache.
 * Required for narrow frames (width <= 256px) to avoid zero-output
 * on G12A/SM1.  BSP vmh264.c:4685-4687.
 */
#define IQIDCT_DCAC_DDR_CACHE_DIS	BIT(16)

/*
 * DCAC_DDR_BYTE64_CTL low nibble value for narrow-frame workaround.
 * BSP vmh264.c:4688 sets low nibble to 0xa when disabling DDR cache
 * for sub-256px-wide streams on G12A+.
 */
#define DCAC_DDR_BYTE64_LOW_MASK	0xf
#define DCAC_DDR_BYTE64_NARROW_VAL	0xa

/*
 * ISR status field: number of decoded frames ready, in bits [15:8].
 */
#define NUM_FRAMES_BIT		8
#define NUM_FRAMES_MASK		GENMASK(7, 0)

/*
 * AV_SCRATCH_2 seq_info field layout (BSP vmh264.c:1153-1155,6588-6590):
 *   bit 15:    frame_mbs_only_flag
 *   bit 13-14: chroma_format_idc (1=4:2:0, 2=4:2:2, 3=4:4:4)
 */
#define SEQ_INFO_CHROMA_FMT_BIT	13
#define SEQ_INFO_CHROMA_FMT_MASK	GENMASK(1, 0)

/*
 * H.264 profile_idc values.  The firmware's 8-bit 4:2:0 pipeline only
 * supports Baseline (66), Main (77), and High (100).  High10 (110),
 * High 4:2:2 (122), and High 4:4:4 Predictive (244) require 10-bit
 * or non-4:2:0 chroma support that the hardware lacks.
 *
 * High10 produces garbage (~19 dB PSNR) because 10-bit coefficients
 * overflow the 8-bit IQIDCT pipeline.  High 4:2:2 and High 4:4:4
 * silently produce 0 frames.
 */
/*
 * H.264 NAL unit types relevant for I-only decode filtering.
 * When i_only is enabled, only IDR (type 5) and non-VCL NALs are fed
 * to the firmware; non-IDR VCL NALs (type 1) are skipped.
 * This makes the firmware decode only IDR I-frames.
 * See ITU-T H.264 Table 7-1.
 */
#define NAL_TYPE_SLICE			1	/* non-IDR coded slice */
#define NAL_TYPE_IDR			5	/* IDR coded slice */

#define H264_PROFILE_HIGH10		110
#define H264_PROFILE_HIGH_422		122
#define H264_PROFILE_HIGH_444_PRED	244

/*
 * AV_SCRATCH_6 crop info layout (BSP vmh264.c:1166-1168):
 *   [31:16] = (left << 8 | right) << 1
 *   [15:0]  = (top << 8 | bottom) << (2 - frame_mbs_only_flag)
 * The upstream driver only uses right (bits [23:16]) and bottom ([7:0]).
 */
#define CROP_BOTTOM_MASK	GENMASK(7, 0)
#define CROP_RIGHT_BIT		16
#define CROP_RIGHT_MASK		GENMASK(7, 0)

/*
 * AV_SCRATCH_0 resume command word layout:
 *   [31:24] = max_reference_size
 *   [23:16] = DPB size (num_dst_bufs)
 *   [15:8]  = max_reference_size - 1
 * BSP vmh264.c:9962-9964.
 */
#define SCRATCH0_MAX_REF_BIT	24
#define SCRATCH0_DPB_SIZE_BIT	16
#define SCRATCH0_REF_MINUS1_BIT	8

/*
 * Maximum DPB (decoded picture buffer) size the g12a/gxl_h264.bin firmware can
 * manage -- its internal buffer_spec[] has 24 entries (mirrors the driver's
 * MAX_REF_PIC_NUM).  A larger value in AV_SCRATCH_0[23:16] overflows the
 * firmware's buffer table and wedges the C-core reconstruction on the first
 * frame.  The platform table caps CAPTURE buffers at this value; clamp here too
 * so the firmware-facing DPB size is never over the limit regardless of client.
 */
#define H264_FW_MAX_DPB		24

/*
 * h264->max_refs counts the picture being decoded as well as its references
 * (the firmware's value plus one, as in the BSP's vh264.c), so a stream with
 * the 16 references the H.264 spec allows needs 17.
 */
#define H264_MAX_REFS		(16 + 1)

/*
 * Offset added by the firmware which must be substracted
 * from the workspace phyaddr
 */
#define WORKSPACE_BUF_OFFSET	0x1000000

/* ISR status */
#define CMD_MASK		GENMASK(7, 0)
#define CMD_SRC_CHANGE		1
#define CMD_FRAMES_READY	2
#define CMD_FATAL_ERROR		6
#define CMD_BAD_WIDTH		7
#define CMD_BAD_HEIGHT		8

#define SEI_DATA_READY	BIT(15)

/* Picture type */
#define PIC_TOP_BOT	5
#define PIC_BOT_TOP	6

/* Size of Motion Vector per macroblock */
#define MB_MV_SIZE	96

/* Frame status data */
#define PIC_STRUCT_BIT	5
#define PIC_STRUCT_MASK	GENMASK(2, 0)
#define BUF_IDX_MASK	GENMASK(4, 0)
#define ERROR_FLAG	BIT(9)
#define OFFSET_BIT	16
#define OFFSET_MASK	GENMASK(15, 0)

/* Bitstream parsed data */
#define MB_TOTAL_BIT	8
#define MB_TOTAL_MASK	GENMASK(15, 0)
#define MB_WIDTH_MASK	GENMASK(7, 0)
#define MAX_REF_BIT	24
#define MAX_REF_MASK	GENMASK(6, 0)
#define AR_IDC_BIT	16
#define AR_IDC_MASK	GENMASK(7, 0)
#define AR_PRESENT_FLAG	BIT(0)
#define AR_EXTEND	0xff

/*
 * Buffer to send to the ESPARSER to signal End Of Stream for H.264.
 * This is a 16x16 encoded picture that will trigger drain firmware-side.
 * There is no known alternative.
 */
static const u8 eos_sequence[SZ_4K] = {
	0x00, 0x00, 0x00, 0x01, 0x06, 0x05, 0xff, 0xe4, 0xdc, 0x45, 0xe9, 0xbd,
	0xe6, 0xd9, 0x48, 0xb7,	0x96, 0x2c, 0xd8, 0x20, 0xd9, 0x23, 0xee, 0xef,
	0x78, 0x32, 0x36, 0x34, 0x20, 0x2d, 0x20, 0x63,	0x6f, 0x72, 0x65, 0x20,
	0x36, 0x37, 0x20, 0x72, 0x31, 0x31, 0x33, 0x30, 0x20, 0x38, 0x34, 0x37,
	0x35, 0x39, 0x37, 0x37, 0x20, 0x2d, 0x20, 0x48, 0x2e, 0x32, 0x36, 0x34,
	0x2f, 0x4d, 0x50, 0x45,	0x47, 0x2d, 0x34, 0x20, 0x41, 0x56, 0x43, 0x20,
	0x63, 0x6f, 0x64, 0x65, 0x63, 0x20, 0x2d, 0x20,	0x43, 0x6f, 0x70, 0x79,
	0x6c, 0x65, 0x66, 0x74, 0x20, 0x32, 0x30, 0x30, 0x33, 0x2d, 0x32, 0x30,
	0x30, 0x39, 0x20, 0x2d, 0x20, 0x68, 0x74, 0x74, 0x70, 0x3a, 0x2f, 0x2f,
	0x77, 0x77, 0x77, 0x2e,	0x76, 0x69, 0x64, 0x65, 0x6f, 0x6c, 0x61, 0x6e,
	0x2e, 0x6f, 0x72, 0x67, 0x2f, 0x78, 0x32, 0x36,	0x34, 0x2e, 0x68, 0x74,
	0x6d, 0x6c, 0x20, 0x2d, 0x20, 0x6f, 0x70, 0x74, 0x69, 0x6f, 0x6e, 0x73,
	0x3a, 0x20, 0x63, 0x61, 0x62, 0x61, 0x63, 0x3d, 0x31, 0x20, 0x72, 0x65,
	0x66, 0x3d, 0x31, 0x20,	0x64, 0x65, 0x62, 0x6c, 0x6f, 0x63, 0x6b, 0x3d,
	0x31, 0x3a, 0x30, 0x3a, 0x30, 0x20, 0x61, 0x6e,	0x61, 0x6c, 0x79, 0x73,
	0x65, 0x3d, 0x30, 0x78, 0x31, 0x3a, 0x30, 0x78, 0x31, 0x31, 0x31, 0x20,
	0x6d, 0x65, 0x3d, 0x68, 0x65, 0x78, 0x20, 0x73, 0x75, 0x62, 0x6d, 0x65,
	0x3d, 0x36, 0x20, 0x70,	0x73, 0x79, 0x5f, 0x72, 0x64, 0x3d, 0x31, 0x2e,
	0x30, 0x3a, 0x30, 0x2e, 0x30, 0x20, 0x6d, 0x69,	0x78, 0x65, 0x64, 0x5f,
	0x72, 0x65, 0x66, 0x3d, 0x30, 0x20, 0x6d, 0x65, 0x5f, 0x72, 0x61, 0x6e,
	0x67, 0x65, 0x3d, 0x31, 0x36, 0x20, 0x63, 0x68, 0x72, 0x6f, 0x6d, 0x61,
	0x5f, 0x6d, 0x65, 0x3d,	0x31, 0x20, 0x74, 0x72, 0x65, 0x6c, 0x6c, 0x69,
	0x73, 0x3d, 0x30, 0x20, 0x38, 0x78, 0x38, 0x64,	0x63, 0x74, 0x3d, 0x30,
	0x20, 0x63, 0x71, 0x6d, 0x3d, 0x30, 0x20, 0x64, 0x65, 0x61, 0x64, 0x7a,
	0x6f, 0x6e, 0x65, 0x3d, 0x32, 0x31, 0x2c, 0x31, 0x31, 0x20, 0x63, 0x68,
	0x72, 0x6f, 0x6d, 0x61,	0x5f, 0x71, 0x70, 0x5f, 0x6f, 0x66, 0x66, 0x73,
	0x65, 0x74, 0x3d, 0x2d, 0x32, 0x20, 0x74, 0x68,	0x72, 0x65, 0x61, 0x64,
	0x73, 0x3d, 0x31, 0x20, 0x6e, 0x72, 0x3d, 0x30, 0x20, 0x64, 0x65, 0x63,
	0x69, 0x6d, 0x61, 0x74, 0x65, 0x3d, 0x31, 0x20, 0x6d, 0x62, 0x61, 0x66,
	0x66, 0x3d, 0x30, 0x20,	0x62, 0x66, 0x72, 0x61, 0x6d, 0x65, 0x73, 0x3d,
	0x30, 0x20, 0x6b, 0x65, 0x79, 0x69, 0x6e, 0x74,	0x3d, 0x32, 0x35, 0x30,
	0x20, 0x6b, 0x65, 0x79, 0x69, 0x6e, 0x74, 0x5f, 0x6d, 0x69, 0x6e, 0x3d,
	0x32, 0x35, 0x20, 0x73, 0x63, 0x65, 0x6e, 0x65, 0x63, 0x75, 0x74, 0x3d,
	0x34, 0x30, 0x20, 0x72,	0x63, 0x3d, 0x61, 0x62, 0x72, 0x20, 0x62, 0x69,
	0x74, 0x72, 0x61, 0x74, 0x65, 0x3d, 0x31, 0x30,	0x20, 0x72, 0x61, 0x74,
	0x65, 0x74, 0x6f, 0x6c, 0x3d, 0x31, 0x2e, 0x30, 0x20, 0x71, 0x63, 0x6f,
	0x6d, 0x70, 0x3d, 0x30, 0x2e, 0x36, 0x30, 0x20, 0x71, 0x70, 0x6d, 0x69,
	0x6e, 0x3d, 0x31, 0x30,	0x20, 0x71, 0x70, 0x6d, 0x61, 0x78, 0x3d, 0x35,
	0x31, 0x20, 0x71, 0x70, 0x73, 0x74, 0x65, 0x70,	0x3d, 0x34, 0x20, 0x69,
	0x70, 0x5f, 0x72, 0x61, 0x74, 0x69, 0x6f, 0x3d, 0x31, 0x2e, 0x34, 0x30,
	0x20, 0x61, 0x71, 0x3d, 0x31, 0x3a, 0x31, 0x2e, 0x30, 0x30, 0x00, 0x80,
	0x00, 0x00, 0x00, 0x01,	0x67, 0x4d, 0x40, 0x0a, 0x9a, 0x74, 0xf4, 0x20,
	0x00, 0x00, 0x03, 0x00, 0x20, 0x00, 0x00, 0x06,	0x51, 0xe2, 0x44, 0xd4,
	0x00, 0x00, 0x00, 0x01, 0x68, 0xee, 0x32, 0xc8, 0x00, 0x00, 0x00, 0x01,
	0x65, 0x88, 0x80, 0x20, 0x00, 0x08, 0x7f, 0xea, 0x6a, 0xe2, 0x99, 0xb6,
	0x57, 0xae, 0x49, 0x30,	0xf5, 0xfe, 0x5e, 0x46, 0x0b, 0x72, 0x44, 0xc4,
	0xe1, 0xfc, 0x62, 0xda, 0xf1, 0xfb, 0xa2, 0xdb,	0xd6, 0xbe, 0x5c, 0xd7,
	0x24, 0xa3, 0xf5, 0xb9, 0x2f, 0x57, 0x16, 0x49, 0x75, 0x47, 0x77, 0x09,
	0x5c, 0xa1, 0xb4, 0xc3, 0x4f, 0x60, 0x2b, 0xb0, 0x0c, 0xc8, 0xd6, 0x66,
	0xba, 0x9b, 0x82, 0x29,	0x33, 0x92, 0x26, 0x99, 0x31, 0x1c, 0x7f, 0x9b,
	0x00, 0x00, 0x01, 0x0ff,
};

static const u8 *codec_h264_eos_sequence(u32 *len)
{
	*len = ARRAY_SIZE(eos_sequence);
	return eos_sequence;
}

/* Bytes of a buffer searched for an SPS once the first one is known. */
#define SPS_SCAN_LATER		512U

/* Steps of a mid-stream size change, see codec_h264_drc_step(). */
enum h264_drc_state {
	H264_DRC_NONE,
	H264_DRC_FLUSH,		/* deliver the old sequence, then the event */
	H264_DRC_LAST,		/* return the empty LAST buffer */
};

struct codec_h264 {
	/* Restarted during a drain, and only eos_sequence is left to read. */
	bool at_end;

	/* H.264 decoder requires an extended firmware */
	void      *ext_fw_vaddr;
	dma_addr_t ext_fw_paddr;

	/* Buffer for the H.264 Workspace */
	void      *workspace_vaddr;
	dma_addr_t workspace_paddr;

	/* Buffer for the H.264 references MV */
	void      *ref_vaddr;
	dma_addr_t ref_paddr;
	u32	   ref_size;

	/* Buffer for parsed SEI data */
	void      *sei_vaddr;
	dma_addr_t sei_paddr;

	u32 mb_width;
	u32 mb_height;
	u32 max_refs;

	/* Decode stall watchdog (BSP vmh264.c:check_timer_func).
	 * Fires every 50ms; checks MBY_MBX register for macroblock
	 * progress.  If no progress for decode_timeout_ms, aborts.
	 */
	struct timer_list check_timer;
	struct amvdec_session *sess;	/* back-pointer for timer callback */
	unsigned long start_process_time;	/* jiffies when decode started */
	u32 last_mby_mbx;			/* previous MBY_MBX value */
	u32 timeout_count;			/* consecutive stall checks */
	unsigned int stall_recovery_count;	/* buffer-manager reset attempts */
	/*
	 * KI-091 completion-race recovery: one-shot guard so the held last
	 * frame is harvested + delivered exactly once per drain stall.  The
	 * 50ms watchdog fires ~100 times across the firmware's 5s wedge; this
	 * stops the same buffer being delivered on every tick.  Re-armed in
	 * codec_h264_start_watchdog() (called on every progress event and at
	 * resume), so a later GOP/segment can recover its own last frame.
	 */
	bool held_frame_harvested;
	/*
	 * sess->start_cmds when the last EOS sequence was fed, -1 before the
	 * first.  A drain whose EOS is not in the VIFIFO yet has an older one.
	 */
	int eos_fed_starts;
	/* I-frame-only decode mode (from V4L2_CID_MESON_VDEC_I_ONLY) */
	bool i_only;
	/* Pictures are handed out as decoded: V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY */
	bool no_reorder;
	/* True when vdec_hevc_power_on() succeeded for H.264 MMU mode */
	bool hevc_powered;

	/*
	 * SPS-parsed dimensions, extracted in pre_queue from the raw
	 * bitstream before the firmware sees it.  Used as fallback when
	 * the firmware's 8-bit mb_width field overflows at exactly 4096px
	 * (256 MBs -> wraps to 0).
	 */
	u32 sps_mb_width;	/* pic_width_in_mbs_minus1 + 1 */
	u32 sps_mb_height;	/* (pic_height_in_map_units_minus1 + 1) * 2 if !frame_mbs_only */
	u8  sps_level_idc;	/* level_idc from SPS; 0 if not yet parsed */

	/*
	 * Mid-stream size change: its step, and the new size that is announced
	 * once the old sequence is delivered.  Written under drc_lock.
	 */
	struct mutex drc_lock;
	struct delayed_work drc_work;
	enum h264_drc_state drc_state;
	u32 drc_width;
	u32 drc_height;
	u32 drc_coded_width;
	u32 drc_coded_height;
	u32 drc_dpb_size;
	/* codec_h264_bufs_back(): the queued buffers, and since when so many */
	u32 drc_queued;
	unsigned long drc_queued_since;
};

/*
 * Decode stall watchdog interval (BSP vmh264.c CHECK_INTERVAL).
 * The timer fires this often to sample MBY_MBX for progress.
 */
#define CHECK_INTERVAL		msecs_to_jiffies(50)
#define TIMEOUT_STALL_COUNT	2	/* consecutive stalls before abort */
#define H264_STALL_RECOVERY_MAX	3	/* buffer-manager resets before abort */

/* A client that shows 10 pictures a second gives a buffer back in this time. */
#define H264_BUFS_BACK_TIMEOUT	msecs_to_jiffies(100)

/*
 * KI-125: the VDEC_1 H.264 firmware refuses to advance decode until the VLD
 * input FIFO holds more than 255 bytes (firmware PC 0x003a gates `bytes > 255`;
 * 0x005c busy-waits while `bytes < 192`).  A no-progress stall with the VIFIFO
 * below this mark is a source underrun (the firmware is correctly waiting for
 * data), not a decode hang -- measured: ready_src=0 at the wedge.
 */
#define H264_VIFIFO_UNDERRUN	256

static void codec_h264_start_watchdog(struct codec_h264 *h264)
{
	h264->start_process_time = jiffies;
	h264->timeout_count = TIMEOUT_STALL_COUNT;
	h264->last_mby_mbx = 0;
	/*
	 * Re-arm the KI-091 one-shot: this runs on every decode-progress
	 * event, so after the firmware emits a real frame (or a new GOP
	 * starts) the next genuine completion-race stall is allowed to
	 * harvest its own held frame again.
	 */
	h264->held_frame_harvested = false;
}

/*
 * The EOS sequence of this drain is in the VIFIFO.  Give the firmware a whole
 * stall window to act on it.  At the end of a stream whose client sends STOP
 * late the firmware has been idle at the last MB for long, so the running
 * window may end at any moment.  The release pairs with the acquire in
 * codec_h264_check_timer(): who sees the EOS sees the new window too.
 */
static void codec_h264_eos_queued(struct amvdec_session *sess)
{
	struct codec_h264 *h264 = sess->priv;

	WRITE_ONCE(h264->start_process_time, jiffies);
	h264->timeout_count = TIMEOUT_STALL_COUNT;
	/* Pairs with the acquire in codec_h264_check_timer(). */
	smp_store_release(&h264->eos_fed_starts, atomic_read(&sess->start_cmds));
}

/*
 * check_timer callback -- mirrors BSP vmh264.c:9675 check_timer_func.
 *
 * Reads MBY_MBX (macroblock decode position register) to detect
 * whether the firmware is making progress.  If the position hasn't
 * changed for decode_timeout_ms, declare a stall and abort.
 *
 * Unlike the BSP which also checks DPB_STATUS_REG to distinguish
 * decode vs. parse stalls, we keep it simple: any stall beyond
 * the timeout triggers abort.  The upstream driver's existing
 * vdec_wait_inactive handles shutdown-path timeouts separately.
 */
/*
 * Check if MBY_MBX indicates the last macroblock of the frame.
 * MBY_MBX format: [15:8] = mb_x (0-indexed), [7:0] = mb_y (0-indexed).
 * Returns true if the firmware has reached the final macroblock but
 * AV_SCRATCH_0 is still 0 (no completion command written).
 *
 * This detects a firmware race where decode completes but the
 * completion signal (CMD_FRAMES_READY) is lost -- same class as
 * the MPEG12 BUFFEROUT race patched in vdec_1.c (KI-091).
 */
static bool codec_h264_frame_done_no_signal(struct codec_h264 *h264,
					    struct amvdec_core *core,
					    u32 mby_mbx)
{
	u32 last_mb_x, last_mb_y, expected;

	if (!h264->mb_width || !h264->mb_height)
		return false;

	last_mb_x = h264->mb_width - 1;
	last_mb_y = h264->mb_height - 1;
	expected = (last_mb_x << 8) | last_mb_y;

	if ((mby_mbx & 0xffff) != expected)
		return false;

	/* Last MB reached -- check if firmware forgot to signal */
	return amvdec_read_dos(core, AV_SCRATCH_0) == 0;
}

/*
 * The firmware has finished a picture and waits for a CAPTURE buffer that only
 * the client can give back, a paused player that keeps its pictures for example.
 *
 * It has taken every buffer it was offered (both recycle mailboxes are empty),
 * and the driver has none left to offer (nothing waits for a mailbox).  With a
 * free buffer at hand this is false, and the stall timer runs.
 * v4l2_m2m_num_dst_bufs_ready() counts the buffers that the firmware uses as
 * references too, so it only tells whether the client holds one.
 */
static bool codec_h264_needs_client_buf(struct amvdec_session *sess,
					struct amvdec_core *core, u32 mby_mbx)
{
	return v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx) < sess->num_dst_bufs &&
	       list_empty(&sess->bufs_recycle) &&
	       bitmap_empty(sess->drop_recycle, VB2_MAX_FRAME) &&
	       bitmap_empty(sess->slots_drop, 32) &&
	       !amvdec_read_dos(core, AV_SCRATCH_7) &&
	       !amvdec_read_dos(core, AV_SCRATCH_8) &&
	       codec_h264_frame_done_no_signal(sess->priv, core, mby_mbx);
}

/*
 * codec_h264_harvest_held_frame() - recover the last decoded H.264 frame at
 * the KI-091 completion-signal stall.
 *
 * Mechanism (ground-truthed on G12B/A311D with g12a_h264.bin, the upstream
 * CMD_FRAMES_READY/AV_SCRATCH_0 protocol -- NOT the BSP DPB_STATUS_REG path).
 * At EOS the firmware decodes the final picture to completion (MBY_MBX at the
 * last MB) and parks it in the DPB awaiting output-on-next-picture, but the
 * pending-output counter SRAM[0x1c7] reads a stale 0 on 12nm AMRISC, so the
 * frame-emit loop at AMRISC 0x19eb skips: CMD_FRAMES_READY is never raised and
 * AV_SCRATCH_1 (the host-readable buffer index, written only with that signal)
 * is never updated.  The held buffer's index therefore cannot be read from any
 * AV_SCRATCH register.
 *
 * BUT the firmware programs the recon (currently-decoding) canvas IDs into
 * REC_CANVAS_ADDR via CURR_CANVAS_CTRL (AMRISC 0x171c), and they persist there.
 * Layout: Y in bits [7:0], U/V in [15:8]/[23:16].  The driver fills
 * sess->canvas_alloc[] in DPB order in the same amvdec_set_canvases() loop that
 * fills sess->fw_idx_to_vb2_idx[], with H264_CANVAS_PER_BUF (2) canvas IDs per
 * buffer (Y at canvas_alloc[2k], U/V at canvas_alloc[2k+1] for fw_idx k).  So
 * the recon Y canvas ID reverse-maps: find j with canvas_alloc[j] == recon_y,
 * fw_idx = j / H264_CANVAS_PER_BUF, then deliver fw_idx_to_vb2_idx[fw_idx].
 *
 * Because decode order == display order at the EOS boundary (the last decoded
 * picture IS the lowest-POC frame still pending output -- verified: the dropped
 * DISPLAY frame is always the final one, both for 0-B and B-frame streams), the
 * recon-canvas buffer is exactly the held display frame.  We do NOT attempt to
 * resolve a mid-stream reorder ambiguity: this path runs only at the drain
 * stall, where the held frame is unambiguously the last one.
 *
 * Returns the fw_idx (>= 0) of the held buffer, or -1 if it cannot be resolved
 * (recon canvas not yet set, or the Y ID is not in canvas_alloc[]).
 */
static int codec_h264_harvest_held_frame(struct codec_h264 *h264,
					 struct amvdec_core *core,
					 struct amvdec_session *sess)
{
	u32 rec_canvas = amvdec_read_dos(core, REC_CANVAS_ADDR);
	u8 recon_y = rec_canvas & 0xff;	/* recon Y canvas ID */
	u32 j;

	/* Recon canvas not programmed yet (no picture decoded) -- nothing to do. */
	if (!sess->canvas_num)
		return -1;

	for (j = 0; j < sess->canvas_num && j < MAX_CANVAS; j++) {
		if (sess->canvas_alloc[j] == recon_y) {
			u32 fw_idx = j / H264_CANVAS_PER_BUF;

			if (fw_idx >= ARRAY_SIZE(sess->fw_idx_to_vb2_idx))
				return -1;
			return (int)fw_idx;
		}
	}

	return -1;
}

/*
 * codec_h264_harvest_blocked() - KI-170 (N23) guard on the KI-091 harvest.
 *
 * The harvest is meant for the EOS wedge, where the firmware has consumed
 * the stream's input and the VIFIFO holds at most the EOS sequence the driver
 * queued itself on DEC_CMD_STOP: eos_sequence plus the esparser's 512-byte
 * search pattern (SEARCH_PATTERN_LEN, appended to every write).  Measured on
 * GXL A17: 3060 bytes at the real wedge (2 inputs outstanding) against
 * 532212-603124 bytes at a mid-stream pause after an early EOS (20-23
 * inputs).  With more than that in the VIFIFO the firmware is mid-stream
 * (paused at a picture boundary) and will emit the frame itself.  Returns
 * true when the harvest must be skipped; logs the level and outstanding input
 * either way.
 */
#define H264_HARVEST_VIFIFO_MAX	(sizeof(eos_sequence) + 512)

static bool codec_h264_harvest_blocked(struct amvdec_session *sess,
				       struct amvdec_core *core, u32 mby_mbx)
{
	u32 level = amvdec_read_dos(core, VLD_MEM_VIFIFO_LEVEL);
	int queued = atomic_read(&sess->esparser_queued_bufs);
	bool blocked = h264_harvest_guard && level > H264_HARVEST_VIFIFO_MAX;

	dev_info_ratelimited(core->dev,
			     "H.264 KI-170: harvest check at last MB (MBY_MBX=0x%04x) VIFIFO level=%u queued=%d guard=%d -> %s\n",
			     mby_mbx & 0xffff, level, queued, h264_harvest_guard,
			     blocked ? "skip (stream input remains, not the EOS wedge)" : "harvest");
	return blocked;
}

static void codec_h264_check_timer(struct timer_list *timer)
{
	struct codec_h264 *h264 = timer_container_of(h264, timer, check_timer);
	struct amvdec_session *sess = h264->sess;
	struct amvdec_core *core = sess->core;
	u32 timeout_ms = READ_ONCE(sess->decode_timeout_ms);
	/* Before start_process_time, see codec_h264_eos_queued(). */
	int eos_fed_starts = smp_load_acquire(&h264->eos_fed_starts);
	bool needs_client;
	u32 mby_mbx;

	/*
	 * KI-138: bail out on an aborted session -- do NOT touch DOS, do NOT
	 * re-arm.
	 *
	 * amvdec_abort() halts the firmware (MPSR=0) and releases the engine
	 * claim (core->cur_sess = NULL), but it cannot disarm this timer: it
	 * is called FROM this callback (the exhaustion path below), so a
	 * timer_delete_sync() there would deadlock.  The timer is therefore only
	 * disarmed later, in codec_h264_stop(), and keeps ticking every 50ms
	 * across the whole abort->teardown window.  In that window the session
	 * no longer owns the engine, so every DOS access below is wrong twice
	 * over:
	 *
	 *  - It targets a firmware that amvdec_abort() already halted, so
	 *    MBY_MBX is frozen by construction.  The watchdog reads that as a
	 *    stall and runs the error_proc_policy BIT(14) recovery ladder
	 *    (3 buffer-manager resets + the exhaustion tick = the "4 reset
	 *    attempts"), ending in a second amvdec_abort().  Those DOS writes
	 *    race the teardown's power-gating of the DOS domain; a write that
	 *    lands after the gate silently resets the SoC (no oops) -- the
	 *    KI-121/KI-135 gated-DOS-bus class.  Each abort is one ticket in
	 *    that race, which is why ~5 accumulated aborts reset the board
	 *    while a single one is survivable.
	 *
	 *  - Because the claim is already released, the NEXT session can
	 *    start and own the engine while this timer still ticks.  The
	 *    ladder's AV_SCRATCH_0=0 then resets the buffer manager of a
	 *    LIVE, unrelated decode -- the same corruption the
	 *    STATUS_NEEDS_RESUME guard below already avoids, but reached from
	 *    the abort path.
	 *
	 * The framework-level watchdog already takes exactly this escape
	 * ("Don't fire after abort (firmware already halted)",
	 * vdec_watchdog_cb() in vdec.c); the per-MB watchdog simply never got
	 * it.  Returning without re-arming is safe: codec_h264_start() does a
	 * fresh timer_setup() + mod_timer() for every new session, and
	 * codec_h264_stop()'s timer_delete_sync() is then a no-op.
	 */
	if (READ_ONCE(sess->aborted))
		return;

	/*
	 * drain_finalize halted the firmware (h264_drain_halt): MBY_MBX is
	 * frozen by construction, so no-progress is not a stall.  Keep the
	 * window fresh until a resume starts the codec over on new input.
	 * With at_end it waits for just that halt.
	 */
	if (READ_ONCE(sess->firmware_halted) || READ_ONCE(h264->at_end)) {
		h264->start_process_time = jiffies;
		h264->timeout_count = TIMEOUT_STALL_COUNT;
		goto rearm;
	}

	if (!timeout_ms || !h264->start_process_time)
		goto rearm;

	/* Check elapsed time since decode started */
	if (jiffies_to_msecs(jiffies - h264->start_process_time) < timeout_ms)
		goto rearm;

	/* Timeout window reached -- check for progress */
	mby_mbx = amvdec_read_dos(core, MBY_MBX);

	if (mby_mbx != h264->last_mby_mbx) {
		/* Progress detected, reset watchdog */
		h264->last_mby_mbx = mby_mbx;
		h264->start_process_time = jiffies;
		h264->timeout_count = TIMEOUT_STALL_COUNT;
		goto rearm;
	}

	/*
	 * Waiting for CAPTURE buffers -- a handshake wait, not a hang.
	 *
	 * Before the CAPTURE queue is streaming, the firmware has no recon
	 * buffers to decode into and legitimately parks at MBY_MBX=0.  Two
	 * states express this:
	 *   - STATUS_NEEDS_START: VIFIFO allocated, but userspace has not yet
	 *     reqbuf+streamon'd CAPTURE (initial start).
	 *   - STATUS_NEEDS_RESUME: a dynamic-resolution SOURCE_CHANGE fired;
	 *     the firmware detected a new resolution and waits for userspace to
	 *     reallocate CAPTURE at the new size and resume.  Before that
	 *     (drc_state) it waits while the old sequence is delivered.
	 * The V4L2 stateful SOURCE_CHANGE handshake is a userspace round-trip
	 * that can exceed the stall timeout -- especially when CAPTURE is backed
	 * by a Surface BufferQueue (Android CCodec / v4l2_codec2), where the
	 * producer/consumer renegotiation at the new size is not instantaneous.
	 * Firing the stall recovery here is actively harmful: the buffer-manager
	 * reset writes AV_SCRATCH_0=0, corrupting the pending resume so the
	 * firmware never restarts even once CAPTURE arrives.  The VIFIFO is
	 * typically full here (input fed ahead), so the KI-125 underrun pause
	 * below does not cover it.  Pause the watchdog until CAPTURE streams;
	 * genuine progress (checked above) still re-arms it normally.
	 */
	if (!sess->streamon_cap ||
	    READ_ONCE(h264->drc_state) != H264_DRC_NONE ||
	    READ_ONCE(sess->status) == STATUS_NEEDS_START ||
	    READ_ONCE(sess->status) == STATUS_NEEDS_RESUME) {
		h264->start_process_time = jiffies;
		h264->timeout_count = TIMEOUT_STALL_COUNT;
		goto rearm;
	}

	/*
	 * Finished pictures wait for the client, in the CAPTURE queue or for a
	 * buffer.  The firmware then stops for want of a free buffer, for as
	 * long as the client takes.  A firmware that is really stuck is caught
	 * one timeout after the client has collected the last of them.
	 */
	if (!amvdec_cap_collected(sess) ||
	    !list_empty(&sess->pending_frames)) {
		h264->start_process_time = jiffies;
		h264->timeout_count = TIMEOUT_STALL_COUNT;
		goto rearm;
	}

	/*
	 * Stall diagnostic: log the CAPTURE buffer-supply state so a
	 * firmware-waiting-for-a-buffer deadlock (SCRATCH_7/8 both 0 = the
	 * firmware consumed all its recon buffers and is waiting for the
	 * driver to recycle one, while userspace has none queued back) is
	 * distinguishable from a genuine mid-frame firmware hang.
	 */
	needs_client = codec_h264_needs_client_buf(sess, core, mby_mbx);
	if (!needs_client) {
		u32 pc1 = amvdec_read_dos(core, MPC_E);
		u32 pc2 = amvdec_read_dos(core, MPC_E);
		u32 pc3 = amvdec_read_dos(core, MPC_E);

		dev_warn_ratelimited(core->dev,
			"H.264 stall diag: MBY_MBX=0x%08x MPC_E=%04x/%04x/%04x MINT_VEC_BASE=0x%08x MCPU_INTR_MSK=0x%08x dst_ready=%d num_dst=%u canvas_num=%u SCRATCH7=0x%x SCRATCH8=0x%x SCRATCH0=0x%x SCRATCH_F=0x%x streamon_cap=%d status=%d\n",
			mby_mbx, pc1, pc2, pc3,
			amvdec_read_dos(core, MINT_VEC_BASE),
			amvdec_read_dos(core, MCPU_INTR_MSK),
			v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx),
			sess->num_dst_bufs, sess->canvas_num,
			amvdec_read_dos(core, AV_SCRATCH_7),
			amvdec_read_dos(core, AV_SCRATCH_8),
			amvdec_read_dos(core, AV_SCRATCH_0),
			amvdec_read_dos(core, AV_SCRATCH_F),
			sess->streamon_cap, READ_ONCE(sess->status));

		/*
		 * C-core state.  When MPC_E sits in the 0x060d-0x0614 window the
		 * M-core is spinning `while (MSFTINT0 & 1)` -- and MSFTINT0 is the
		 * M-core's soft interrupt TO THE C-CORE (it asserts CCPU_INTR_REQ
		 * bit 5).  The release therefore comes from the C-core, so the
		 * M-core registers above cannot explain that wait; these can:
		 *
		 *   CPC_E ~0xc05/0xc06 -> the C-core is idling at its self-loop and
		 *                         never vectored (delivery/global-IE gap);
		 *   CPC_E ~0xc2a/0xc32 -> it DID vector and the wall is downstream;
		 *   CCPU_INTR_REQ bit5  -> whether the doorbell even landed;
		 *   CINT_VEC_BASE       -> expect 0x61 (table at word 0xc20).
		 *
		 * Read here rather than via the diag bench because the whole
		 * stall-to-abort window is ~100 ms -- a userspace peek arrives after
		 * the engine has already powered down (peek returns -ENODEV).
		 */
		dev_warn_ratelimited(core->dev,
			"H.264 stall diag (C-core): CPC_E=0x%08x CPC_P=0x%08x CCPU_INTR_REQ=0x%08x CCPU_INTR_MSK=0x%08x CINT_VEC_BASE=0x%08x CPSR=0x%08x\n",
			amvdec_read_dos(core, CPC_E),
			amvdec_read_dos(core, CPC_P),
			amvdec_read_dos(core, CCPU_INTR_REQ),
			amvdec_read_dos(core, CCPU_INTR_MSK),
			amvdec_read_dos(core, CINT_VEC_BASE),
			amvdec_read_dos(core, CPSR));
	}

	/*
	 * Recovery for the firmware completion-signal race (KI-091).
	 *
	 * If MBY_MBX is at the last macroblock and AV_SCRATCH_0 is still 0,
	 * the firmware finished decoding the picture but never raised
	 * CMD_FRAMES_READY (stale pending-output counter; see
	 * codec_h264_harvest_held_frame()).  This wedges only at the EOS
	 * drain boundary -- mid-stream the firmware signals normally, so we
	 * fire only while draining (sess->should_stop), where the held frame
	 * is unambiguously the last display frame.
	 *
	 * Firmware Workaround Policy: the defect is in the firmware ucode (we
	 * cannot rebuild the BSP binary), so the driver harvests the
	 * already-decoded buffer the firmware refuses to emit, via the recon
	 * canvas register, and delivers it on the firmware's behalf.  This is
	 * the correct layer here -- the previous no-op (writing AV_SCRATCH_0=0,
	 * which is already 0) neither kicked the firmware nor delivered the
	 * frame, so userspace saw 29/30.  We do NOT spin-wait the AMRISC emit
	 * loop (the rejected ext-fw patch): that converts a dropped frame into
	 * a hung firmware when the counter stays stale.
	 *
	 * One-shot per stall (held_frame_harvested): the 50ms timer fires
	 * ~100 times across the firmware's wedge, but the held frame is
	 * delivered exactly once; amvdec_dst_buf_done_idx() decrements
	 * esparser_queued_bufs and wakes esparser_queue_done_wq, letting
	 * vdec_drain_work() complete immediately instead of timing out at 5s.
	 *
	 * Not before the EOS sequence of this drain is fed: until then the
	 * firmware holds the whole reorder tail, not one picture, and the EOS
	 * makes it emit all of it.  A harvest in that gap hands out the last
	 * decoded buffer under the timestamp of the next picture due, and one
	 * picture too many in all.
	 */
	if (READ_ONCE(sess->should_stop) &&
	    eos_fed_starts == atomic_read(&sess->start_cmds) &&
	    !h264->held_frame_harvested &&
	    codec_h264_frame_done_no_signal(h264, core, mby_mbx) &&
	    !codec_h264_harvest_blocked(sess, core, mby_mbx)) {
		int fw_idx;

		/*
		 * A withheld picture still owns a timestamp after the last one
		 * delivered.  With none left the firmware emitted every picture
		 * and only parked at the last MB (GXL A17: 30 of a 30-frame
		 * clip): a harvest would hand out a duplicate stamped with a
		 * stale record -- the codec-config buffer's bitstream 0, which
		 * v4l2_codec2 rejects as an abandoned Work (error 14), so the
		 * client never sees EOS.  Nothing to deliver; hold for the
		 * drain exactly as after a harvest (KI-152 below).
		 */
		if (amvdec_drop_stale_ts(sess) == 0) {
			h264->held_frame_harvested = true;
			dev_info(core->dev,
				 "H.264 KI-091: parked at last MB (MBY_MBX=0x%04x) with no picture outstanding; nothing to harvest\n",
				 mby_mbx & 0xffff);
			goto rearm;
		}

		fw_idx = codec_h264_harvest_held_frame(h264, core, sess);
		if (fw_idx >= 0) {
			h264->held_frame_harvested = true;
			dev_warn(core->dev,
				 "H.264 KI-091: firmware withheld last frame (MBY_MBX=0x%04x at last MB %ux%u); harvesting recon buffer fw_idx=%d vb2=%u and delivering on firmware's behalf\n",
				 mby_mbx & 0xffff, h264->mb_width,
				 h264->mb_height, fw_idx,
				 sess->fw_idx_to_vb2_idx[fw_idx]);
			/*
			 * offset = -1: no bitstream offset is available for a
			 * frame the firmware never signaled, so deliver via the
			 * FIFO-fallback PTS path (amvdec_dst_buf_done) rather
			 * than an offset match.
			 */
			amvdec_dst_buf_done_idx(sess, fw_idx, -1,
						V4L2_FIELD_NONE);
			goto rearm;
		}
		/*
		 * Recon canvas not resolvable -- fall through to the legacy
		 * stall path rather than guess a buffer index (delivering the
		 * wrong frame would be silent corruption).
		 */
		dev_warn_ratelimited(core->dev,
				     "H.264 KI-091: completion race at last MB but recon canvas (REC_CANVAS_ADDR=0x%08x) does not map to a known buffer; not harvesting\n",
				     amvdec_read_dos(core, REC_CANVAS_ADDR));
	}

	/*
	 * KI-152: the held frame was already harvested and delivered above,
	 * and the firmware is still parked at that same last macroblock with
	 * no completion signal.  That is the KI-091 wedge persisting, not a
	 * decode hang: the drain (vdec_drain_work() and its drain_finalize
	 * step) owns the rest of the session.  Running the reset ladder here
	 * ends in amvdec_abort(), whose vb2_queue_error() makes userspace's
	 * next CAPTURE QBUF fail with -EIO before it has dequeued the tail
	 * frames already delivered -- measured on GXL under Android: 27 of 30
	 * delivered to the client while the driver counted delivered=30.
	 * Re-arm and wait for the drain instead.
	 */
	if (h264_drain_hold && READ_ONCE(sess->should_stop) &&
	    h264->held_frame_harvested &&
	    codec_h264_frame_done_no_signal(h264, core, mby_mbx)) {
		dev_dbg_ratelimited(core->dev,
				    "H.264 KI-152: still parked at harvested last MB (MBY_MBX=0x%04x) during drain -- holding, not aborting\n",
				    mby_mbx & 0xffff);
		h264->timeout_count = TIMEOUT_STALL_COUNT;
		h264->start_process_time = jiffies;
		goto rearm;
	}

	/*
	 * The client holds the buffer that the firmware waits for.  In a drain
	 * too, only the client ends this: it returns a buffer, stops a queue or
	 * closes the file.  codec_h264_stop() then deletes this timer.
	 */
	if (needs_client) {
		h264->timeout_count = TIMEOUT_STALL_COUNT;
		h264->start_process_time = jiffies;
		goto rearm;
	}

	/*
	 * KI-125: pause (do NOT abort) on a VIFIFO source underrun.
	 *
	 * The VDEC_1 H.264 firmware busy-waits (it raises no BUFEMPTY status,
	 * unlike HEVC) until the VLD input FIFO refills above ~256 bytes, then
	 * auto-resumes.  When the watchdog sees no MB progress AND the VIFIFO is
	 * below that mark AND we are not draining, the firmware is source
	 * starved -- the userspace feeder (e.g. the libva-v4l2-m2m shim) has not
	 * queued input fast enough (measured: ready_src=0 at the wedge).  This is
	 * the KI-115 source-supply pacing class; HEVC fixed it with
	 * pause-on-underrun.  For H.264 the firmware pauses itself, so the driver
	 * only has to NOT mistake the pause for a hang: keep re-arming the
	 * watchdog so the firmware resumes the moment the esparser refills the
	 * VIFIFO above threshold.  The abort escapes remain intact:
	 *   - VIFIFO >= threshold but MBY_MBX stuck -> a real hang -> abort below.
	 *   - should_stop (EOS) -> the held-frame harvest/drain above owns it.
	 * A genuinely dead non-EOS source stays paused harmlessly (the H.264
	 * busy-wait does not hammer the bus, unlike the HEVC cold-bus wedge)
	 * until userspace streamoffs; no SoC wedge results.
	 */
	if (!READ_ONCE(sess->should_stop) &&
	    amvdec_read_dos(core, VLD_MEM_VIFIFO_LEVEL) < H264_VIFIFO_UNDERRUN) {
		dev_warn_ratelimited(core->dev,
			"H.264 KI-125: VIFIFO source underrun (level=%u, MBY_MBX=0x%04x) -- pausing watchdog until the esparser re-feeds (not aborting)\n",
			amvdec_read_dos(core, VLD_MEM_VIFIFO_LEVEL),
			mby_mbx & 0xffff);
		h264->timeout_count = TIMEOUT_STALL_COUNT;
		h264->start_process_time = jiffies;
		goto rearm;
	}

	/* No progress -- decrement stall counter */
	if (h264->timeout_count > 0)
		h264->timeout_count--;

	if (h264->timeout_count == 0) {
		vdec_dbg_capture_stall(core, mby_mbx);
		dev_err(core->dev,
			"H.264 decode stall: MBY_MBX=0x%08x stuck for %ums, aborting\n",
			mby_mbx, timeout_ms);
		/*
		 * error_proc_policy bit 14 (reset_on_timeout):
		 *   1 = trigger buffer manager reset on stall (BSP behaviour)
		 *   0 = abort session (current default)
		 * Reset path: clear AV_SCRATCH_0 to let firmware re-init.
		 */
		if (sess->error_proc_policy & BIT(14)) {
			if (++h264->stall_recovery_count <= H264_STALL_RECOVERY_MAX) {
				dev_warn(core->dev,
					 "H.264 decode stall: resetting buffer manager (attempt %u/%u)\n",
					 h264->stall_recovery_count, H264_STALL_RECOVERY_MAX);
				amvdec_write_dos(core, AV_SCRATCH_0, 0);
				h264->timeout_count = TIMEOUT_STALL_COUNT;
				goto rearm;
			}
			dev_warn(core->dev,
				 "H.264 decode stall: %u reset attempts exhausted, aborting\n",
				 h264->stall_recovery_count);
		}
		amvdec_abort(sess);
		return; /* don't rearm */
	}

rearm:
	mod_timer(&h264->check_timer, jiffies + CHECK_INTERVAL);
}

static int codec_h264_can_recycle(struct amvdec_core *core)
{
	return !amvdec_read_dos(core, AV_SCRATCH_7) ||
	       !amvdec_read_dos(core, AV_SCRATCH_8);
}

/* The firmware may use slot @fw_idx again. */
static void codec_h264_free_slot(struct amvdec_core *core, u32 fw_idx)
{
	/* AV_SCRATCH_8 serves the same purpose as AV_SCRATCH_7. */
	if (!amvdec_read_dos(core, AV_SCRATCH_7))
		amvdec_write_dos(core, AV_SCRATCH_7, fw_idx + 1);
	else
		amvdec_write_dos(core, AV_SCRATCH_8, fw_idx + 1);
}

static void codec_h264_recycle(struct amvdec_core *core, u32 buf_idx)
{
	struct amvdec_session *sess = core->cur_sess;
	int fw_idx = amvdec_fw_buf_idx(core, buf_idx);

	/*
	 * @buf_idx is the V4L2 CAPTURE buffer index; the firmware recycles a
	 * buffer by its ANC/DPB slot, which is what it reports in
	 * CMD_FRAMES_READY (BUF_IDX_MASK) and what amvdec_dst_buf_done_idx()
	 * reverse-maps via sess->fw_idx_to_vb2_idx[].
	 *
	 * The two are equal only while the client queues in index order. The
	 * Android V4L2Decoder does not: the V4L2 index would free the WRONG DPB
	 * slot there and starve the decode.
	 *
	 * A buffer without a slot is not one of the firmware's: a late QBUF
	 * beyond its DPB, or one given back while the slots are bound.
	 */
	if (sess && sess->want_spares &&
	    !amvdec_slot_returned(sess, buf_idx, fw_idx))
		return;
	if (fw_idx < 0)
		return;

	codec_h264_free_slot(core, fw_idx);
}

/* BSP vmh264.c:1325 -- compressed body buffer size for H264_MMU mode */
static int compute_losless_comp_body_size(int width, int height)
{
	return 3264 * ((width + 63) >> 6) * ((height + 31) >> 5);
}

/* BSP vmh264.c:1346 -- MMU header table size for H264_MMU mode */
static int compute_losless_comp_header_size(int width, int height)
{
	return 128 * ((width + 63) >> 6) * ((height + 63) >> 6);
}

/*
 * codec_h264_hevc_sao_init - Initialize HEVC SAO/IPP/DBLK registers.
 *
 * BSP reference: vmh264.c hevc_mcr_sao_global_hw_init() lines 1660-1801.
 * Phase 1: register init only.  Does NOT set MDEC_PIC_DC_MUX_CTRL bit 31
 * (decode stays on standard canvas path).
 *
 * Called from codec_h264_src_change() after frame dimensions are known.
 */
static void codec_h264_hevc_sao_init(struct amvdec_session *sess,
				     u32 width, u32 height)
{
	struct amvdec_core *core = sess->core;
	u32 data32;
	/* Width rounded to 64-pixel boundary, in 16-pixel LCU units */
	u32 lcu_x_num = ((width + 63) >> 6) << 2;
	u32 lcu_y_num = (height + 15) >> 4;
	u32 mc_buffer_size_u_v = lcu_x_num * lcu_y_num * 16 * 16 / 2;
	u32 mc_buffer_size_u_v_h = (mc_buffer_size_u_v + 0xffff) >> 16;
	int body_size = compute_losless_comp_body_size(width, height);
	int header_size = compute_losless_comp_header_size(width, height);

	/* IPP software reset */
	amvdec_write_dos(core, HEVCD_IPP_TOP_CNTL, 0x1);
	amvdec_write_dos(core, HEVCD_IPP_TOP_CNTL, 0x0);

	/* LCU size = 16 (H.264 macroblocks) */
	amvdec_write_dos(core, HEVCD_IPP_TOP_LCUCONFIG, 16);

	/* Frame dimensions */
	amvdec_write_dos(core, HEVCD_IPP_TOP_FRMCONFIG,
			 (height & 0xffff) << 16 | (width & 0xffff));

	/* 8-bit luma + chroma */
	amvdec_write_dos(core, HEVCD_IPP_BITDEPTH_CONFIG, 0x0);

	/* Lossy decompress path */
	amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL1, BIT(4));
	amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL2, 0x0);

	/* AXIIF canvas_mode = 0 (linear, MMU path) */
	data32 = amvdec_read_dos(core, HEVCD_IPP_AXIIF_CONFIG);
	data32 &= ~0x30;
	amvdec_write_dos(core, HEVCD_IPP_AXIIF_CONFIG, data32);

	/* MCR cache thresholds */
	amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL3,
			 (0x80 << 20) | (0x80 << 10) | 0xff);

	/* Enable MCR + MCRCC */
	amvdec_write_dos(core, HEVCD_MPP_VDEC_MCR_CTL, 0x1 | (0x1 << 4));

	/*
	 * Phase 1: do NOT set MDEC_PIC_DC_MUX_CTRL bit 31.
	 * BSP writes: READ | (1 << 31) to route MDEC through HEVC MCR.
	 * Intentionally skipped -- decode stays on standard canvas path.
	 */

	/* IPP enable */
	amvdec_write_dos(core, HEVCD_IPP_TOP_CNTL, BIT(1));

	/* G12A+ deblock pipeline: CTU=16, frame dimensions */
	amvdec_write_dos(core, HEVC_DBLK_CFG1, 0x2);
	amvdec_write_dos(core, HEVC_DBLK_CFG2,
			 ((height & 0xffff) << 16) | (width & 0xffff));
	amvdec_write_dos(core, HEVC_DBLK_CFGB, 0x40405703);

	/* SAO LCU size log2 = 4 */
	data32 = amvdec_read_dos(core, HEVC_SAO_CTRL0);
	data32 &= ~0xf;
	data32 |= 0x4;
	amvdec_write_dos(core, HEVC_SAO_CTRL0, data32);

	/* SAO picture/tile size */
	amvdec_write_dos(core, HEVC_SAO_PIC_SIZE,
			 (height & 0xffff) << 16 | (width & 0xffff));
	amvdec_write_dos(core, HEVC_SAO_PIC_SIZE_LCU,
			 (lcu_x_num - 1) | ((lcu_y_num - 1) << 16));
	amvdec_write_dos(core, HEVC_SAO_TILE_SIZE_LCU,
			 lcu_x_num | (lcu_y_num << 16));

	/* SAO Y/C buffer length */
	amvdec_write_dos(core, HEVC_SAO_Y_LENGTH,
			 (mc_buffer_size_u_v_h << 16) << 1);
	amvdec_write_dos(core, HEVC_SAO_C_LENGTH,
			 mc_buffer_size_u_v_h << 16);

	/* SAO_CTRL1: endian + canvas_mode for MMU */
	data32 = amvdec_read_dos(core, HEVC_SAO_CTRL1);
	data32 &= ~0x3ff0;
	data32 |= 0xff0; /* big-endian per 64-bit */
	amvdec_write_dos(core, HEVC_SAO_CTRL1, data32);

	/* SAO_CTRL5: DW 1/4 scale + 8-bit SMEM */
	data32 = amvdec_read_dos(core, HEVC_SAO_CTRL5);
	data32 &= ~(0xff << 16);
	data32 |= (0xff << 16);
	data32 |= BIT(9);  /* 8-bit smem mode */
	amvdec_write_dos(core, HEVC_SAO_CTRL5, data32);

	/* CM body/header length */
	amvdec_write_dos(core, HEVC_CM_BODY_LENGTH, body_size);
	amvdec_write_dos(core, HEVC_CM_HEADER_OFFSET, 0);
	amvdec_write_dos(core, HEVC_CM_HEADER_LENGTH, header_size);

	/* SAO_CTRL9: compress mode */
	data32 = amvdec_read_dos(core, HEVC_SAO_CTRL9);
	data32 |= BIT(1);
	amvdec_write_dos(core, HEVC_SAO_CTRL9, data32);

	/* SAO_CTRL5: compress path enable */
	data32 = amvdec_read_dos(core, HEVC_SAO_CTRL5);
	data32 |= BIT(10);
	amvdec_write_dos(core, HEVC_SAO_CTRL5, data32);

	/* SAO_CTRL9: additional compress control */
	data32 = amvdec_read_dos(core, HEVC_SAO_CTRL9);
	data32 |= BIT(7);
	amvdec_write_dos(core, HEVC_SAO_CTRL9, data32);

	dev_dbg(core->dev,
		"H.264 MMU: SAO init %ux%u lcu=%ux%u body=%d hdr=%d\n",
		width, height, lcu_x_num, lcu_y_num, body_size, header_size);
}

static int codec_h264_start(struct amvdec_session *sess)
{
	u32 workspace_offset;
	struct amvdec_core *core = sess->core;
	struct codec_h264 *h264 = sess->priv;

	/* Allocate some memory for the H.264 decoder's state */
	h264->workspace_vaddr =
		dma_alloc_coherent(core->dev, SIZE_WORKSPACE,
				   &h264->workspace_paddr, GFP_KERNEL);
	if (!h264->workspace_vaddr)
		return -ENOMEM;

	/* Allocate some memory for the H.264 SEI dump */
	h264->sei_vaddr = dma_alloc_coherent(core->dev, SIZE_SEI,
					     &h264->sei_paddr, GFP_KERNEL);
	if (!h264->sei_vaddr)
		return -ENOMEM;

	/*
	 * H.264 MMU Phase 1: power on the HEVC SAO pipeline BEFORE any
	 * VDEC_1 register writes.  On SM1, vdec_hevc_power_on() triggers
	 * a combined-power-domain VDEC_1 reset (DOS_SW_RESET0=0xfffffffc)
	 * that clears all AV_SCRATCH registers.  This must happen before
	 * we program those registers below.
	 *
	 * SAO register init happens later in codec_h264_src_change() when
	 * frame dimensions are known.
	 */
	if (h264_mmu_enable &&
	    core->platform->revision >= VDEC_REVISION_G12A) {
		int ret;

		/*
		 * N102: hw_lock.  This is the third writer of the shared HEVC
		 * domain's hardware state (the other two are vdec_hevc_power_get/
		 * _put and vdec_1_poweron/_poweroff, both of which hold it), and
		 * until now it was the only one that took no lock at all.  The
		 * debugfs readers decide "may I MMIO the HEVC block?" from
		 * core->hevc_domain_on and hold hw_lock across that decision AND
		 * their reads (N97); that only closes the window if EVERY writer
		 * of the fact is under the same lock.  Safe to take here: this
		 * runs from codec_ops->start(), which vdec_1_start() calls after
		 * vdec_1_power_get() has already released hw_lock, so there is no
		 * nesting.
		 */
		mutex_lock(&core->hw_lock);
		/*
		 * N118, second half.  d7a620c8637fe put this refusal in
		 * vdec_1_power_get(), vdec_hevc_power_get() and
		 * hcodec_power_get() and called the set of hw_lock-held
		 * power-on writers closed.  It is not: this call site is a
		 * fourth one, and it reaches vdec_hevc_power_on() directly
		 * rather than through vdec_hevc_power_get(), so it inherits
		 * none of that refusal.
		 *
		 * The window is the one N118 documents, on the decode side.
		 * vdec_start_streaming() now makes its own core->unbound test
		 * (N123), but that is an entry test and therefore a TOCTOU --
		 * it narrows this window, it does not close it, and the
		 * unlocked interval it leaves is the whole body of the start
		 * path.  sess->status is still STATUS_STOPPED until after
		 * vdec_poweron() returns (vdec.c), so vdec_quiesce_session()
		 * takes its no-op branch for a session that is mid-start and
		 * does NOT serialise against it -- vdec_start_streaming() does
		 * not hold sess->lock.  So vdec_1_power_get() can pass while
		 * the device is live, vdec_remove() can then set unbound,
		 * no-op through the quiesce and drop the rails under this very
		 * lock, and this power-on runs afterwards on a dead DOS block
		 * (Oops 96000047, the N107 signature).
		 */
		if (READ_ONCE(core->unbound)) {
			mutex_unlock(&core->hw_lock);
			return -ENODEV;
		}
		ret = vdec_hevc_power_on(core);
		mutex_unlock(&core->hw_lock);

		if (ret) {
			dev_err(core->dev,
				"H.264 MMU: HEVC power-on failed (%d)\n", ret);
			return ret;
		}
		h264->hevc_powered = true;
	}

	amvdec_write_dos_bits(core, POWER_CTL_VLD,
			      POWER_CTL_VLD_MEM_GATE |
			      POWER_CTL_VLD_PSCALE_CLK);

	/*
	 * Clear parameter registers that may contain stale values from the
	 * engine-level scratch canvas fill (AV_SCRATCH_0..L are pre-filled
	 * with canvas IDs to prevent framebuffer corruption).
	 */
	amvdec_write_dos(core, AV_SCRATCH_0, 0);
	amvdec_write_dos(core, AV_SCRATCH_7, 0);
	amvdec_write_dos(core, AV_SCRATCH_8, 0);
	amvdec_write_dos(core, AV_SCRATCH_D, 0);
	amvdec_write_dos(core, AV_SCRATCH_F, 0);
	amvdec_write_dos(core, AV_SCRATCH_J, 0);

	workspace_offset = h264->workspace_paddr - WORKSPACE_BUF_OFFSET;
	amvdec_write_dos(core, AV_SCRATCH_1, workspace_offset);
	amvdec_write_dos(core, AV_SCRATCH_G, h264->ext_fw_paddr);
	amvdec_write_dos(core, AV_SCRATCH_I, h264->sei_paddr -
					     workspace_offset);

	/* Read I-only from module parameter (global) or V4L2 control (per-session).
	 * Module parameter takes priority when non-zero.
	 * BSP vmh264.c: i_only_flag module_param overrides hw->i_only.
	 */
	if (i_only_flag)
		h264->i_only = true;
	else if (sess->ctrl_i_only)
		h264->i_only = v4l2_ctrl_g_ctrl(sess->ctrl_i_only);

	/*
	 * Enable error-recovery (skip to IDR on error) + IP-only flag.  Nothing
	 * is reordered when only I pictures are fed, or when the client asked
	 * for no delay.
	 */
	amvdec_write_dos(core, AV_SCRATCH_F,
			 ERR_RECOVERY_MODE | ERR_RECOVERY_IP_ONLY |
			 (h264->i_only || h264->no_reorder ?
			  NO_REORDER_FW_MODE : 0));

	/* Fast output DPB mode bitmask (BSP vmh264.c fast_output_enable).
	 * Written to AV_SCRATCH_K; 0 = normal DPB reorder.
	 * Value set via V4L2_CID_MESON_VDEC_FAST_OUTPUT control.
	 */
	amvdec_write_dos(core, AV_SCRATCH_K, sess->fast_output_enable);

	amvdec_write_dos(core, MDEC_PIC_DC_THRESH, MDEC_PIC_DC_THRESH_DEFAULT);

	/*
	 * BSP reset pulse for MDEC_PIC_DC_CTRL upper bits [30:24].
	 * Sets 0xBF then immediately clears, resetting the DC
	 * control logic.
	 */
	amvdec_write_dos_bits(core, MDEC_PIC_DC_CTRL, MDEC_PIC_DC_CTRL_RESET_MASK);
	amvdec_clear_dos_bits(core, MDEC_PIC_DC_CTRL, MDEC_PIC_DC_CTRL_RESET_MASK);

	amvdec_write_dos(core, IQIDCT_CONTROL, IQIDCT_CONTROL_INIT);

	/*
	 * SM1 needs one more bit in DBLK_CTRL1, or lines 12-15 of a macroblock
	 * row are wrong where the slice header turns the deblocking filter off
	 * (disable_deblocking_filter_idc 1, or 2 at a slice border).  The
	 * vendor's SM1 firmware sets it; g12a_h264.bin, which we load on SM1,
	 * does not, but it changes the register by read-modify-write, so the
	 * bit written here stays.
	 */
	if (core->platform->revision == VDEC_REVISION_SM1)
		amvdec_write_dos_bits(core, DBLK_CTRL1, DBLK_CTRL1_SM1);

	/*
	 * On GXLX (S805X), U-Boot sets DOS_SCRATCH_31 bit 3 to cap H.264
	 * decode at ~1080p via a firmware resolution check at gxl_h264.bin
	 * offset 0x1079: if bit 3 set, firmware enforces
	 * (mb_width-1)+(mb_height-1) <= 188, producing CMD_BAD_WIDTH for
	 * any frame where mb_width+mb_height > 190.
	 *
	 * Do NOT clear this cap: the firmware hangs at MBY_MBX=0 for any
	 * resolution above 1080p regardless of DOS_SCRATCH_31.  The cap
	 * is protective -- it causes a clean CMD_BAD_WIDTH rejection
	 * instead of a firmware deadlock.  Tested 2026-04-05 on S805X:
	 * 1920x1200 and 2560x1440 both produce infinite MBY_MBX=0 stall
	 * when the cap is cleared.
	 */

	/*
	 * On G12A+, clear MMC_CTRL1 bit 3 for non-compressed memory mode.
	 */
	if (core->platform->revision >= VDEC_REVISION_G12A)
		amvdec_clear_dos_bits(core, VDEC_ASSIST_MMC_CTRL1, BIT(3));

	/* Start decode stall watchdog (BSP vmh264.c:12304) */
	h264->sess = sess;
	h264->stall_recovery_count = 0;
	h264->eos_fed_starts = -1;
	timer_setup(&h264->check_timer, codec_h264_check_timer, 0);
	codec_h264_start_watchdog(h264);
	mod_timer(&h264->check_timer, jiffies + CHECK_INTERVAL);

	return 0;
}

static int codec_h264_stop(struct amvdec_session *sess)
{
	struct codec_h264 *h264 = sess->priv;
	struct amvdec_core *core = sess->core;

	/* Stop decode stall watchdog before freeing resources */
	timer_delete_sync(&h264->check_timer);

	/*
	 * vdec_engine_off() has masked the mailbox interrupt.  Wait for a
	 * handler that was already running: it may queue drc_work.
	 */
	synchronize_irq(core->irq);
	cancel_delayed_work_sync(&h264->drc_work);

	if (h264->ext_fw_vaddr) {
		dma_free_coherent(core->dev, SIZE_EXT_FW,
				  h264->ext_fw_vaddr, h264->ext_fw_paddr);
		h264->ext_fw_vaddr = NULL;
	}

	if (h264->workspace_vaddr) {
		dma_free_coherent(core->dev, SIZE_WORKSPACE,
				  h264->workspace_vaddr, h264->workspace_paddr);
		h264->workspace_vaddr = NULL;
	}

	if (h264->ref_vaddr) {
		dma_free_coherent(core->dev, h264->ref_size,
				  h264->ref_vaddr, h264->ref_paddr);
		h264->ref_vaddr = NULL;
	}

	if (h264->sei_vaddr) {
		dma_free_coherent(core->dev, SIZE_SEI,
				  h264->sei_vaddr, h264->sei_paddr);
		h264->sei_vaddr = NULL;
	}

	if (h264->hevc_powered) {
		/* N102: same lock, same reason as the power-on in
		 * codec_h264_start().  Called from __vdec_1_stop()'s
		 * codec_ops->stop(), which does not hold hw_lock. */
		mutex_lock(&core->hw_lock);
		vdec_hevc_power_off(core);
		mutex_unlock(&core->hw_lock);
		h264->hevc_powered = false;
	}

	return 0;
}

static bool codec_h264_same_size(struct amvdec_session *sess, u32 width,
				 u32 height, u32 coded_width, u32 coded_height)
{
	return sess->width == width && sess->height == height &&
	       amvdec_buf_width(sess) == ALIGN(coded_width, 64) &&
	       amvdec_buf_height(sess) == ALIGN(coded_height, 32);
}

/*
 * An SPS of the same size, in the middle of a stream: are enough CAPTURE
 * buffers queued?  The firmware gets the queued ones as its slots and no more
 * until the next SPS, and it stalls with no more than max_refs.  Pictures come
 * in a burst, so the client may hold nearly all buffers now.  They come back
 * one by one as it shows them.  If none did for a while it keeps them, and
 * amvdec_add_spares() stands in; that costs a copy of each picture.
 */
static bool codec_h264_bufs_back(struct amvdec_session *sess)
{
	struct codec_h264 *h264 = sess->priv;
	u32 total = vb2_get_num_buffers(v4l2_m2m_get_dst_vq(sess->m2m_ctx));
	u32 queued = v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx);

	/* as codec_h264_resume() sees it: spares in any case, or none needed */
	if (total < h264->drc_dpb_size)
		return queued;
	if (queued >= total || queued > h264->max_refs + total - queued)
		return true;

	if (queued != h264->drc_queued) {
		h264->drc_queued = queued;
		h264->drc_queued_since = jiffies;
	}

	return queued && time_after(jiffies, h264->drc_queued_since +
					     H264_BUFS_BACK_TIMEOUT);
}

/*
 * One step of a mid-stream size change: from the SRC_CHANGE command and then,
 * while the client holds every CAPTURE buffer it needs, from drc_work.
 *
 * The firmware's own order (gxl_h264.bin and g12a_h264.bin PC 0x1332-0x13a8,
 * the BSP's vh264_isr()): it outputs its whole DPB with FRAMES_READY, waits
 * for command 3 to be acknowledged, writes the new sequence's parameters and
 * polls AV_SCRATCH_0 after command 1.  So every old picture has been reported
 * when we get here, and the firmware stays put until codec_h264_resume().
 * Some of them may still wait for a buffer in pending_frames.
 *
 * FLUSH delivers those while sess->width/height still describe them, waits
 * until the client has dequeued them, then raises SOURCE_CHANGE: libavcodec
 * stops CAPTURE when it sees the event, and what it has not dequeued by then
 * is lost.  LAST returns the empty buffer that ends the old
 * sequence: a client that follows the dynamic-resolution-change sequence
 * (dev-decoder.rst) re-initialises CAPTURE only after it.  It is owed only
 * when frames of the old sequence were delivered on a streaming queue.
 *
 * An SPS of the same size comes here too. Then there is neither event nor LAST:
 * the decode resumes once the pictures are delivered and buffers are back.
 */
static void codec_h264_drc_step(struct amvdec_session *sess)
{
	struct codec_h264 *h264 = sess->priv;

	mutex_lock(&h264->drc_lock);

	if (h264->drc_state == H264_DRC_FLUSH) {
		if (READ_ONCE(sess->aborted)) {
			WRITE_ONCE(h264->drc_state, H264_DRC_NONE);
			goto unlock;
		}
		if (!amvdec_flush_pending_frames(sess) ||
		    !amvdec_cap_collected(sess))
			goto retry;
		if (codec_h264_same_size(sess, h264->drc_width,
					 h264->drc_height,
					 h264->drc_coded_width,
					 h264->drc_coded_height)) {
			if (!codec_h264_bufs_back(sess))
				goto retry;
			/* the client may hold buffers, as after a seek */
			sess->want_spares = true;
		}

		/* dst_buf_done() counts the frames since the last LAST */
		WRITE_ONCE(h264->drc_state, sess->sequence_cap ?
					    H264_DRC_LAST : H264_DRC_NONE);
		amvdec_src_change_cropped(sess, h264->drc_width,
					  h264->drc_height,
					  h264->drc_coded_width,
					  h264->drc_coded_height,
					  h264->drc_dpb_size);
	}

	if (h264->drc_state != H264_DRC_LAST)
		goto unlock;

	if (!amvdec_change_last(sess))
		goto retry;
	WRITE_ONCE(h264->drc_state, H264_DRC_NONE);
	goto unlock;

retry:
	/* No IRQ comes meanwhile: this is the client's time, not a stall. */
	sess->last_irq_jiffies = get_jiffies_64();
	schedule_delayed_work(&h264->drc_work, msecs_to_jiffies(10));
unlock:
	mutex_unlock(&h264->drc_lock);
}

static void codec_h264_drc_work(struct work_struct *work)
{
	struct codec_h264 *h264 =
		container_of(work, struct codec_h264, drc_work.work);

	codec_h264_drc_step(h264->sess);
}

/* The client stops CAPTURE, maybe before the old sequence was delivered. */
static void codec_h264_capture_stop(struct amvdec_session *sess)
{
	struct codec_h264 *h264 = sess->priv;
	bool src_change;

	if (!h264)
		return;

	cancel_delayed_work_sync(&h264->drc_work);

	mutex_lock(&h264->drc_lock);
	/* It gave up the frames still waiting; the event is still owed. */
	src_change = h264->drc_state == H264_DRC_FLUSH &&
		     !READ_ONCE(sess->aborted);
	WRITE_ONCE(h264->drc_state, H264_DRC_NONE);
	if (src_change)
		amvdec_src_change_cropped(sess, h264->drc_width,
					  h264->drc_height,
					  h264->drc_coded_width,
					  h264->drc_coded_height,
					  h264->drc_dpb_size);
	mutex_unlock(&h264->drc_lock);
}

/*
 * NO_REORDER_FW_MODE as the firmware has it is made for streams of progressive
 * I and P pictures.  Three edits make it fit for any stream.  The same code is
 * in the firmware for GXBB, GXL, GXM and G12A, at 0x1969, 0x1a14 and 0x1b53 in
 * the last three; only the target of the calls (FW_ANY) differs.
 */
#define FW_ANY	0xffffffff	/* find: any word.  edit: leave it. */

/*
 * The firmware never hands out a picture that is displayed before the first one
 * it handed out, until one that is displayed after it has come.  In display
 * order there is none, but in decode order these are the pictures after the
 * first I picture that are displayed before it, as after a seek in a stream
 * with open GOPs.  Skip that test, as the firmware does for the streams with
 * another pic_order_cnt_type than 0.
 */
static const u32 h264_fw_leading_find[] = {
	0x07802141,	/* lda   r1, [pic_order_cnt_type] */
	0x0a644001,	/* bneqi r1, 0, +17 */
	0x078006c1,	/*  lda  r1, [state of the test] */
	0x0b63c081,	/* bgei  r1, 2, +15 */
};

static const u32 h264_fw_leading_edit[] = {
	FW_ANY,
	0x0c780440,	/* b     +17 */
	FW_ANY,
	FW_ANY,
};

/*
 * At an IDR picture it hands out what is left, and when it finds nothing it
 * resets its picture store.  Here nothing is ever left, and the reset also
 * forgets that the IDR picture has a motion vector buffer: the next reference
 * picture gets the same one.  Once both are released, a buffer that is in use
 * counts as free, and a B picture reads the motion vectors of another picture.
 * Do not reset: the old pictures were already released before this.
 */
static const u32 h264_fw_idr_find[] = {
	0x0649cf0d,	/* mfcr  r13, AV_SCRATCH_F */
	0x0a21100d,	/* bnandi r13, NO_REORDER_FW_MODE, +4 */
	0x079071cd,	/*  ldas r13, [0x1c7] */
	0x0ba4400d,	/* blti  r13, 0, +17 */
	0x0c7800c0,	/*  b    +3 */
	0x078071cd,	/*  lda  r13, [0x1c7] */
	0x0aa3800d,	/* beqi  r13, 0, +14 */
	FW_ANY,		/*  call find the next picture */
	0x00000000,
	0x0a613fcd,	/* bneqi r13, 255, +4	is there one? */
	FW_ANY,		/*  call reset */
	0x00000000,
	0x0c780200,	/* b     +8 */
};

static const u32 h264_fw_idr_edit[] = {
	FW_ANY, FW_ANY, FW_ANY, FW_ANY, FW_ANY, FW_ANY, FW_ANY,
	FW_ANY, FW_ANY,
	FW_ANY,
	0x00000000,	/*  nop */
	FW_ANY,
	FW_ANY,
};

/*
 * It hands out a picture of two fields after the first one, while it decodes
 * the second one into the same buffer.  Do that after the second one.  The room
 * is that of the code for sessions with reordering.  One picture is handed out
 * for each one stored, the first in display order: after a field without its
 * pair, that is the picture before, until the next IDR picture.
 */
static const u32 h264_fw_field_find[] = {
	0x0a2100c0,	/* bnandi r0, 3, +4	is one field stored? */
	FW_ANY,		/* call  store */
	0x07c031d0,	/*  sta  r16, [0xc7] */
	0x0cc00000,	/* ret */
	0x078072f1,	/*  lda  r49, [0x1cb] */
	0x09005031, 0x090a2071, 0x0aa10140, 0x0aa0c001,
	FW_ANY,		/* call  sliding window */
	0x00000000,
	0x0649cf00,	/* mfcr  r0, AV_SCRATCH_F */
	0x0a219000,	/* bnandi r0, NO_REORDER_FW_MODE, +6 */
	FW_ANY,		/* call  store */
	0x07c031d0,	/*  sta  r16, [0xc7] */
	FW_ANY,		/* call  hand out */
	0x00000000,
	0x0c780140,	/* b     +5 */
	FW_ANY,		/*  call hand out */
	0x00000000,
	FW_ANY,		/* call  store */
	0x07c031d0,	/*  sta  r16, [0xc7] */
	0x0cc00000,	/* ret */
};

static const u32 h264_fw_field_edit[] = {
	FW_ANY, FW_ANY, FW_ANY,
	0x0c7803c0,	/* b     +15		second field: hand out */
	FW_ANY,
	FW_ANY, FW_ANY, FW_ANY, FW_ANY,
	FW_ANY,
	FW_ANY,
	FW_ANY,
	FW_ANY,
	FW_ANY, FW_ANY,
	0x07807300,	/* lda   r0, [0x1cc]	0 top, 1 bottom, 2 frame, 3 MBAFF */
	0x0ba18080,	/* blti  r0, 2, +6	first field: return */
	0x00000000,	/*  nop */
	FW_ANY,		/* call  hand out */
	FW_ANY,
	0x0c780080,	/* b     +2 */
	0x00000000,	/*  nop */
	FW_ANY,		/* ret */
};

static const struct h264_fw_edit {
	const u32 *find;
	const u32 *edit;
	u32 words;
} h264_fw_edits[] = {
	{ h264_fw_leading_find, h264_fw_leading_edit,
	  ARRAY_SIZE(h264_fw_leading_find) },
	{ h264_fw_idr_find, h264_fw_idr_edit,
	  ARRAY_SIZE(h264_fw_idr_find) },
	{ h264_fw_field_find, h264_fw_field_edit,
	  ARRAY_SIZE(h264_fw_field_find) },
};

/* Count the places of one edit in the firmware, and make it if asked to. */
static u32 codec_h264_fw_edit(__le32 *fw, u32 words,
			      const struct h264_fw_edit *e, bool make)
{
	u32 i, j, places = 0;

	BUILD_BUG_ON(ARRAY_SIZE(h264_fw_leading_find) !=
		     ARRAY_SIZE(h264_fw_leading_edit));
	BUILD_BUG_ON(ARRAY_SIZE(h264_fw_idr_find) !=
		     ARRAY_SIZE(h264_fw_idr_edit));
	BUILD_BUG_ON(ARRAY_SIZE(h264_fw_field_find) !=
		     ARRAY_SIZE(h264_fw_field_edit));

	for (i = 0; i + e->words <= words; i++) {
		for (j = 0; j < e->words; j++)
			if (e->find[j] != FW_ANY &&
			    e->find[j] != le32_to_cpu(fw[i + j]))
				break;
		if (j < e->words)
			continue;
		places++;
		for (j = 0; make && j < e->words; j++)
			if (e->edit[j] != FW_ANY)
				fw[i + j] = cpu_to_le32(e->edit[j]);
	}

	return places;
}

/*
 * Make this session's copy of the firmware hand out every picture once it is
 * decoded.  False: not a firmware we know, and nothing was changed.
 */
static bool codec_h264_fw_no_reorder(struct amvdec_core *core, __le32 *fw,
				     u32 words)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(h264_fw_edits); i++) {
		if (codec_h264_fw_edit(fw, words, &h264_fw_edits[i],
				       false) == 1)
			continue;
		dev_warn(core->dev,
			 "H.264: unknown firmware, pictures stay in display order\n");
		return false;
	}

	for (i = 0; i < ARRAY_SIZE(h264_fw_edits); i++)
		codec_h264_fw_edit(fw, words, &h264_fw_edits[i], true);
	dev_info(core->dev,
		 "firmware workaround: H.264 hands out leading and field pictures without reordering\n");

	return true;
}

static int codec_h264_load_extended_firmware(struct amvdec_session *sess,
					     const u8 *data, u32 len,
					     u32 mc_size)
{
	struct codec_h264 *h264;
	struct amvdec_core *core = sess->core;

	/*
	 * data points to the full firmware; the extended payload starts
	 * at mc_size (the portion loaded to IMEM by vdec_1_load_firmware).
	 */
	if (len < mc_size + SIZE_EXT_FW)
		return -EINVAL;

	h264 = kzalloc(sizeof(*h264), GFP_KERNEL);
	if (!h264)
		return -ENOMEM;

	h264->ext_fw_vaddr = dma_alloc_coherent(core->dev, SIZE_EXT_FW,
						&h264->ext_fw_paddr,
						GFP_KERNEL);
	if (!h264->ext_fw_vaddr) {
		kfree(h264);
		return -ENOMEM;
	}

	memcpy(h264->ext_fw_vaddr, data + mc_size, SIZE_EXT_FW);
	/* A firmware that would lose pictures keeps putting them in order. */
	if (sess->ctrl_display_delay_enable &&
	    v4l2_ctrl_g_ctrl(sess->ctrl_display_delay_enable))
		h264->no_reorder =
			codec_h264_fw_no_reorder(core, h264->ext_fw_vaddr,
						 SIZE_EXT_FW / 4);
	h264->sess = sess;
	mutex_init(&h264->drc_lock);
	INIT_DELAYED_WORK(&h264->drc_work, codec_h264_drc_work);
	sess->priv = h264;

	return 0;
}

static const struct v4l2_fract par_table[] = {
	{ 1, 1 },   { 1, 1 },    { 12, 11 }, { 10, 11 },
	{ 16, 11 }, { 40, 33 },  { 24, 11 }, { 20, 11 },
	{ 32, 11 }, { 80, 33 },  { 18, 11 }, { 15, 11 },
	{ 64, 33 }, { 160, 99 }, { 4, 3 },   { 3, 2 },
	{ 2, 1 }
};

static void codec_h264_set_par(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	u32 seq_info = amvdec_read_dos(core, AV_SCRATCH_2);
	u32 ar_idc = (seq_info >> AR_IDC_BIT) & AR_IDC_MASK;

	if (!(seq_info & AR_PRESENT_FLAG))
		return;

	if (ar_idc == AR_EXTEND) {
		u32 ar_info = amvdec_read_dos(core, AV_SCRATCH_3);

		/* Extended SAR: sar_width in [15:0], sar_height in [31:16] */
		sess->pixelaspect.numerator = ar_info & 0xffff;
		sess->pixelaspect.denominator = (ar_info >> 16) & 0xffff;
		return;
	}

	if (ar_idc >= ARRAY_SIZE(par_table))
		return;

	sess->pixelaspect = par_table[ar_idc];
}

static void codec_h264_resume(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_h264 *h264 = sess->priv;
	u32 mb_width, mb_height, mb_total, dpb_size;
	u32 total, held, wanted, slots;

	h264->stall_recovery_count = 0;

	/*
	 * A capture restart brings new buffers.  The canvases of the old ones
	 * must go first: they are looked up by position (canvas_alloc[] and
	 * canvas_num), and two restarts with 24 buffers fill the table.
	 */
	amvdec_free_canvases(sess);
	/*
	 * So do the slots of the old sequence that still wait for a mailbox,
	 * see AV_SCRATCH_7 below, before the recycle thread takes them for new
	 * ones.
	 */
	bitmap_zero(sess->slots_drop, 32);
	amvdec_set_canvases(sess,
			    (u32[]){ ANC0_CANVAS_ADDR, 0 },
			    (u32[]){ 32, 0 });
	/*
	 * The queued buffers are in the lowest slots, which it prefers.
	 *
	 * The CPU copies each picture in a spare, and one more if the client
	 * keeps its buffers for good. So take spares only where the firmware
	 * may stand still without them: it needs one slot more than max_refs,
	 * and a client that shows pictures from a queue goes on holding as many
	 * buffers as it does now.
	 *
	 * An SPS in the middle of the stream may ask for more buffers than the
	 * client has, and with the same size it allocates no new ones.  Fill up
	 * then: the count asked for allows for those that a client always holds.
	 */
	total = vb2_get_num_buffers(v4l2_m2m_get_dst_vq(sess->m2m_ctx));
	held = total - sess->num_fw_bufs;
	wanted = v4l2_ctrl_g_ctrl(sess->ctrl_min_buf_capture);
	slots = sess->num_dst_bufs;
	if (sess->want_spares &&
	    (total < wanted || sess->num_fw_bufs <= h264->max_refs + held)) {
		slots = max(slots, wanted);
		amvdec_add_spares(sess, ANC0_CANVAS_ADDR,
				  min_t(u32, slots, H264_FW_MAX_DPB));
		slots = max(sess->num_dst_bufs, sess->num_fw_bufs);
	}

	dev_dbg(core->dev, "max_refs = %u; actual_dpb_size = %u\n",
		h264->max_refs, sess->num_dst_bufs);

	/* Align to a multiple of 4 macroblocks */
	mb_width = ALIGN(h264->mb_width, 4);
	mb_height = ALIGN(h264->mb_height, 4);
	mb_total = mb_width * mb_height;

	/* MV buffer only needs slots for actual reference frames, not display
	 * buffers.  Clamp to the number of capture buffers available -- if the
	 * stream claims 16 refs but only 9 capture buffers were allocated, the
	 * firmware cannot use more references than buffers.
	 */
	/* A capture restart resumes again: the last MV buffer is not used. */
	if (h264->ref_vaddr)
		dma_free_coherent(core->dev, h264->ref_size,
				  h264->ref_vaddr, h264->ref_paddr);
	h264->ref_size = mb_total * MB_MV_SIZE *
			 min(h264->max_refs, slots);
	h264->ref_vaddr = dma_alloc_coherent(core->dev, h264->ref_size,
					     &h264->ref_paddr, GFP_KERNEL);
	if (!h264->ref_vaddr) {
		dev_err(core->dev,
			"H.264 MV buffer alloc failed: %u bytes (%ux%u, %u refs, %u bufs)\n",
			h264->ref_size, sess->width, sess->height,
			h264->max_refs, sess->num_dst_bufs);
		amvdec_abort(sess);
		return;
	}

	/* Address to store the references' MVs */
	amvdec_write_dos(core, AV_SCRATCH_1, h264->ref_paddr);
	/* End of ref MV */
	amvdec_write_dos(core, AV_SCRATCH_4, h264->ref_paddr + h264->ref_size);

	/*
	 * Disable DCAC DDR read cache for narrow frames (BSP vmh264.c:4684).
	 * Without this, QCIF (176x144) and other sub-256px-wide streams
	 * produce zero decoded frames on G12A/SM1.
	 */
	if (sess->width <= 256) {
		amvdec_write_dos_bits(core, IQIDCT_CONTROL,
				      IQIDCT_DCAC_DDR_CACHE_DIS);
		if (core->platform->revision >= VDEC_REVISION_G12A) {
			u32 val = amvdec_read_dos(core, DCAC_DDR_BYTE64_CTL);

			amvdec_write_dos(core, DCAC_DDR_BYTE64_CTL,
					 (val & ~DCAC_DDR_BYTE64_LOW_MASK) |
					 DCAC_DDR_BYTE64_NARROW_VAL);
		}
	}

	/*
	 * The firmware DPB size must not exceed the number of CAPTURE buffers
	 * we actually programmed canvases for above.  amvdec_set_canvases()
	 * binds one DPB slot per QUEUED dst buffer: on the MMAP path every
	 * buffer is queued before STREAMON so this equals num_dst_bufs, but on
	 * the Android surface path start_streaming (hence this resume) fires as
	 * soon as min_buf_capture buffers are queued (see process_num_buffers),
	 * so fewer may be canvased.  Advertising a larger DPB than there are
	 * canvases makes the firmware reconstruct into an unprogrammed ANC
	 * canvas slot (an invalid/scratch address) and wedge the C-core.  Clamp
	 * to the canvased count.  H264_CANVAS_PER_BUF canvas IDs are allocated
	 * per NV12/NV12M buffer, so canvas_num / H264_CANVAS_PER_BUF is the
	 * buffer count.  (Identity on MMAP -- canvased == num_dst_bufs -- so the
	 * working path is unchanged.)
	 */
	{
		u32 canvased = sess->canvas_num / H264_CANVAS_PER_BUF;

		dpb_size = min3(slots, canvased, (u32)H264_FW_MAX_DPB);
		if (!dpb_size)
			dpb_size = min_t(u32, sess->num_dst_bufs, H264_FW_MAX_DPB);
	}
	dev_dbg(core->dev,
		"H.264 resume: canvas_num=%u dpb_size=%u num_dst=%u max_refs=%u\n",
		sess->canvas_num, dpb_size, sess->num_dst_bufs, h264->max_refs);

	/*
	 * The firmware cleared its buffer table before it sent SRC_CHANGE, so
	 * a buffer of the old sequence still offered for recycling would free
	 * a slot of the new one.  The BSP clears both as well
	 * (vh264.c stream_switching_done()).
	 */
	amvdec_write_dos(core, AV_SCRATCH_7, 0);
	amvdec_write_dos(core, AV_SCRATCH_8, 0);
	/*
	 * SCRATCH0_REF_MINUS1 is how many pictures may wait for their turn, but
	 * also the most reference pictures the firmware keeps: it cannot be
	 * lowered for a shorter delay.
	 */
	amvdec_write_dos(core, AV_SCRATCH_0,
			 (h264->max_refs << SCRATCH0_MAX_REF_BIT) |
			 (dpb_size << SCRATCH0_DPB_SIZE_BIT) |
			 ((h264->max_refs - 1) << SCRATCH0_REF_MINUS1_BIT));
}

/*
 * codec_h264_pre_queue() - reject unsupported H.264 profiles early.
 *
 * Scan the OUTPUT buffer for an SPS NAL unit (nal_unit_type 7) and extract
 * profile_idc (first byte of the RBSP).  The Amlogic VDEC firmware only
 * supports 8-bit 4:2:0 decode, so High10 (110), High 4:2:2 (122), and
 * High 4:4:4 Predictive (244) must be rejected before the firmware
 * silently produces garbage or zero frames.
 *
 * The check only runs until an SPS is found; once the profile is known,
 * subsequent buffers are passed through without scanning.
 *
 * H.264 NAL start code: 00 00 01 or 00 00 00 01.
 * SPS NAL: nal_unit_type = (nal_header & 0x1F) == 7.
 * profile_idc is the byte immediately after the NAL header byte.
 */
/*
 * Minimal exp-Golomb and SPS dimension parser for 4096px overflow recovery.
 *
 * When the firmware's 8-bit mb_width wraps to 0 at exactly 4096px (256 MBs),
 * we need dimensions from the raw SPS NAL before the firmware sees it.
 * This parser extracts only what we need: profile_idc through
 * pic_width_in_mbs_minus1 and pic_height_in_map_units_minus1.
 *
 * Reference: ITU-T H.264 sec 7.3.2.1.1 (SPS syntax).
 */
struct bitreader {
	const u8 *data;
	u32 size;	/* bytes */
	u32 bit_pos;	/* current bit offset */
};

static inline int br_read_bit(struct bitreader *br)
{
	u32 byte_off, bit_off;

	if (br->bit_pos >= br->size * 8)
		return -1;
	byte_off = br->bit_pos / 8;
	bit_off = 7 - (br->bit_pos % 8);
	br->bit_pos++;
	return (br->data[byte_off] >> bit_off) & 1;
}

static inline int br_read_bits(struct bitreader *br, int n)
{
	int val = 0, bit;

	while (n-- > 0) {
		bit = br_read_bit(br);
		if (bit < 0)
			return -1;
		val = (val << 1) | bit;
	}
	return val;
}

/* Read unsigned exp-Golomb code (H.264 sec 9.1) */
static int br_read_ue(struct bitreader *br)
{
	int leading_zeros = 0;
	int bit;

	while ((bit = br_read_bit(br)) == 0) {
		leading_zeros++;
		if (leading_zeros > 31)
			return -1;
	}
	if (bit < 0)
		return -1;
	if (leading_zeros == 0)
		return 0;
	bit = br_read_bits(br, leading_zeros);
	if (bit < 0)
		return -1;
	return (1 << leading_zeros) - 1 + bit;
}

/* Read signed exp-Golomb code (H.264 sec 9.1.1) -- needed for SPS offsets */
static int br_read_se(struct bitreader *br)
{
	int val = br_read_ue(br);

	if (val < 0)
		return val;
	return (val & 1) ? (val + 1) / 2 : -(val / 2);
}

/*
 * codec_h264_parse_sps_dimensions() - extract dimensions from SPS RBSP.
 *
 * Parses just enough of the SPS to get pic_width_in_mbs_minus1 and
 * pic_height_in_map_units_minus1.  Stores results in h264->sps_mb_width
 * and h264->sps_mb_height (in macroblocks, NOT pixels).
 *
 * @rbsp: pointer to first byte after the NAL header (profile_idc byte)
 * @rbsp_size: remaining bytes
 * @h264: codec context to store results
 *
 * Returns 0 on success, -1 on parse error.
 */
static int codec_h264_parse_sps_dimensions(const u8 *rbsp, u32 rbsp_size,
					   struct codec_h264 *h264)
{
	struct bitreader br = { .data = rbsp, .size = rbsp_size, .bit_pos = 0 };
	int profile_idc, constraint_set_flags, level_idc;
	int seq_parameter_set_id;
	int chroma_format_idc = 1; /* default for non-High profiles */
	int log2_max_frame_num;
	int pic_order_cnt_type;
	int num_ref_frames __attribute__((unused));
	int gaps_in_frame_num_allowed __attribute__((unused));
	int pic_width_in_mbs_minus1;
	int pic_height_in_map_units_minus1;
	int frame_mbs_only_flag;
	int i, val;

	/* profile_idc: u(8) */
	profile_idc = br_read_bits(&br, 8);
	if (profile_idc < 0)
		return -1;
	/* constraint_set0..5_flags + reserved: u(8) */
	constraint_set_flags = br_read_bits(&br, 8);
	(void)constraint_set_flags;
	/* level_idc: u(8) */
	level_idc = br_read_bits(&br, 8);
	h264->sps_level_idc = (u8)level_idc;
	/* seq_parameter_set_id: ue(v) */
	seq_parameter_set_id = br_read_ue(&br);
	(void)seq_parameter_set_id;
	if (seq_parameter_set_id < 0)
		return -1;

	/* High profile and above have extra fields */
	if (profile_idc == 100 || profile_idc == 110 ||
	    profile_idc == 122 || profile_idc == 244 ||
	    profile_idc == 44  || profile_idc == 83  ||
	    profile_idc == 86  || profile_idc == 118 ||
	    profile_idc == 128 || profile_idc == 138 ||
	    profile_idc == 139 || profile_idc == 134 ||
	    profile_idc == 135) {
		int separate_colour_plane_flag;
		int bit_depth_luma_minus8, bit_depth_chroma_minus8;
		int qpprime_y_zero_transform_bypass_flag;
		int seq_scaling_matrix_present_flag;

		chroma_format_idc = br_read_ue(&br);
		if (chroma_format_idc < 0)
			return -1;
		if (chroma_format_idc == 3) {
			separate_colour_plane_flag = br_read_bit(&br);
			(void)separate_colour_plane_flag;
		}
		bit_depth_luma_minus8 = br_read_ue(&br);
		(void)bit_depth_luma_minus8;
		bit_depth_chroma_minus8 = br_read_ue(&br);
		(void)bit_depth_chroma_minus8;
		qpprime_y_zero_transform_bypass_flag = br_read_bit(&br);
		(void)qpprime_y_zero_transform_bypass_flag;
		seq_scaling_matrix_present_flag = br_read_bit(&br);
		if (seq_scaling_matrix_present_flag == 1) {
			int cnt = (chroma_format_idc != 3) ? 8 : 12;
			for (i = 0; i < cnt; i++) {
				int present = br_read_bit(&br);
				if (present == 1) {
					/* Skip scaling list (delta values) */
					int size = (i < 6) ? 16 : 64;
					int last_scale = 8, next_scale = 8;
					int j;
					for (j = 0; j < size; j++) {
						if (next_scale != 0) {
							int delta = br_read_se(&br);
							if (delta == -1 && br.bit_pos >= br.size * 8)
								return -1;
							next_scale = (last_scale + delta + 256) % 256;
						}
						last_scale = (next_scale == 0) ? last_scale : next_scale;
					}
				}
			}
		}
	}

	/* log2_max_frame_num_minus4: ue(v) */
	log2_max_frame_num = br_read_ue(&br);
	(void)log2_max_frame_num;
	if (log2_max_frame_num < 0)
		return -1;

	/* pic_order_cnt_type: ue(v) */
	pic_order_cnt_type = br_read_ue(&br);
	if (pic_order_cnt_type < 0)
		return -1;

	if (pic_order_cnt_type == 0) {
		/* log2_max_pic_order_cnt_lsb_minus4: ue(v) */
		val = br_read_ue(&br);
		if (val < 0)
			return -1;
	} else if (pic_order_cnt_type == 1) {
		int num_ref_frames_in_poc_cycle;

		/* delta_pic_order_always_zero_flag: u(1) */
		br_read_bit(&br);
		/* offset_for_non_ref_pic: se(v) */
		br_read_se(&br);
		/* offset_for_top_to_bottom_field: se(v) */
		br_read_se(&br);
		/* num_ref_frames_in_pic_order_cnt_cycle: ue(v) */
		num_ref_frames_in_poc_cycle = br_read_ue(&br);
		if (num_ref_frames_in_poc_cycle < 0)
			return -1;
		for (i = 0; i < num_ref_frames_in_poc_cycle; i++) {
			val = br_read_se(&br);
			if (val < 0 && br.bit_pos >= br.size * 8)
				return -1;
		}
	}

	/* max_num_ref_frames: ue(v) */
	num_ref_frames = br_read_ue(&br);
	/* gaps_in_frame_num_value_allowed_flag: u(1) */
	gaps_in_frame_num_allowed = br_read_bit(&br);
	/* pic_width_in_mbs_minus1: ue(v) */
	pic_width_in_mbs_minus1 = br_read_ue(&br);
	if (pic_width_in_mbs_minus1 < 0)
		return -1;
	/* pic_height_in_map_units_minus1: ue(v) */
	pic_height_in_map_units_minus1 = br_read_ue(&br);
	if (pic_height_in_map_units_minus1 < 0)
		return -1;
	/* frame_mbs_only_flag: u(1) */
	frame_mbs_only_flag = br_read_bit(&br);
	if (frame_mbs_only_flag < 0)
		return -1;

	h264->sps_mb_width = pic_width_in_mbs_minus1 + 1;
	/* For interlaced, height in MBs = map_units * 2 */
	h264->sps_mb_height = (pic_height_in_map_units_minus1 + 1) *
			      (frame_mbs_only_flag ? 1 : 2);

	return 0;
}

/*
 * codec_h264_slice_sanity_check() - KI-039: reject corrupt slice NALs on G12A+.
 *
 * The G12A/G12B/SM1 H.264 firmware added a DCAC DDR polling loop at
 * instructions 0x0328-0x032a that spins on DCAC_DDR_BYTE64_CTL bits[10:8]
 * until they clear.  Bitflipped NAL data that corrupts the DCAC coefficient
 * region can cause this loop to spin indefinitely, wedging the AMRISC until
 * the decode_timeout watchdog fires and aborts the session.
 *
 * GXL firmware has no such loop; corrupted NALs fail gracefully there.
 *
 * This function is a lightweight sanity gate: it parses just enough of each
 * slice header to detect obviously corrupt NALs (bitflipped fields with
 * impossible values) before submitting them to the firmware.  It is NOT a
 * full RBSP parser and will not catch all corruption -- it only catches the
 * class of bitflip corruption that triggers the DCAC DDR spin loop.
 *
 * Slice header fields checked (ITU-T H.264 sec 7.3.3):
 *   first_mb_in_slice: ue(v)  -- must be <= mb_total (if known)
 *   slice_type:        ue(v)  -- must be <= 9
 *   pic_parameter_set_id: ue(v) -- must be <= 255
 *
 * @data: raw Annex B buffer
 * @size: buffer size in bytes
 * @mb_total: total macroblock count from SPS (0 if not yet parsed)
 *
 * Returns true if all slice NALs pass, false if any field is out of range.
 */
static bool codec_h264_slice_sanity_check(const u8 *data, u32 size,
					  u32 mb_total)
{
	/*
	 * H.264 slice types 0-9 are valid (ITU-T H.264 Table 7-6).
	 * Types 0-4 are normal; 5-9 are the "all slices same type" variants.
	 * Any value > 9 in a real stream is impossible.
	 */
	const u32 SLICE_TYPE_MAX = 9;
	/*
	 * pic_parameter_set_id is ue(v), max value 255 (ITU-T H.264 sec 7.4.3).
	 * A value > 255 cannot reference a valid PPS.
	 */
	const u32 PPS_ID_MAX = 255;
	u32 i;

	for (i = 0; i + 4 < size; i++) {
		u8 nal_type;
		u32 hdr_len;
		struct bitreader br;
		int first_mb, slice_type, pps_id;

		if (data[i] != 0x00 || data[i + 1] != 0x00)
			continue;

		if (data[i + 2] == 0x01) {
			hdr_len = 3;
		} else if (data[i + 2] == 0x00 && i + 5 < size &&
			   data[i + 3] == 0x01) {
			hdr_len = 4;
		} else {
			continue;
		}

		if (i + hdr_len >= size)
			break;

		nal_type = data[i + hdr_len] & 0x1f;

		/* Only check VCL slice NALs (non-IDR=1, IDR=5) */
		if (nal_type != NAL_TYPE_SLICE && nal_type != NAL_TYPE_IDR)
			continue;

		/* RBSP begins immediately after the NAL header byte */
		if (i + hdr_len + 1 >= size)
			continue;

		br.data = &data[i + hdr_len + 1];
		br.size = size - (i + hdr_len + 1);
		br.bit_pos = 0;

		/* first_mb_in_slice: ue(v) */
		first_mb = br_read_ue(&br);
		if (first_mb < 0)
			return false; /* truncated or impossible leading zeros */
		if (mb_total > 0 && (u32)first_mb >= mb_total)
			return false; /* first_mb beyond picture bounds */

		/* slice_type: ue(v) */
		slice_type = br_read_ue(&br);
		if (slice_type < 0 || (u32)slice_type > SLICE_TYPE_MAX)
			return false;

		/* pic_parameter_set_id: ue(v) */
		pps_id = br_read_ue(&br);
		if (pps_id < 0 || (u32)pps_id > PPS_ID_MAX)
			return false;
	}

	return true;
}

/*
 * codec_h264_skip_non_idr() - check if buffer contains only non-IDR slices.
 *
 * When i_only mode is enabled, scan the buffer for NAL start codes.
 * If ALL VCL NALs are non-IDR (type 1), return true to skip this buffer.
 * If any IDR NAL (type 5) is found, return false to process it.
 * Non-VCL NALs (SPS, PPS, SEI) are ignored for this check.
 *
 * Returns true if the buffer should be skipped (no IDR NALs found).
 */
static bool codec_h264_skip_non_idr(const u8 *data, u32 size)
{
	bool has_vcl = false;
	u32 i;

	for (i = 0; i + 4 < size; i++) {
		u8 nal_type;
		u32 hdr_len;

		if (data[i] != 0x00 || data[i + 1] != 0x00)
			continue;

		if (data[i + 2] == 0x01) {
			hdr_len = 3;
		} else if (data[i + 2] == 0x00 && i + 5 < size &&
			   data[i + 3] == 0x01) {
			hdr_len = 4;
		} else {
			continue;
		}

		if (i + hdr_len >= size)
			break;

		nal_type = data[i + hdr_len] & 0x1f;

		if (nal_type == NAL_TYPE_IDR)
			return false; /* IDR found -- don't skip */

		if (nal_type == NAL_TYPE_SLICE)
			has_vcl = true; /* non-IDR slice */
	}

	/* Skip if we found non-IDR VCL NALs but no IDR */
	return has_vcl;
}

static int codec_h264_pre_queue(struct amvdec_session *sess,
				struct vb2_buffer *vb)
{
	struct amvdec_core *core = sess->core;
	u8 *data;
	u32 size;
	u32 i;

	/* I-only decode: skip buffers containing only non-IDR slices.
	 * This makes the firmware process only IDR I-frames.
	 * We must still allow SPS/PPS/SEI through for stream setup.
	 * Use h264->i_only so both the module param and V4L2 ctrl activate
	 * host-side filtering (BSP vmh264.c i_only_flag / hw->i_only).
	 */
	{
		struct codec_h264 *h264_pre = sess->priv;

		if (h264_pre && h264_pre->i_only) {
			u8 *idata = vb2_plane_vaddr(vb, 0);
			u32 isize = vb2_get_plane_payload(vb, 0);

			if (idata && isize && codec_h264_skip_non_idr(idata, isize)) {
				vb2_set_plane_payload(vb, 0, 0);
				return 0;
			}
		}
	}

	data = vb2_plane_vaddr(vb, 0);
	if (!data) {
		/* An import without a kernel mapping: it may hold an SPS */
		WRITE_ONCE(sess->es_client_sps, true);
		return 0;
	}

	size = vb2_get_plane_payload(vb, 0);

	/*
	 * SPS profile and dimension scan.
	 *
	 * The profile and size checks run until the first SPS is processed:
	 * keyframe_found is 0 after codec_start and is set in src_change.
	 * After that only the dimensions and the level are kept up to date, for
	 * a stream that changes size; the scan then ends at the buffer's first
	 * slice, which no SPS for it can follow, and after SPS_SCAN_LATER bytes:
	 * an SPS comes at the start of its access unit, and a buffer without a
	 * start code would be read byte by byte to its end.  A scan that ends
	 * there may have missed an SPS, behind a long SEI for example, so the
	 * level is forgotten: it then does not limit the DPB of the next size.
	 *
	 * This scan runs BEFORE the KI-039 slice sanity check below so that
	 * h264->sps_mb_width/height are populated when the first buffer contains
	 * both an SPS and slice NALs (the common case for Annex B streams).
	 */
	{
		bool first = !sess->keyframe_found;
		u32 end = first ? size : min(size, SPS_SCAN_LATER);

		/* Scan for Annex B start codes followed by SPS NAL (type 7) */
		for (i = 0; i + 4 < size && i < end; i++) {
			u8 nal_type;
			u8 profile_idc;
			u32 hdr_len;

			/* Look for 3-byte (00 00 01) or 4-byte (00 00 00 01) start code */
			if (data[i] != 0x00 || data[i + 1] != 0x00)
				continue;

			if (data[i + 2] == 0x01) {
				hdr_len = 3;
			} else if (data[i + 2] == 0x00 && i + 5 < size &&
				   data[i + 3] == 0x01) {
				hdr_len = 4;
			} else {
				continue;
			}

			if (i + hdr_len + 1 >= size)
				break;

			nal_type = data[i + hdr_len] & 0x1f;
			if (!first && (nal_type == NAL_TYPE_SLICE ||
				       nal_type == NAL_TYPE_IDR))
				break;
			if (nal_type != 7) /* Not SPS */
				continue;
			WRITE_ONCE(sess->es_client_sps, true);

			/* profile_idc is the byte after the NAL header */
			if (i + hdr_len + 2 >= size)
				break;

			profile_idc = data[i + hdr_len + 1];

			if (first &&
			    (profile_idc == H264_PROFILE_HIGH10 ||
			     profile_idc == H264_PROFILE_HIGH_422 ||
			     profile_idc == H264_PROFILE_HIGH_444_PRED)) {
				dev_err(core->dev,
					"H.264 profile_idc %u not supported (firmware is 8-bit 4:2:0 only)\n",
					profile_idc);
				amvdec_abort(sess);
				return -EINVAL;
			}

			/* Parse SPS dimensions for 4096px overflow recovery and
			 * KI-039 first_mb_in_slice range check.
			 * The RBSP starts at the profile_idc byte (hdr_len+1).
			 */
			if (i + hdr_len + 1 < size) {
				struct codec_h264 *h264 = sess->priv;

				if (codec_h264_parse_sps_dimensions(
					    &data[i + hdr_len + 1],
					    size - (i + hdr_len + 1),
					    h264) == 0) {
					dev_dbg(core->dev,
						"H.264 SPS parsed: %ux%u MBs (%ux%u px)\n",
						h264->sps_mb_width,
						h264->sps_mb_height,
						h264->sps_mb_width * 16,
						h264->sps_mb_height * 16);

					if (h264->sps_mb_width && h264->sps_mb_height) {
						u32 mb_total = h264->sps_mb_width *
							       h264->sps_mb_height;
						u32 limit = sess->fmt_out->max_mb_total;

						if (first && limit && mb_total > limit) {
							dev_err(core->dev,
								"H.264 mb_total %u exceeds platform max %u (%ux%u px)\n",
								mb_total, limit,
								h264->sps_mb_width * 16,
								h264->sps_mb_height * 16);
							amvdec_abort(sess);
							return -EINVAL;
						}
					}
				}
			}

			/* Found a supported SPS; fall through to KI-039 check below */
			break;
		}
		if (!first && i >= end && end < size && sess->priv)
			((struct codec_h264 *)sess->priv)->sps_level_idc = 0;
	}

	/*
	 * KI-039: G12A/G12B/SM1 firmware DCAC DDR spin loop on corrupt slice NALs.
	 *
	 * The G12A firmware (g12a_h264_multi.asm, used on G12B/A311D and SM1)
	 * added a polling loop at instructions 0x0328-0x032a that reads
	 * DCAC_DDR_BYTE64_CTL (host reg 0x3874) bits[10:8] and spins until they
	 * clear.  Bitflipped NAL data that corrupts the DCAC coefficient area
	 * can stall the DMA and hold these bits set indefinitely, causing the
	 * AMRISC to spin until the decode_timeout watchdog aborts the session.
	 *
	 * GXL firmware has no 0x0e1d (DCAC_DDR_BYTE64_CTL) access and handles
	 * corrupted NALs gracefully -- this guard is only needed on G12A+.
	 *
	 * Scan slice headers for clearly-impossible field values that indicate
	 * corruption.  If any slice NAL fails, drop this buffer with an error
	 * state rather than submitting it to firmware.  The session survives.
	 *
	 * The SPS scan above populates h264->sps_mb_width/height first, so the
	 * first_mb_in_slice range check is effective even on the first buffer.
	 */
	if (core->platform->revision >= VDEC_REVISION_G12A) {
		struct codec_h264 *h264_sane = sess->priv;
		u32 mb_total_sane = 0;

		if (h264_sane)
			mb_total_sane = h264_sane->sps_mb_width *
					h264_sane->sps_mb_height;

		if (!codec_h264_slice_sanity_check(data, size, mb_total_sane)) {
			dev_warn(core->dev,
				 "H.264 KI-039: dropping corrupt slice NAL (out-of-range header fields); session preserved\n");
			return -EINVAL;
		}
	}

	return 0;
}

static void codec_h264_src_change(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_h264 *h264 = sess->priv;
	u32 parsed_info, mb_total;
	u32 crop_infor, crop_bottom, crop_right;
	u32 frame_width, frame_height;
	u32 coded_width, coded_height;
	u32 seq_info, chroma_format_idc;
	u32 dpb;

	/*
	 * eos_sequence starts with an SPS of its own.  A firmware restarted
	 * during a drain may get it without any SPS of the client before it,
	 * and then reports its size.  That is the end of the stream: leave the
	 * firmware waiting, the drain halts it and sends LAST.  Pictures fed
	 * before the sequence cannot be decoded without an SPS: count them off,
	 * or the drain waits for them.
	 */
	if (sess->should_stop && !READ_ONCE(sess->es_client_sps)) {
		WRITE_ONCE(h264->at_end, true);
		atomic_set(&sess->esparser_queued_bufs, 0);
		wake_up(&sess->esparser_queue_done_wq);
		dev_dbg(core->dev, "H.264: only the end sequence is left\n");
		return;
	}

	sess->keyframe_found = 1;

	/*
	 * Safety net: check chroma_format_idc from firmware-parsed SPS.
	 * The firmware reports this in AV_SCRATCH_2 bits [14:13].
	 * The hardware only supports 4:2:0 (chroma_format_idc=1).
	 * 4:2:2 and 4:4:4 streams silently produce 0 frames; reject early.
	 * BSP vmh264.c:1153-1157, 6588-6601.
	 */
	seq_info = amvdec_read_dos(core, AV_SCRATCH_2);
	chroma_format_idc = (seq_info >> SEQ_INFO_CHROMA_FMT_BIT) &
			    SEQ_INFO_CHROMA_FMT_MASK;
	if (chroma_format_idc > 1) {
		dev_err(core->dev,
			"H.264 chroma_format_idc %u not supported (firmware is 4:2:0 only)\n",
			chroma_format_idc);
		amvdec_abort(sess);
		return;
	}

	parsed_info = amvdec_read_dos(core, AV_SCRATCH_1);

	/* Total number of 16x16 macroblocks */
	mb_total = (parsed_info >> MB_TOTAL_BIT) & MB_TOTAL_MASK;
	/* Number of macroblocks per line */
	h264->mb_width = parsed_info & MB_WIDTH_MASK;

	/*
	 * Validate macroblock dimensions are consistent.
	 * The firmware's mb_width field is 8 bits (max 255), so streams
	 * wider than 4080px (255*16) overflow, producing a wrong mb_width
	 * and consequently a bogus mb_height (e.g. 5120px -> mb_width=64
	 * instead of 320, giving mb_height=900 and coded_height=14400).
	 * Detect this via mb_width * mb_height != mb_total.
	 */
	/*
	 * Firmware 8-bit overflow recovery: at exactly 4096px (256 MBs),
	 * mb_width wraps to 0.  Try to recover using:
	 *  1) mb_total (if non-zero, 16-bit field can hold up to 65535)
	 *  2) SPS dimensions parsed in pre_queue
	 * If neither is available, abort as before.
	 */
	if (h264->mb_width == 0) {
		if (mb_total > 0 && h264->sps_mb_width > 0) {
			/* Best case: both mb_total and SPS available */
			h264->mb_width = h264->sps_mb_width;
			h264->mb_height = h264->sps_mb_height;
			dev_info(core->dev,
				 "H.264 mb_width=0 overflow: using SPS dims %ux%u MBs (mb_total=%u, parsed_info=0x%08x)\n",
				 h264->mb_width, h264->mb_height,
				 mb_total, parsed_info);
		} else if (mb_total > 0 && h264->sps_mb_height > 0) {
			/* mb_total valid, compute mb_width from mb_total/sps_height */
			h264->mb_width = mb_total / h264->sps_mb_height;
			h264->mb_height = h264->sps_mb_height;
			dev_info(core->dev,
				 "H.264 mb_width=0 overflow: computed mb_width=%u from mb_total=%u/sps_height=%u\n",
				 h264->mb_width, mb_total, h264->sps_mb_height);
		} else if (h264->sps_mb_width > 0) {
			/* mb_total also 0 but SPS parsed */
			h264->mb_width = h264->sps_mb_width;
			h264->mb_height = h264->sps_mb_height;
			mb_total = h264->mb_width * h264->mb_height;
			dev_info(core->dev,
				 "H.264 mb_width=0 + mb_total=0: using SPS dims %ux%u MBs (computed mb_total=%u)\n",
				 h264->mb_width, h264->mb_height, mb_total);
		} else {
			dev_err(core->dev,
				"H.264 mb_width=0 overflow: no SPS fallback available (mb_total=%u, parsed_info=0x%08x)\n",
				mb_total, parsed_info);
			amvdec_abort(sess);
			return;
		}
	} else if (mb_total == 0) {
		/*
		 * CMD_BAD_WIDTH path: firmware writes (mb_width-1) to
		 * AV_SCRATCH_1 in the bad-width notification, not the
		 * normal parsed_info format (mb_total|mb_width).  So
		 * mb_total=0 here means AV_SCRATCH_1 has the wrong
		 * encoding, not that the stream has no macroblocks.
		 * Recover using SPS-parsed dimensions if available.
		 */
		if (h264->sps_mb_width > 0 && h264->sps_mb_height > 0) {
			h264->mb_width = h264->sps_mb_width;
			mb_total = h264->sps_mb_width * h264->sps_mb_height;
			dev_info(core->dev,
				 "H.264 mb_total=0 (bad parsed_info 0x%08x): using SPS dims %ux%u MBs\n",
				 parsed_info,
				 h264->sps_mb_width, h264->sps_mb_height);
		} else {
			dev_err(core->dev,
				"H.264 invalid parsed_info: mb_total=0 mb_width=%u\n",
				h264->mb_width);
			amvdec_abort(sess);
			return;
		}
	}
	/* Number of macroblock lines */
	h264->mb_height = mb_total / h264->mb_width;

	if (h264->mb_width * h264->mb_height != mb_total) {
		dev_err(core->dev,
			"H.264 macroblock overflow: mb_total=%u mb_width=%u (parsed_info=0x%08x). Stream too wide for 8-bit mb_width field\n",
			mb_total, h264->mb_width, parsed_info);
		amvdec_abort(sess);
		return;
	}

	/*
	 * Even when mb_width divides mb_total evenly, the 8-bit field may
	 * have silently wrapped (e.g. 320 & 0xFF = 64, 57600/64 = 900).
	 * Sanity-check the derived coded dimensions against the platform
	 * maximums before amvdec_src_change() gives a confusing error.
	 */
	coded_width = h264->mb_width * 16;
	coded_height = h264->mb_height * 16;
	if ((sess->fmt_out->max_width && coded_width > sess->fmt_out->max_width) ||
	    (sess->fmt_out->max_height && coded_height > sess->fmt_out->max_height)) {
		dev_err(core->dev,
			"H.264 dimensions %ux%u exceed platform max %ux%u (mb_total=%u mb_width=%u); likely 8-bit mb_width overflow\n",
			coded_width, coded_height,
			sess->fmt_out->max_width, sess->fmt_out->max_height,
			mb_total, h264->mb_width);
		amvdec_abort(sess);
		return;
	}

	/*
	 * codec_h264_pre_queue() checks the firmware's macroblock budget for
	 * the first SPS only; a later one is known for certain just here.
	 */
	if (sess->fmt_out->max_mb_total &&
	    mb_total > sess->fmt_out->max_mb_total) {
		dev_err(core->dev,
			"H.264 mb_total %u exceeds platform max %u (%ux%u px)\n",
			mb_total, sess->fmt_out->max_mb_total,
			coded_width, coded_height);
		amvdec_abort(sess);
		return;
	}

	h264->max_refs = ((parsed_info >> MAX_REF_BIT) & MAX_REF_MASK) + 1;

	/* Clamp the firmware-reported value to the spec maximum to prevent
	 * unreasonable DPB sizes from malformed streams.
	 */
	if (h264->max_refs > H264_MAX_REFS) {
		dev_warn(core->dev,
			 "H.264 max_refs %u exceeds max %u, clamping\n",
			 h264->max_refs, H264_MAX_REFS);
		h264->max_refs = H264_MAX_REFS;
	}

	crop_infor = amvdec_read_dos(core, AV_SCRATCH_6);
	crop_bottom = crop_infor & CROP_BOTTOM_MASK;
	crop_right = (crop_infor >> CROP_RIGHT_BIT) & CROP_RIGHT_MASK;

	/* coded_width and coded_height already computed above for overflow check */

	if (crop_right >= coded_width || crop_bottom >= coded_height) {
		dev_err(core->dev,
			"H.264 crop (%u, %u) exceeds coded size (%ux%u)\n",
			crop_right, crop_bottom,
			coded_width, coded_height);
		amvdec_abort(sess);
		return;
	}

	frame_width = coded_width - crop_right;
	frame_height = coded_height - crop_bottom;

	dev_dbg(core->dev, "frame: %ux%u; crop: %u %u; max_refs: %u\n",
		frame_width, frame_height, crop_right, crop_bottom,
		h264->max_refs);

	codec_h264_set_par(sess);

	/* H.264 MMU Phase 1: init SAO registers with decoded dimensions */
	if (h264->hevc_powered)
		codec_h264_hevc_sao_init(sess, frame_width, frame_height);

	/* SPS parsed = progress; reset watchdog */
	codec_h264_start_watchdog(h264);

	/*
	 * DPB buffer count: max_refs + reorder margin, capped by the H.264
	 * Annex A level limit when the stream declares fewer reference frames
	 * than the level would allow.
	 *
	 * The cap only fires when max_refs > level_max, i.e., the encoder
	 * set max_num_ref_frames=16 in SPS but declared a level that only
	 * permits fewer frames at this resolution.  In that case we use
	 * level_max + margin instead of max_refs + margin, which can save
	 * ~100-140 MB per session at 4K (Level 5.1 permits 5 frames).
	 *
	 * The cap is skipped when level_idc is 0 (not yet parsed), when it
	 * belongs to an SPS of another size (a later size change is already
	 * queued) or when the MB dimensions are unknown.  No floor is needed:
	 * if level_max >= max_refs the min() has no effect.
	 *
	 * Source: H.264 spec Table A-1 (MaxDpbMbs per level).
	 * BSP reference: vmh264.c get_dec_dpb_size() lines 6056-6146.
	 */
	dpb = h264->max_refs + sess->reorder_dpb_size_margin;
	{
		/* H.264 Annex A Table A-1: MaxDpbMbs per level_idc */
		static const struct { u8 level_idc; u32 max_dpb_mbs; } h264_levels[] = {
			{ 10,    396 }, { 11,    900 }, { 12,   2376 }, { 13,   2376 },
			{ 20,   2376 }, { 21,   4752 }, { 22,   8100 },
			{ 30,   8100 }, { 31,  18000 }, { 32,  20480 },
			{ 40,  32768 }, { 41,  32768 }, { 42,  34816 },
			{ 50, 110400 }, { 51, 184320 }, { 52, 184320 },
			{ 60, 696320 }, { 61, 696320 }, { 62, 696320 },
		};
		dev_dbg(core->dev,
			"H.264 DPB input: level_idc=%u mb=%ux%u max_refs=%u margin=%u dpb=%u\n",
			h264->sps_level_idc, h264->mb_width, h264->mb_height,
			h264->max_refs, sess->reorder_dpb_size_margin, dpb);

		if (h264->sps_level_idc && h264->mb_width && h264->mb_height &&
		    h264->sps_mb_width == h264->mb_width &&
		    h264->sps_mb_height == h264->mb_height) {
			u32 pic_mbs = h264->mb_width * h264->mb_height;
			u32 max_dpb_mbs = 0;
			int i;

			for (i = 0; i < ARRAY_SIZE(h264_levels); i++) {
				if (h264_levels[i].level_idc == h264->sps_level_idc) {
					max_dpb_mbs = h264_levels[i].max_dpb_mbs;
					break;
				}
			}

			if (max_dpb_mbs) {
				u32 level_max = max_dpb_mbs / pic_mbs;

				level_max = clamp_val(level_max, 1, 16);
				if (level_max < h264->max_refs) {
					dev_dbg(core->dev,
						"H.264 level %u.%u: DPB cap %u->%u refs (level_max=%u < max_refs=%u)\n",
						h264->sps_level_idc / 10,
						h264->sps_level_idc % 10,
						dpb,
						level_max + sess->reorder_dpb_size_margin,
						level_max, h264->max_refs);
					dpb = level_max + sess->reorder_dpb_size_margin;
				}
			}
		}

		dev_dbg(core->dev,
			"H.264 DPB final: dpb=%u max_buffers=%u -> requesting %u\n",
			dpb, sess->fmt_out->max_buffers,
			min(dpb, (u32)sess->fmt_out->max_buffers));
		dpb = min(dpb, (u32)sess->fmt_out->max_buffers);
	}

	/*
	 * The first SPS since the firmware started, for the size that the
	 * client knows: nothing to deliver first, and no slots in use.
	 */
	if (!sess->streamon_cap ||
	    (!h264->ref_vaddr &&
	     codec_h264_same_size(sess, frame_width, frame_height,
				  coded_width, coded_height))) {
		amvdec_src_change_cropped(sess, frame_width, frame_height,
					  coded_width, coded_height, dpb);
		return;
	}

	mutex_lock(&h264->drc_lock);
	h264->drc_width = frame_width;
	h264->drc_height = frame_height;
	h264->drc_coded_width = coded_width;
	h264->drc_coded_height = coded_height;
	h264->drc_dpb_size = dpb;
	h264->drc_queued = U32_MAX;
	WRITE_ONCE(h264->drc_state, H264_DRC_FLUSH);
	mutex_unlock(&h264->drc_lock);
	codec_h264_drc_step(sess);
}

/*
 * The bitstream offset is split in half in 2 different registers.
 * Fetch its MSB here, which location depends on the frame number.
 *
 * AV_SCRATCH_A..C pack two 16-bit offset MSBs per register:
 *   [31:16] = MSB for odd-numbered frame in the pair
 *   [15:0]  = MSB for even-numbered frame (shifted up to [31:16] on return)
 */
static u32 get_offset_msb(struct amvdec_core *core, int frame_num)
{
	int take_msb = frame_num % 2;
	int reg_offset = (frame_num / 2) * 4;
	u32 offset_msb = amvdec_read_dos(core, AV_SCRATCH_A + reg_offset);

	if (take_msb)
		return offset_msb & 0xffff0000;

	return (offset_msb & 0x0000ffff) << 16;
}

static void codec_h264_frames_ready(struct amvdec_session *sess, u32 status)
{
	struct amvdec_core *core = sess->core;
	int error_count;
	int num_frames;
	int i;

	if (sess->fast_output_enable)
		dev_dbg(core->dev, "H.264 fast output mode: 0x%x\n",
			sess->fast_output_enable);

	error_count = amvdec_read_dos(core, AV_SCRATCH_D);
	num_frames = (status >> NUM_FRAMES_BIT) & NUM_FRAMES_MASK;
	if (error_count) {
		dev_warn(core->dev,
			 "decoder error(s) happened, count %d\n", error_count);
		amvdec_write_dos(core, AV_SCRATCH_D, 0);
	}

	for (i = 0; i < num_frames; i++) {
		u32 frame_status = amvdec_read_dos(core, AV_SCRATCH_1 + i * 4);
		u32 buffer_index = frame_status & BUF_IDX_MASK;
		u32 pic_struct = (frame_status >> PIC_STRUCT_BIT) &
				 PIC_STRUCT_MASK;
		u32 offset = (frame_status >> OFFSET_BIT) & OFFSET_MASK;
		u32 field = V4L2_FIELD_NONE;

		/*
		 * A buffer decode error means it was decoded,
		 * but part of the picture will have artifacts.
		 * Typical reason is a temporarily corrupted bitstream.
		 * error_proc_policy bit 0 (send_error_frame_flag) controls
		 * whether error frames are output to userspace or dropped.
		 * BSP vmh264.c: send_error_frame_flag (bit 0).
		 */
		if (frame_status & ERROR_FLAG) {
			dev_dbg(core->dev, "Buffer %d decode error\n",
				buffer_index);
			if (!(sess->error_proc_policy & BIT(0))) {
				/* Drop error frame -- return DPB slot to firmware
				 * without delivering the buffer to userspace.
				 * It is the slot that was reported, not a V4L2 index.
				 */
				codec_h264_free_slot(core, buffer_index);
				continue;
			}
		}

		if (pic_struct == PIC_TOP_BOT)
			field = V4L2_FIELD_INTERLACED_TB;
		else if (pic_struct == PIC_BOT_TOP)
			field = V4L2_FIELD_INTERLACED_BT;

		offset |= get_offset_msb(core, i);
		amvdec_dst_buf_done_idx(sess, buffer_index, offset, field);
	}

	/* Frames delivered = progress; reset watchdog */
	{
		struct codec_h264 *h264 = sess->priv;

		codec_h264_start_watchdog(h264);
	}
}

static irqreturn_t codec_h264_threaded_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	u32 status;
	u32 size;
	u8 cmd;

	/* Session was aborted -- skip all firmware interaction.
	 * The firmware may still fire IRQs until vdec_poweroff() halts it
	 * during STREAMOFF.  Without this check, the ISR would re-enter
	 * codec_h264_src_change() or codec_h264_frames_ready() which access
	 * VB2 buffers that may be in teardown.
	 */
	if (READ_ONCE(sess->aborted))
		return IRQ_HANDLED;

	status = amvdec_read_dos(core, AV_SCRATCH_0);
	cmd = status & CMD_MASK;

	switch (cmd) {
	case CMD_SRC_CHANGE:
		/* Another mailbox IRQ while that command still stands. */
		if (((struct codec_h264 *)sess->priv)->drc_state != H264_DRC_NONE)
			break;
		atomic_inc(&core->debugfs.irq.h264_src_change);
		codec_h264_src_change(sess);
		break;
	case CMD_FRAMES_READY:
		atomic_inc(&core->debugfs.irq.h264_frames_ready);
		codec_h264_frames_ready(sess, status);
		/* the firmware waits for the clear of AV_SCRATCH_0 below */
		amvdec_clock_point(core);
		break;
	case CMD_FATAL_ERROR:
		dev_err(core->dev, "H.264 decoder fatal error\n");
		goto abort;
	case CMD_BAD_WIDTH: {
		struct codec_h264 *h264_bw = sess->priv;

		size = (amvdec_read_dos(core, AV_SCRATCH_1) + 1) * 16;
		dev_info(core->dev,
			 "H.264 CMD_BAD_WIDTH: firmware reports width=%u (AV_SCRATCH_1=0x%08x)\n",
			 size, amvdec_read_dos(core, AV_SCRATCH_1));
		/*
		 * At 4096px the firmware may fire BAD_WIDTH instead of
		 * SRC_CHANGE.  If we have SPS dimensions, try to proceed
		 * via the normal src_change path.
		 */
		if (h264_bw && h264_bw->sps_mb_width > 0) {
			dev_info(core->dev,
				 "H.264 CMD_BAD_WIDTH: attempting SPS-based recovery (%ux%u px)\n",
				 h264_bw->sps_mb_width * 16,
				 h264_bw->sps_mb_height * 16);
			codec_h264_src_change(sess);
			/*
			 * codec_h264_src_change() triggers async DPB
			 * reallocation just like CMD_SRC_CHANGE.  Prevent
			 * the AV_SCRATCH_0 clear below from telling the
			 * firmware to continue before canvas/DPB is ready.
			 */
			cmd = CMD_SRC_CHANGE;
			break;
		}
		dev_err(core->dev, "Unsupported video width: %u\n", size);
		goto abort;
	}
	case CMD_BAD_HEIGHT:
		size = (amvdec_read_dos(core, AV_SCRATCH_1) + 1) * 16;
		dev_err(core->dev, "Unsupported video height: %u\n", size);
		goto abort;
	case 3: /* Pre-SRC_CHANGE: firmware requests canvas/DPB setup */
	case 0: /* No command / cleared status */
	case 9: /* Firmware-internal: DPB management complete (no action needed) */
		break;
	default:
		dev_info(core->dev, "Unexpected H264 ISR: %08X\n", cmd);
		break;
	}

	if (cmd && cmd != CMD_SRC_CHANGE)
		amvdec_write_dos(core, AV_SCRATCH_0, 0);

	/* Decoder has some SEI data for us ; ignore */
	if (amvdec_read_dos(core, AV_SCRATCH_J) & SEI_DATA_READY)
		amvdec_write_dos(core, AV_SCRATCH_J, 0);

	return IRQ_HANDLED;
abort:
	amvdec_abort(sess);
	return IRQ_HANDLED;
}

static irqreturn_t codec_h264_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	amvdec_write_dos(core, ASSIST_MBOX1_CLR_REG, 1);

	return IRQ_WAKE_THREAD;
}

/* The read pointer moves with the bitstream, MBY_MBX with the macroblocks. */
static u64 codec_h264_drain_position(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	return (u64)amvdec_read_dos(core, VLD_MEM_VIFIFO_RP) << 32 |
	       amvdec_read_dos(core, MBY_MBX);
}

/*
 * More than the EOS sequence in the VIFIFO, or not fed to it yet, or a new
 * sequence that waits for the old one to be delivered.
 */
static bool codec_h264_drain_input_left(struct amvdec_session *sess)
{
	struct codec_h264 *h264 = sess->priv;

	if (READ_ONCE(h264->at_end))
		return false;

	/*
	 * An earlier drain halted the firmware and no input came since: only
	 * EOS sequences are in the VIFIFO, and nothing reads them.
	 */
	if (READ_ONCE(sess->firmware_halted) && !READ_ONCE(sess->eos_pending) &&
	    atomic_read(&sess->esparser_queued_bufs) <= 0)
		return false;

	return READ_ONCE(sess->eos_pending) ||
	       READ_ONCE(h264->drc_state) != H264_DRC_NONE ||
	       amvdec_read_dos(sess->core, VLD_MEM_VIFIFO_LEVEL) >
	       H264_HARVEST_VIFIFO_MAX;
}

static bool codec_h264_drain_needs_client(struct amvdec_session *sess)
{
	struct codec_h264 *h264 = sess->priv;
	struct amvdec_core *core = sess->core;

	/* The firmware waits at a new SPS, see codec_h264_drc_step(). */
	if (READ_ONCE(h264->drc_state) == H264_DRC_FLUSH)
		return true;

	/* At the end of the input the firmware parks in the same place. */
	return codec_h264_drain_input_left(sess) &&
	       codec_h264_needs_client_buf(sess, core,
					   amvdec_read_dos(core, MBY_MBX));
}

static bool codec_h264_waits_for_client(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;

	return sess->priv &&
	       codec_h264_needs_client_buf(sess, core,
					   amvdec_read_dos(core, MBY_MBX));
}

/*
 * codec_h264_drain_finalize() - close the drain sequence so the LAST sentinel
 * is never queued while esparser_queued_bufs is still positive.
 *
 * Half of the KI-VDEC-ARCH-001 pattern (see codec_vp9_drain_finalize): close
 * the counter, but do NOT touch the engine.  For H.264 the residual positive
 * count at the end of vdec_drain_work's full sequence was measured (kce1) as
 * the KI-091 completion-signal wedge: the firmware decodes the tail pictures
 * but the stale SRAM pending-output counter suppresses CMD_FRAMES_READY, so no
 * ISR ever decrements the counter for the frames held at EOS.  That is a
 * signalling defect, not a firmware-spin defect, so the counter closure alone
 * is what the tail needs -- exactly the convention codec_mpeg12.c and
 * codec_mpeg4.c already use.
 *
 * The HALT half (h264_drain_halt, default on): last, halt the firmware with
 * amvdec_vdec1_halt_firmware() and set sess->firmware_halted, so the session
 * ends neither aborted nor with the engine running parked at the last MB while
 * the client reclaims its CAPTURE buffers (KI-152).  firmware_halted holds off
 * the framework no-IRQ watchdog and this codec's stall timer; vdec.c starts a
 * halted VDEC_1 session over, once new input is queued, because the halted
 * firmware reads no more of it (KI-195, vdec_restart_drained()); never with
 * amvdec_hevc_restart_firmware(), which pokes HEVC registers on a legacy-engine
 * session (the kce5 SIGSEGV/panic).
 *
 * Order: harvest BEFORE closing the counter (the engine is still claimed here,
 * and amvdec_dst_buf_done_idx() decrements it for a delivered frame).  The
 * harvest is one-shot through h264->held_frame_harvested, the same guard the
 * KI-091 50 ms stall timer uses, so a late ISR cannot deliver twice.  On an
 * aborted session the watchdog already halted the firmware and the DOS domain
 * may be powered down mid-teardown (KI-121/KI-135 gated-DOS-bus class), so
 * read no registers there -- only close.
 */
static void codec_h264_drain_finalize(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_h264 *h264 = sess->priv;

	if (!READ_ONCE(sess->aborted)) {
		if (!h264->held_frame_harvested) {
			u32 mby_mbx = amvdec_read_dos(core, MBY_MBX);

			/* No timestamp left: nothing withheld (see the timer). */
			if (codec_h264_frame_done_no_signal(h264, core,
							    mby_mbx) &&
			    amvdec_drop_stale_ts(sess) > 0) {
				int fw_idx = codec_h264_harvest_held_frame(h264,
									   core,
									   sess);

				if (fw_idx >= 0) {
					h264->held_frame_harvested = true;
					dev_warn(core->dev,
						 "H.264 KI-091 drain_finalize: firmware still silent at last MB (MBY_MBX=0x%04x); harvesting recon buffer fw_idx=%d vb2=%u\n",
						 mby_mbx & 0xffff, fw_idx,
						 sess->fw_idx_to_vb2_idx[fw_idx]);
					amvdec_dst_buf_done_idx(sess, fw_idx,
								-1,
								V4L2_FIELD_NONE);
				}
			}
		}
	}

	if (atomic_read(&sess->esparser_queued_bufs) > 0) {
		dev_warn(core->dev,
			 "H.264 KI-091 drain_finalize: %d input buffer(s) still counted after drain, forcing to 0 (tail pictures decoded but never signalled)\n",
			 atomic_read(&sess->esparser_queued_bufs));
		atomic_set(&sess->esparser_queued_bufs, 0);
		wake_up(&sess->esparser_queue_done_wq);
	}

	if (h264_drain_halt && !READ_ONCE(sess->aborted) &&
	    !sess->firmware_halted) {
		amvdec_vdec1_halt_firmware(core);
		sess->firmware_halted = 1;
		dev_dbg(core->dev, "H.264 drain_finalize: firmware halted\n");
	}
}

struct amvdec_codec_ops codec_h264_ops = {
	.start = codec_h264_start,
	.stop = codec_h264_stop,
	.drain_finalize = codec_h264_drain_finalize,
	.seek_restarts = true,
	.replay_input = true,
	.drain_position = codec_h264_drain_position,
	.drain_input_left = codec_h264_drain_input_left,
	.drain_needs_client = codec_h264_drain_needs_client,
	.waits_for_client = codec_h264_waits_for_client,
	.load_extended_firmware = codec_h264_load_extended_firmware,
	.pre_queue = codec_h264_pre_queue,
	.isr = codec_h264_isr,
	.threaded_isr = codec_h264_threaded_isr,
	.can_recycle = codec_h264_can_recycle,
	.recycle = codec_h264_recycle,
	.recycle_slot = codec_h264_free_slot,
	.capture_stop = codec_h264_capture_stop,
	.eos_sequence = codec_h264_eos_sequence,
	.eos_queued = codec_h264_eos_queued,
	.resume = codec_h264_resume,
};

static int __init codec_h264_mod_init(void)
{
	return amvdec_register_codec(V4L2_PIX_FMT_H264, &codec_h264_ops);
}

static void __exit codec_h264_mod_exit(void)
{
	amvdec_unregister_codec(V4L2_PIX_FMT_H264, &codec_h264_ops);
}

module_init(codec_h264_mod_init);
module_exit(codec_h264_mod_exit);
MODULE_DESCRIPTION("Meson VDEC H.264 codec");
MODULE_LICENSE("GPL");
