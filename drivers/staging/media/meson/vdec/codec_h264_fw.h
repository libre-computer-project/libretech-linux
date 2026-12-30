/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * H.264 firmware known-versions table -- declarations.
 */

#ifndef __CODEC_H264_FW_H_
#define __CODEC_H264_FW_H_

#include "vdec.h"

/* Quirk bits for struct amvdec_fw_version.quirks in H.264 firmware table. */
/* LC firmware family (vs BSP). Set on every LC entry. */
#define AMVDEC_FW_QUIRK_H264_LC		BIT(0)
/*
 * skeleton (boot-up + overlay stub only; no codec body). Driver MUST
 * refuse M4 decode flow when this bit is set -- skeleton cannot decode
 * frames. M3 stage-1 stub tests tolerate it.
 */
#define AMVDEC_FW_QUIRK_H264_LC_SKELETON	BIT(1)

/* Number of entries in h264_fw_versions[]
 * - 4 BSP entries (gxbb / gxl / gxm / g12a)
 * - 2 LC skeleton v0 entries (post-R1, 2026-04-22): GXL + G12B/SM1
 * - 2 LC M4.1.1 skeleton entries (2026-04-23): GXL + G12B/SM1
 * - 2 LC M4.1.2 program_vld entries (2026-04-24): GXL + G12B/SM1
 * - 2 LC M4.1.3 init_picture+iqidct entries (2026-04-24): GXL + G12B/SM1
 * - 2 LC M4.1.4 program_mc entries (2026-04-24): GXL + G12B/SM1
 * - 2 LC M4.1.5 program_dblk entries (2026-04-24): GXL + G12B/SM1
 * - 2 LC M4.1.6 kick+wait+drain entries (2026-04-24): GXL + G12B/SM1
 * - 2 LC M4.1.5b L1+output entries (2026-04-24): GXL + G12B/SM1
 * - 2 LC M4.1.7a kick-gate entries (2026-04-24): GXL + G12B/SM1
 * - 2 LC M4.1.7-instr entries (2026-04-25): GXL + G12B/SM1
 * - 2 LC M4.1.7-bit-skip entries (2026-04-25): GXL + G12B/SM1
 * - 2 LC v1 production entries (2026-12-11, febaa1167): GXL + G12B/SM1
 * - 2 LC v1.1 production entries (2026-12-13, 3eaa26e): GXL + G12B/SM1
 * - 2 LC v1.2 production entries (2026-12-14, 0917439): GXL + G12B/SM1
 * - 2 LC v1.3 production entries (2026-12-14, 63250cb): GXL + G12B/SM1
 * - 1 LC v1.4 production entry (2026-12-14, 0e1752b): SM1 idc=1 fix
 * - 3 LC v1.5 production entries (2026-12-14, 938d9f9): GXL/G12B/SM1 field/PAFF
 * - 3 LC v1.6 production entries (2026-12-15, 460c0ca): GXL/G12B/SM1 MC_OMDN_MB_XY + MDEC_PIC_DC_STATUS drain
 * - 3 LC v1.7 production entries (2026-12-15, 3c47251): GXL/G12B/SM1 PMV3_Y bit 2 (frame_mbs_only) PAFF fix
 * - 3 LC v1.8 production entries (2026-12-15, ffc7dc0): GXL/G12B/SM1 MBAFF support (SM1 JVT-AVC_V1 97/135)
 * - 3 LC v1.9 production entries (2026-12-15, 3cfe51f): GXL/G12B/SM1 MBAFF I-wait + mid-row F_CODE + mixed-slice [0xa9] (SM1 JVT-AVC_V1 128/135 batch, 129/135 total)
 * - 3 LC v1.10 production entries (2026-12-15): GXL/G12B/SM1 monochrome M4_CONTROL_REG bit 3 (SM1 JVT-FR-EXT 46/69 single-batch = 100% 8-bit 4:2:0+4:0:0)
 * - 1 LC v1.11 production entry (2026-12-16, 7ca8f1c): SM1 stock DBLK_CTRL width value (GXL/G12B binaries unchanged)
 * - 1 LC v1.12 production entry (2026-12-16, 43430d3): GXL keeps the VIFIFO ring across the per-picture VLD reset
 * - 1 LC v1.13 production entry (2026-12-17, 529719b): G12B keeps the driver's VIFIFO ring on the first slice
 * - 1 LC v1.14 production entry (2026-12-19, 0114fd3): G12B deblocker drain before every MBAFF MB
 * - 2 LC v1.15 production entries (2026-12-21, 6ee2c7b): GXL/G12B per-MB marks dropped, idle DC/AC entry fast return, I-slice end wait skipped
 * - 2 LC v1.16 production entries (2026-12-22, 20288ff): GXL/G12B DC/AC handler line 4 closed on I slices, workspace base kept in a register
 * - 2 LC v1.17 production entries (2026-12-22, d02d4bd): GXL/G12B P-slice DC_SCALER word computed in the previous MB's gate wait
 * - 1 LC v1.17 SM1 production entry (2026-12-22, 19fc4df): VIFIFO ring kept across the first wrap, plus the v1.16/v1.17 MB-loop changes
 * - 1 LC v1.18 production entry (2026-12-25, cd0d352): GXL deblocker drain before every MBAFF MB
 *
 * Each LC M4.1.x iteration adds 2 more entries (one per binary
 * family).  The LC-permissive carve-out in amvdec_fw_identify()
 * means missing entries warn-and-load (don't refuse), but the table
 * is still the source of truth for known-LC quirk dispatch.
 */
#define H264_FW_VERSIONS_COUNT 71

extern const struct amvdec_fw_version h264_fw_versions[];
extern const size_t h264_fw_versions_count;

#endif
