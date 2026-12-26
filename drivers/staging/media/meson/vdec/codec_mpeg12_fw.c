// SPDX-License-Identifier: GPL-2.0+
/*
 * MPEG-1/2 firmware known-versions table.
 *
 * Each entry covers one known MPEG-1/2 firmware binary identified by
 * SHA256 + size.  The .quirks field uses the AMVDEC_FW_QUIRK_MPEG12_*
 * bits defined in codec_mpeg12_fw.h.
 *
 * SHA256 values verified on 2026-04-16 against deployed NFS rootfs
 * (board 8abde1aa5c2c, /lib/firmware/meson/vdec/).
 *
 * MPEG-1/2 uses the VDEC_1 engine.  One binary covers all supported SoCs:
 *   gxl_mpeg12.bin  -- GXL/GXM/G12A/G12B/SM1/GXBB (single shared binary)
 */

#include <linux/build_bug.h>
#include "codec_mpeg12_fw.h"
#include "vdec_helpers.h"

const struct amvdec_fw_version mpeg12_fw_versions[] = {
	{
		/* gxl_mpeg12.bin: deployed on all supported SoCs.
		 * Single binary shared across GXL/GXM/G12A/G12B/SM1/GXBB.
		 */
		.label = "BSP (gxl_mpeg12.bin 16K)",
		.provenance = "Amlogic BSP, firmware-amlogic dpkg",
		.size = 16384,
		.sha256 = { 0x4a, 0x85, 0x13, 0x02, 0x78, 0x5a, 0x48, 0xe8,
			    0x4c, 0xb8, 0x46, 0xe5, 0xe9, 0x74, 0xa4, 0xf5,
			    0x1a, 0x4c, 0xa8, 0x7c, 0x52, 0xd9, 0x61, 0xaa,
			    0xb4, 0x30, 0x7b, 0x1c, 0x91, 0xda, 0xf2, 0xb2 },
		.quirks = 0,
		.latest = true,
	},
	{
		/* lc_{gxl,g12b,sm1}_mpeg2.bin v1.0 (4a86cb2): Libre Computer
		 * native stateless MPEG-1/2 VDEC_1 firmware (zero-copy direct
		 * canvas + VIFIFO DMA).
		 */
		.label = "LC stateless (lc_*_mpeg2.bin 16K v1.0)",
		.provenance = "Libre Computer codec-amlogic-stateless lc_mpeg2.S @ 4a86cb2",
		.size = 16384,
		.sha256 = { 0xe5, 0xb1, 0x4d, 0x9e, 0x5f, 0x76, 0x75, 0xaf,
			    0x16, 0xa0, 0x45, 0x65, 0x4b, 0x47, 0xdb, 0x1d,
			    0x3c, 0x10, 0x16, 0x91, 0xf9, 0x64, 0x1c, 0x39,
			    0xa6, 0x3e, 0x80, 0xe8, 0x8c, 0x83, 0xbf, 0x5a },
		.quirks = 0,
		.latest = false,
	},
	{
		/* lc_{gxl,g12b,sm1}_mpeg2.bin v1.1 (0a78059): full
		 * MC_OMDN_MB_XY[15:0] (x and y) drain before mc_arm reset.
		 */
		.label = "LC stateless (lc_*_mpeg2.bin 16K v1.1)",
		.provenance = "Libre Computer codec-amlogic-stateless lc_mpeg2.S @ 0a78059",
		.size = 16384,
		.sha256 = { 0x5a, 0xca, 0x7f, 0xc5, 0xc3, 0x61, 0xb3, 0x6b,
			    0xbe, 0x8e, 0xba, 0x27, 0x6a, 0xb9, 0x39, 0x2a,
			    0xa5, 0x24, 0xc2, 0x93, 0xc2, 0xd3, 0xde, 0x20,
			    0xc6, 0xda, 0x0a, 0x36, 0x8c, 0x5e, 0x18, 0xff },
		.quirks = 0,
		.latest = false,
	},
	{
		/* lc_{gxl,g12b,sm1}_mpeg2.bin v1.2 (0b5cf28): field-picture
		 * MC_PIC_W_H full-frame height + MCRCC_CTL2 2nd-field P-pic
		 * + frame_pred_frame_dct pb_dct_done skip.
		 */
		.label = "LC stateless (lc_*_mpeg2.bin 16K v1.2)",
		.provenance = "Libre Computer codec-amlogic-stateless lc_mpeg2.S @ 0b5cf28",
		.size = 16384,
		.sha256 = { 0x50, 0xcb, 0xce, 0x39, 0x60, 0xdb, 0xd2, 0xff,
			    0x5c, 0x10, 0x0a, 0x4f, 0x36, 0xcd, 0x75, 0xa3,
			    0xd0, 0x8c, 0x44, 0x7c, 0xba, 0xc3, 0xc1, 0xa4,
			    0xa3, 0x47, 0x0d, 0xf5, 0x84, 0x6b, 0x13, 0x1c },
		.quirks = 0,
		.latest = false,
	},
	{
		/* lc_{gxl,g12b,sm1}_mpeg2.bin v1.3 (2452e15): 1x1 MB (16x16)
		 * frame_done drain fix unlocking MPEG-1 ccm1 (129/129 bit-exact).
		 */
		.label = "LC stateless (lc_*_mpeg2.bin 16K v1.3)",
		.provenance = "Libre Computer codec-amlogic-stateless lc_mpeg2.S @ 2452e15",
		.size = 16384,
		.sha256 = { 0xc9, 0xb5, 0x2f, 0xbc, 0x39, 0x46, 0x90, 0x31,
			    0xe2, 0x01, 0xa7, 0xc2, 0xd6, 0xf5, 0x3b, 0x23,
			    0x46, 0xbf, 0xb7, 0xd4, 0xef, 0xe9, 0xdd, 0x83,
			    0x41, 0x05, 0xee, 0xfa, 0xb0, 0x1f, 0x45, 0x89 },
		.quirks = 0,
		.latest = true,
	},
};
const size_t mpeg12_fw_versions_count = ARRAY_SIZE(mpeg12_fw_versions);

/* Catch mismatches between codec_mpeg12_fw.h define and actual table size */
static_assert(ARRAY_SIZE(mpeg12_fw_versions) == MPEG12_FW_VERSIONS_COUNT,
	      "MPEG12_FW_VERSIONS_COUNT in codec_mpeg12_fw.h doesn't match mpeg12_fw_versions[] size");
