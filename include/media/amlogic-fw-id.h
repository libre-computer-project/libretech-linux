/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Firmware identification for the Amlogic codec drivers: a firmware image is
 * matched by size and SHA256 against a per-codec table of known versions.
 *
 * Shared by the meson-vdec staging driver and the wave420l encoder, which
 * also drives the Wave420L in the Rockchip RK3328, so it lives outside
 * staging (module amlogic-fw-id).
 */

#ifndef __MEDIA_AMLOGIC_FW_ID_H_
#define __MEDIA_AMLOGIC_FW_ID_H_

#include <linux/types.h>

struct device;

/**
 * struct amvdec_fw_version - identity + quirks for one known firmware binary
 * @label: human-readable identifier (e.g. "BSP V2603 V2.5")
 * @provenance: upstream commit or BSP release string
 * @size: expected byte size of the firmware
 * @sha256: full 32-byte SHA256 of the firmware
 * @quirks: codec-specific bitmask (each codec defines its own bits)
 * @latest: true on the newest entry for this firmware file
 */
struct amvdec_fw_version {
	const char *label;
	const char *provenance;
	size_t size;
	u8 sha256[32];
	u32 quirks;
	bool latest;
};

/**
 * amvdec_fw_identify - Compute SHA256 of a firmware buffer and look it up.
 *
 * @dev: device for dev_err/dev_info/dev_warn logging
 * @fwname: firmware file name (for log messages; ALSO used for the
 *          static-vs-dynamic firmware split -- see "Return values").
 * @data: firmware buffer
 * @size: buffer size in bytes
 * @table: per-codec known-versions table (may be NULL)
 * @n: number of entries in @table
 *
 * Logs the computed SHA256 + size.  If @table is non-NULL, searches for a
 * matching entry (size + full SHA256).  If matched, logs the label and any
 * "not latest" warning.
 *
 * Return values:
 *   valid pointer  -- @table non-NULL and hash matched an entry; caller
 *                     continues and sets sess->fw_match = match.
 *   NULL           -- @table was NULL or empty (unwired codec, backward
 *                     compat), OR @table non-NULL but hash not found AND
 *                     @fwname starts with "lc_" (dynamic LC firmware
 *                     dev mode -- warn-and-load).  Caller continues with
 *                     no quirks dispatch.
 *   ERR_PTR(-ENOENT) -- @table non-NULL, hash not found, AND @fwname does
 *                     NOT start with "lc_" (static BSP / upstream
 *                     firmware -- the only legitimate hash misses are
 *                     operator error or fuzzed binaries).  Caller MUST
 *                     refuse to load (check with IS_ERR()).
 *
 * Static-vs-dynamic split:
 *   - BSP / upstream firmware (gxl_h264.bin, g12a_hevc_mmu.bin, etc.):
 *     SHAs are static; ship from linux-firmware or vendor BSP. Refuse
 *     unknown SHAs to force operator verification.
 *   - LC stateless firmware (lc_<plat>_<codec>.bin): built fresh
 *     from source on every iteration; SHA changes per build.  Warn-
 *     and-load with NULL fw_match (no quirks).
 */
const struct amvdec_fw_version *
amvdec_fw_identify(struct device *dev, const char *fwname,
		   const u8 *data, size_t size,
		   const struct amvdec_fw_version *table, size_t n);

#endif /* __MEDIA_AMLOGIC_FW_ID_H_ */
