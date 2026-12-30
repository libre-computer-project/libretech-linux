// SPDX-License-Identifier: GPL-2.0+
/*
 * Firmware identification for the Amlogic codec drivers (meson-vdec, wave420l):
 * match a firmware image by size and SHA256 against a known-versions table.
 * See <media/amlogic-fw-id.h> for the return-value contract.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/string.h>
#include <crypto/sha2.h>
#include <media/amlogic-fw-id.h>

const struct amvdec_fw_version *
amvdec_fw_identify(struct device *dev, const char *fwname,
		   const u8 *data, size_t size,
		   const struct amvdec_fw_version *table, size_t n)
{
	u8 digest[SHA256_DIGEST_SIZE];
	const struct amvdec_fw_version *match = NULL;
	const struct amvdec_fw_version *latest = NULL;
	size_t i;

	sha256(data, size, digest);

	if (!table || !n) {
		dev_info(dev,
			 "meson-vdec fw: %s size=%zu sha256=%02x%02x%02x%02x%02x%02x%02x%02x (no version table)\n",
			 fwname, size,
			 digest[0], digest[1], digest[2], digest[3],
			 digest[4], digest[5], digest[6], digest[7]);
		return NULL;
	}

	for (i = 0; i < n; i++) {
		if (table[i].size == size &&
		    memcmp(table[i].sha256, digest, SHA256_DIGEST_SIZE) == 0) {
			match = &table[i];
			break;
		}
		if (table[i].latest)
			latest = &table[i];
	}

	if (!match) {
		/*
		 * Static-vs-dynamic firmware split:
		 *
		 * BSP / upstream firmware (filename does NOT start with `lc_`,
		 * e.g. `gxl_h264.bin`, `g12a_hevc_mmu.bin`) ships from
		 * linux-firmware or vendor BSP releases.  SHAs are static --
		 * a hash miss means the operator loaded the wrong file or a
		 * fuzzed binary, so refuse to load and force them to verify
		 * the firmware catalog.
		 *
		 * LC stateless firmware (filename starts with `lc_`,
		 * e.g. `lc_sm1_h264.bin`, `lc_sm1_vdec1.bin`) is built
		 * fresh from source on every iteration, so its SHA changes per
		 * build: warn and continue with NULL fw_match (no quirks).
		 */
		if (fwname && !strncmp(kbasename(fwname), "lc_", 3)) {
			dev_warn(dev,
				 "meson-vdec fw: %s size=%zu sha256=%02x%02x%02x%02x%02x%02x%02x%02x -- unrecognized LC firmware (dev mode); continuing without quirks; add to fw_versions[] when stable\n",
				 fwname, size,
				 digest[0], digest[1], digest[2], digest[3],
				 digest[4], digest[5], digest[6], digest[7]);
			return NULL;
		}

		dev_err(dev,
			"meson-vdec fw: %s size=%zu sha256=%02x%02x%02x%02x%02x%02x%02x%02x -- unrecognized firmware, please report\n",
			fwname, size,
			digest[0], digest[1], digest[2], digest[3],
			digest[4], digest[5], digest[6], digest[7]);
		dev_err(dev,
			"meson-vdec fw: %s refusing to load unrecognized firmware\n",
			fwname);
		return ERR_PTR(-ENOENT);
	}

	dev_info(dev,
		 "meson-vdec fw: %s label=\"%s\" provenance=\"%s\" size=%zu sha256=%02x%02x%02x%02x%02x%02x%02x%02x quirks=0x%x\n",
		 fwname, match->label, match->provenance, match->size,
		 digest[0], digest[1], digest[2], digest[3],
		 digest[4], digest[5], digest[6], digest[7],
		 match->quirks);

	if (!match->latest && latest) {
		dev_warn(dev,
			 "meson-vdec fw: %s WARNING: firmware is not latest (label=\"%s\", latest=\"%s\"); update linux-firmware for bug fixes\n",
			 fwname, match->label, latest->label);
	}

	return match;
}
EXPORT_SYMBOL_GPL(amvdec_fw_identify);

MODULE_DESCRIPTION("Amlogic codec firmware identification");
MODULE_LICENSE("GPL");
