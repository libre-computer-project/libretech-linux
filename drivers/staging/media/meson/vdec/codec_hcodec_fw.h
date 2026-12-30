/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * HCODEC encoder firmware known-versions table -- declarations.
 *
 * Covers the HCODEC engine firmware variants:
 *   - gxl_h264_enc.bin   (GXL H.264 encoder)
 *   - ga_h264_enc_cabac.bin (G12A+ H.264 encoder, CABAC)
 *   - gxl_jpeg_enc.bin   (all SoCs, JPEG encoder)
 *   - lc_{gxl,g12b,sm1}_h264_enc.bin (Libre Computer's H.264 encoder)
 */

#ifndef __CODEC_HCODEC_FW_H_
#define __CODEC_HCODEC_FW_H_

#include "vdec.h"

/*
 * Quirk bits for struct amvdec_fw_version.quirks in HCODEC firmware table.
 * Bit 0: gxl_h264_enc.bin starves the intra estimator's top-info FIFO at a
 *        window or row boundary and freezes on dense intra frames; the
 *        driver patches the image at load (hcodec_fw_patch_top_pad()).
 */
#define AMVDEC_FW_QUIRK_HCODEC_GXL_TOP_PAD  BIT(0)

/* Number of entries in hcodec_fw_versions[] */
#define HCODEC_FW_VERSIONS_COUNT 5

extern const struct amvdec_fw_version hcodec_fw_versions[];
extern const size_t hcodec_fw_versions_count;

#endif /* __CODEC_HCODEC_FW_H_ */
