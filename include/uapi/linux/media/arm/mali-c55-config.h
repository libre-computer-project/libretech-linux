/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * ARM Mali-C55 ISP Driver - Userspace API
 *
 * Copyright (C) 2023 Ideas on Board Oy
 */

#ifndef __UAPI_MALI_C55_CONFIG_H
#define __UAPI_MALI_C55_CONFIG_H

#include <linux/types.h>
#include <linux/v4l2-controls.h>
#include <linux/media/v4l2-isp.h>

#define V4L2_CID_MALI_C55_CAPABILITIES	(V4L2_CID_USER_MALI_C55_BASE + 0x0)
#define MALI_C55_GPS_PONG		(1U << 0)
#define MALI_C55_GPS_WDR		(1U << 1)
#define MALI_C55_GPS_COMPRESSION	(1U << 2)
#define MALI_C55_GPS_TEMPER		(1U << 3)
#define MALI_C55_GPS_SINTER_LITE	(1U << 4)
#define MALI_C55_GPS_SINTER		(1U << 5)
#define MALI_C55_GPS_IRIDIX_LTM		(1U << 6)
#define MALI_C55_GPS_IRIDIX_GTM		(1U << 7)
#define MALI_C55_GPS_CNR		(1U << 8)
#define MALI_C55_GPS_FRSCALER		(1U << 9)
#define MALI_C55_GPS_DS_PIPE		(1U << 10)

/*
 * Frames are split into zones of almost equal width and height - a zone is a
 * rectangular tile of a frame. The metering blocks within the ISP collect
 * aggregated statistics per zone. A maximum of 15x15 zones can be configured,
 * and so the statistics buffer within the hardware is sized to accommodate
 * that.
 *
 * The utilised number of zones is runtime configurable.
 */
#define MALI_C55_MAX_ZONES	(15 * 15)

/* Number of RGB gamma LUT entries. */
#define MALI_C55_NUM_GAMMA_LUT_ELEMENTS 129

/**
 * struct mali_c55_ae_1024bin_hist - Auto Exposure 1024-bin histogram statistics
 *
 * @bins:	1024 element array of 16-bit pixel counts.
 *
 * The 1024-bin histogram module collects image-global but zone-weighted
 * intensity distributions of pixels in fixed-width bins. The modules can be
 * configured into different "plane modes" which affect the contents of the
 * collected statistics. In plane mode 0, pixel intensities are taken regardless
 * of colour plane into a single 1024-bin histogram with a bin width of 4. In
 * plane mode 1, four 256-bin histograms with a bin width of 16 are collected -
 * one for each CFA colour plane. In plane modes 4, 5, 6 and 7 two 512-bin
 * histograms with a bin width of 8 are collected - in each mode one of the
 * colour planes is collected into the first histogram and all the others are
 * combined into the second. The histograms are stored consecutively in the bins
 * array.
 *
 * The 16-bit pixel counts are stored as a 4-bit exponent in the most
 * significant bits followed by a 12-bit mantissa. Conversion to a usable
 * format can be done according to the following pseudo-code::
 *
 *	if (e == 0) {
 *		bin = m * 2;
 *	} else {
 *		bin = (m + 4096) * 2^e
 *	}
 *
 * where
 *	e is the exponent value in range 0..15
 *	m is the mantissa value in range 0..4095
 *
 * The pixels used in calculating the statistics can be masked using three
 * methods:
 *
 * 1. Pixels can be skipped in X and Y directions independently.
 * 2. Minimum/Maximum intensities can be configured
 * 3. Zones can be differentially weighted, including 0 weighted to mask them
 *
 * The data for this histogram can be collected from different tap points in the
 * ISP depending on configuration - after the white balance or digital gain
 * blocks, or immediately after the input crossbar.
 */
struct mali_c55_ae_1024bin_hist {
	__u16 bins[1024];
} __attribute__((packed));

/**
 * struct mali_c55_ae_5bin_hist - Auto Exposure 5-bin histogram statistics
 *
 * @hist0:	16-bit normalised pixel count for the 0th intensity bin
 * @hist1:	16-bit normalised pixel count for the 1st intensity bin
 * @hist3:	16-bit normalised pixel count for the 3rd intensity bin
 * @hist4:	16-bit normalised pixel count for the 4th intensity bin
 *
 * The ISP generates a 5-bin histogram of normalised pixel counts within bins of
 * pixel intensity for each of 225 possible zones within a frame. The centre bin
 * of the histogram for each zone is not available from the hardware and must be
 * calculated by subtracting the values of hist0, hist1, hist3 and hist4 from
 * 0xffff as in the following equation:
 *
 *	hist2 = 0xffff - (hist0 + hist1 + hist3 + hist4)
 */
struct mali_c55_ae_5bin_hist {
	__u16 hist0;
	__u16 hist1;
	__u16 hist3;
	__u16 hist4;
} __attribute__((packed));

/**
 * struct mali_c55_awb_average_ratios - Auto White Balance colour ratios
 *
 * @avg_rg_gr:	Average R/G or G/R ratio in Q4.8 format.
 * @avg_bg_br:	Average B/G or B/R ratio in Q4.8 format.
 * @num_pixels:	The number of pixels used in the AWB calculation
 *
 * The ISP calculates and collects average colour ratios for each zone in an
 * image and stores them in Q4.8 format (the lowest 8 bits are fractional, with
 * bits [11:8] representing the integer). The exact ratios collected (either
 * R/G, B/G or G/R, B/R) are configurable through the parameters buffer. The
 * value of the 4 high bits is undefined.
 */
struct mali_c55_awb_average_ratios {
	__u16 avg_rg_gr;
	__u16 avg_bg_br;
	__u32 num_pixels;
} __attribute__((packed));

/**
 * struct mali_c55_af_statistics - Auto Focus edge and intensity statistics
 *
 * @intensity_stats:	Packed mantissa and exponent value for pixel intensity
 * @edge_stats:		Packed mantissa and exponent values for edge intensity
 *
 * The ISP collects the squared sum of pixel intensities for each zone within a
 * configurable Region of Interest on the frame. Additionally, the same data are
 * collected after being passed through a bandpass filter which removes high and
 * low frequency components - these are referred to as the edge statistics.
 *
 * The intensity and edge statistics for a zone can be used to calculate the
 * contrast information for a zone
 *
 *	C = E2 / I2
 *
 * Where I2 is the intensity statistic for a zone and E2 is the edge statistic
 * for that zone. Optimum focus is reached when C is at its maximum.
 *
 * The intensity and edge statistics are stored packed into a non-standard 16
 * bit floating point format, where the 7 most significant bits represent the
 * exponent and the 9 least significant bits the mantissa. This format can be
 * unpacked with the following pseudocode::
 *
 *	if (e == 0) {
 *		x = m;
 *	} else {
 *		x = 2^e-1 * (m + 2^9)
 *	}
 *
 * where
 *	e is the exponent value in range 0..127
 *	m is the mantissa value in range 0..511
 */
struct mali_c55_af_statistics {
	__u16 intensity_stats;
	__u16 edge_stats;
} __attribute__((packed));

/**
 * struct mali_c55_stats_buffer - 3A statistics for the mali-c55 ISP
 *
 * @ae_1024bin_hist:		1024-bin frame-global pixel intensity histogram
 * @iridix_1024bin_hist:	Post-Iridix block 1024-bin histogram
 * @ae_5bin_hists:		5-bin pixel intensity histograms for AEC
 * @reserved1:			Undefined buffer space
 * @awb_ratios:			Color balance ratios for Auto White Balance
 * @reserved2:			Undefined buffer space
 * @af_statistics:		Pixel intensity statistics for Auto Focus
 * @reserved3:			Undefined buffer space
 *
 * This struct describes the metering statistics space in the Mali-C55 ISP's
 * hardware in its entirety. The space between each defined area is marked as
 * "unknown" and may not be 0, but should not be used. The @ae_5bin_hists,
 * @awb_ratios and @af_statistics members are arrays of statistics per-zone.
 * The zones are arranged in the array in raster order starting from the top
 * left corner of the image.
 */

struct mali_c55_stats_buffer {
	struct mali_c55_ae_1024bin_hist ae_1024bin_hist;
	struct mali_c55_ae_1024bin_hist iridix_1024bin_hist;
	struct mali_c55_ae_5bin_hist ae_5bin_hists[MALI_C55_MAX_ZONES];
	__u32 reserved1[14];
	struct mali_c55_awb_average_ratios awb_ratios[MALI_C55_MAX_ZONES];
	__u32 reserved2[14];
	struct mali_c55_af_statistics af_statistics[MALI_C55_MAX_ZONES];
	__u32 reserved3[15];
} __attribute__((packed));

/**
 * enum mali_c55_param_block_type - Enumeration of Mali-C55 parameter blocks
 *
 * This enumeration defines the types of Mali-C55 parameters block. Each block
 * configures a specific processing block of the Mali-C55 ISP. The block
 * type allows the driver to correctly interpret the parameters block data.
 *
 * It is the responsibility of userspace to correctly set the type of each
 * parameters block.
 *
 * @MALI_C55_PARAM_BLOCK_SENSOR_OFFS: Sensor pre-shading black level offset
 * @MALI_C55_PARAM_BLOCK_AEXP_HIST: Auto-exposure 1024-bin histogram
 *				    configuration
 * @MALI_C55_PARAM_BLOCK_AEXP_IHIST: Post-Iridix auto-exposure 1024-bin
 *				     histogram configuration
 * @MALI_C55_PARAM_BLOCK_AEXP_HIST_WEIGHTS: Auto-exposure 1024-bin histogram
 *					    weighting
 * @MALI_C55_PARAM_BLOCK_AEXP_IHIST_WEIGHTS: Post-Iridix auto-exposure 1024-bin
 *					     histogram weighting
 * @MALI_C55_PARAM_BLOCK_DIGITAL_GAIN: Digital gain
 * @MALI_C55_PARAM_BLOCK_AWB_GAINS: Auto-white balance gains
 * @MALI_C55_PARAM_BLOCK_AWB_CONFIG: Auto-white balance statistics config
 * @MALI_C55_PARAM_BLOCK_AWB_GAINS_AEXP: Auto-white balance gains for AEXP-0 tap
 * @MALI_C55_PARAM_MESH_SHADING_CONFIG : Mesh shading tables configuration
 * @MALI_C55_PARAM_MESH_SHADING_SELECTION: Mesh shading table selection
 * @MALI_C55_PARAM_BLOCK_CCM: Colour correction matrix
 * @MALI_C55_PARAM_BLOCK_GAMMA_FR: Gamma gain and offset for FR pipe
 * @MALI_C55_PARAM_BLOCK_GAMMA_DS: Gamma gain and offset for DS pipe
 * @MALI_C55_PARAM_BLOCK_RAW_FRONTEND: Raw frontend green equalisation and
 *				       dynamic defect pixel correction
 * @MALI_C55_PARAM_BLOCK_SINTER: Sinter spatial noise reduction
 * @MALI_C55_PARAM_BLOCK_DEMOSAIC_NP: Demosaic noise profile
 * @MALI_C55_PARAM_BLOCK_IRIDIX: Iridix local tone mapping
 * @MALI_C55_PARAM_BLOCK_CNR: Chroma noise reduction
 * @MALI_C55_PARAM_BLOCK_NONEQU_GAMMA: Non-equally spaced gamma (Amlogic G12B)
 * @MALI_C55_PARAM_BLOCK_PF_CORRECTION: Purple fringe correction (Amlogic G12B)
 * @MALI_C55_PARAM_BLOCK_CA_CORRECTION: Chromatic aberration correction (Amlogic G12B)
 * @MALI_C55_PARAM_BLOCK_LUT3D: 3D colour look-up table (Amlogic G12B)
 * @MALI_C55_PARAM_BLOCK_FR_SHARPEN: Sharpening of the FR pipe
 * @MALI_C55_PARAM_BLOCK_TEMPER: Temper temporal noise reduction
 * @MALI_C55_PARAM_BLOCK_RADIAL_SHADING: Radial lens shading correction
 * @MALI_C55_PARAM_BLOCK_STATIC_DEFECT_PIXELS: Table of known defect pixels
 *					       (Amlogic G12B)
 * @MALI_C55_PARAM_BLOCK_COMPANDING: Square-root companding around the noise
 *				     reduction (Amlogic G12B)
 * @MALI_C55_PARAM_BLOCK_DEMOSAIC: Demosaic (Amlogic G12B)
 */
enum mali_c55_param_block_type {
	MALI_C55_PARAM_BLOCK_SENSOR_OFFS,
	MALI_C55_PARAM_BLOCK_AEXP_HIST,
	MALI_C55_PARAM_BLOCK_AEXP_IHIST,
	MALI_C55_PARAM_BLOCK_AEXP_HIST_WEIGHTS,
	MALI_C55_PARAM_BLOCK_AEXP_IHIST_WEIGHTS,
	MALI_C55_PARAM_BLOCK_DIGITAL_GAIN,
	MALI_C55_PARAM_BLOCK_AWB_GAINS,
	MALI_C55_PARAM_BLOCK_AWB_CONFIG,
	MALI_C55_PARAM_BLOCK_AWB_GAINS_AEXP,
	MALI_C55_PARAM_MESH_SHADING_CONFIG,
	MALI_C55_PARAM_MESH_SHADING_SELECTION,
	MALI_C55_PARAM_BLOCK_CCM,
	MALI_C55_PARAM_BLOCK_GAMMA_FR,
	MALI_C55_PARAM_BLOCK_GAMMA_DS,

	/*
	 * Blocks this kernel adds beyond the upstream set start at 64, so that
	 * the numbers upstream assigns next (14 onward) never collide with
	 * them. The types in between are unassigned and rejected.
	 */
	MALI_C55_PARAM_BLOCK_RAW_FRONTEND = 64,
	MALI_C55_PARAM_BLOCK_SINTER,
	MALI_C55_PARAM_BLOCK_DEMOSAIC_NP,
	MALI_C55_PARAM_BLOCK_IRIDIX,
	MALI_C55_PARAM_BLOCK_CNR,
	MALI_C55_PARAM_BLOCK_NONEQU_GAMMA,
	MALI_C55_PARAM_BLOCK_PF_CORRECTION,
	MALI_C55_PARAM_BLOCK_CA_CORRECTION,
	MALI_C55_PARAM_BLOCK_LUT3D,
	MALI_C55_PARAM_BLOCK_FR_SHARPEN,
	MALI_C55_PARAM_BLOCK_TEMPER,
	MALI_C55_PARAM_BLOCK_RADIAL_SHADING,
	MALI_C55_PARAM_BLOCK_STATIC_DEFECT_PIXELS,
	MALI_C55_PARAM_BLOCK_COMPANDING,
	MALI_C55_PARAM_BLOCK_DEMOSAIC,
};

/**
 * struct mali_c55_params_sensor_off_preshading - offset subtraction for each
 *						  color channel
 *
 * Provides removal of the sensor black level from the sensor data. Separate
 * offsets are provided for each of the four Bayer component color channels
 * which are defaulted to R, Gr, Gb, B.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_SENSOR_OFFS from
 * :c:type:`mali_c55_param_block_type` for this block.
 *
 * @header: The Mali-C55 parameters block header
 * @chan00: Offset for color channel 00 (default: R)
 * @chan01: Offset for color channel 01 (default: Gr)
 * @chan10: Offset for color channel 10 (default: Gb)
 * @chan11: Offset for color channel 11 (default: B)
 */
struct mali_c55_params_sensor_off_preshading {
	struct v4l2_isp_params_block_header header;
	__u32 chan00;
	__u32 chan01;
	__u32 chan10;
	__u32 chan11;
};

/**
 * enum mali_c55_aexp_hist_tap_points - Tap points for the AEXP histogram
 * @MALI_C55_AEXP_HIST_TAP_WB: After static white balance
 * @MALI_C55_AEXP_HIST_TAP_FS: After WDR Frame Stitch
 * @MALI_C55_AEXP_HIST_TAP_TPG: After the test pattern generator
 */
enum mali_c55_aexp_hist_tap_points {
	MALI_C55_AEXP_HIST_TAP_WB = 0,
	MALI_C55_AEXP_HIST_TAP_FS,
	MALI_C55_AEXP_HIST_TAP_TPG,
};

/**
 * enum mali_c55_aexp_skip_x - Horizontal pixel skipping
 * @MALI_C55_AEXP_SKIP_X_EVERY_2ND: Collect every 2nd pixel horizontally
 * @MALI_C55_AEXP_SKIP_X_EVERY_3RD: Collect every 3rd pixel horizontally
 * @MALI_C55_AEXP_SKIP_X_EVERY_4TH: Collect every 4th pixel horizontally
 * @MALI_C55_AEXP_SKIP_X_EVERY_5TH: Collect every 5th pixel horizontally
 * @MALI_C55_AEXP_SKIP_X_EVERY_8TH: Collect every 8th pixel horizontally
 * @MALI_C55_AEXP_SKIP_X_EVERY_9TH: Collect every 9th pixel horizontally
 */
enum mali_c55_aexp_skip_x {
	MALI_C55_AEXP_SKIP_X_EVERY_2ND,
	MALI_C55_AEXP_SKIP_X_EVERY_3RD,
	MALI_C55_AEXP_SKIP_X_EVERY_4TH,
	MALI_C55_AEXP_SKIP_X_EVERY_5TH,
	MALI_C55_AEXP_SKIP_X_EVERY_8TH,
	MALI_C55_AEXP_SKIP_X_EVERY_9TH
};

/**
 * enum mali_c55_aexp_skip_y - Vertical pixel skipping
 * @MALI_C55_AEXP_SKIP_Y_ALL: Collect every single pixel vertically
 * @MALI_C55_AEXP_SKIP_Y_EVERY_2ND: Collect every 2nd pixel vertically
 * @MALI_C55_AEXP_SKIP_Y_EVERY_3RD: Collect every 3rd pixel vertically
 * @MALI_C55_AEXP_SKIP_Y_EVERY_4TH: Collect every 4th pixel vertically
 * @MALI_C55_AEXP_SKIP_Y_EVERY_5TH: Collect every 5th pixel vertically
 * @MALI_C55_AEXP_SKIP_Y_EVERY_8TH: Collect every 8th pixel vertically
 * @MALI_C55_AEXP_SKIP_Y_EVERY_9TH: Collect every 9th pixel vertically
 */
enum mali_c55_aexp_skip_y {
	MALI_C55_AEXP_SKIP_Y_ALL,
	MALI_C55_AEXP_SKIP_Y_EVERY_2ND,
	MALI_C55_AEXP_SKIP_Y_EVERY_3RD,
	MALI_C55_AEXP_SKIP_Y_EVERY_4TH,
	MALI_C55_AEXP_SKIP_Y_EVERY_5TH,
	MALI_C55_AEXP_SKIP_Y_EVERY_8TH,
	MALI_C55_AEXP_SKIP_Y_EVERY_9TH
};

/**
 * enum mali_c55_aexp_row_column_offset - Start from the first or second row or
 *					  column
 * @MALI_C55_AEXP_FIRST_ROW_OR_COL:	Start from the first row / column
 * @MALI_C55_AEXP_SECOND_ROW_OR_COL:	Start from the second row / column
 */
enum mali_c55_aexp_row_column_offset {
	MALI_C55_AEXP_FIRST_ROW_OR_COL = 1,
	MALI_C55_AEXP_SECOND_ROW_OR_COL = 2,
};

/**
 * enum mali_c55_aexp_hist_plane_mode - Mode for the AEXP Histograms
 * @MALI_C55_AEXP_HIST_COMBINED: All color planes in one 1024-bin histogram
 * @MALI_C55_AEXP_HIST_SEPARATE: Each color plane in one 256-bin histogram with a bin width of 16
 * @MALI_C55_AEXP_HIST_FOCUS_00: Top left plane in the first bank, rest in second bank
 * @MALI_C55_AEXP_HIST_FOCUS_01: Top right plane in the first bank, rest in second bank
 * @MALI_C55_AEXP_HIST_FOCUS_10: Bottom left plane in the first bank, rest in second bank
 * @MALI_C55_AEXP_HIST_FOCUS_11: Bottom right plane in the first bank, rest in second bank
 *
 * In the "focus" modes statistics are collected into two 512-bin histograms
 * with a bin width of 8. One colour plane is in the first histogram with the
 * remainder combined into the second. The four options represent which of the
 * four positions in a bayer pattern are the focused plane.
 */
enum mali_c55_aexp_hist_plane_mode {
	MALI_C55_AEXP_HIST_COMBINED = 0,
	MALI_C55_AEXP_HIST_SEPARATE = 1,
	MALI_C55_AEXP_HIST_FOCUS_00 = 4,
	MALI_C55_AEXP_HIST_FOCUS_01 = 5,
	MALI_C55_AEXP_HIST_FOCUS_10 = 6,
	MALI_C55_AEXP_HIST_FOCUS_11 = 7,
};

/**
 * struct mali_c55_params_aexp_hist - configuration for AEXP metering hists
 *
 * This struct allows users to configure the 1024-bin AEXP histograms. Broadly
 * speaking the parameters allow you to mask particular regions of the image and
 * to select different kinds of histogram.
 *
 * The skip_x, offset_x, skip_y and offset_y fields allow users to ignore or
 * mask pixels in the frame by their position relative to the top left pixel.
 * First, the skip_y, offset_x and offset_y fields define which of the pixels
 * within each 2x2 region will be counted in the statistics.
 *
 * If skip_y == 0 then two pixels from each covered region will be counted. If
 * both offset_x and offset_y are zero, then the two left-most pixels in each
 * 2x2 pixel region will be counted. Setting offset_x = 1 will discount the top
 * left pixel and count the top right pixel. Setting offset_y = 1 will discount
 * the bottom left pixel and count the bottom right pixel.
 *
 * If skip_y != 0 then only a single pixel from each region covered by the
 * pattern will be counted. In this case offset_x controls whether the pixel
 * that's counted is in the left (if offset_x == 0) or right (if offset_x == 1)
 * column and offset_y controls whether the pixel that's counted is in the top
 * (if offset_y == 0) or bottom (if offset_y == 1) row.
 *
 * The skip_x and skip_y fields control how the 2x2 pixel region is repeated
 * across the image data. The first instance of the region is always in the top
 * left of the image data. The skip_x field controls how many pixels are ignored
 * in the x direction before the pixel masking region is repeated. The skip_y
 * field controls how many pixels are ignored in the y direction before the
 * pixel masking region is repeated.
 *
 * These fields can be used to reduce the number of pixels counted for the
 * statistics, but it's important to be careful to configure them correctly.
 * Some combinations of values will result in colour components from the input
 * data being ignored entirely, for example in the following configuration:
 *
 * skip_x = 0
 * offset_x = 0
 * skip_y = 0
 * offset_y = 0
 *
 * Only the R and Gb components of RGGB data that was input would be collected.
 * Similarly in the following configuration:
 *
 * skip_x = 0
 * offset_x = 0
 * skip_y = 1
 * offset_y = 1
 *
 * Only the Gb component of RGGB data that was input would be collected. To
 * correct things such that all 4 colour components were included it would be
 * necessary to set the skip_x and skip_y fields in a way that resulted in all
 * four colour components being collected:
 *
 * skip_x = 1
 * offset_x = 0
 * skip_y = 1
 * offset_y = 1
 *
 * header.type should be set to one of either MALI_C55_PARAM_BLOCK_AEXP_HIST or
 * MALI_C55_PARAM_BLOCK_AEXP_IHIST from :c:type:`mali_c55_param_block_type`.
 *
 * @header:		The Mali-C55 parameters block header
 * @skip_x:		Horizontal decimation. See enum mali_c55_aexp_skip_x
 * @offset_x:		Skip the first column, or not. See enum mali_c55_aexp_row_column_offset
 * @skip_y:		Vertical decimation. See enum mali_c55_aexp_skip_y
 * @offset_y:		Skip the first row, or not. See enum mali_c55_aexp_row_column_offset
 * @scale_bottom:	Scale pixels in bottom half of intensity range: 0=1x ,1=2x, 2=4x, 4=8x, 4=16x
 * @scale_top:		scale pixels in top half of intensity range: 0=1x ,1=2x, 2=4x, 4=8x, 4=16x
 * @plane_mode:		Plane separation mode. See enum mali_c55_aexp_hist_plane_mode
 * @tap_point:		Tap point for histogram from enum mali_c55_aexp_hist_tap_points.
 *			This parameter is unused for the post-Iridix Histogram
 */
struct mali_c55_params_aexp_hist {
	struct v4l2_isp_params_block_header header;
	__u8 skip_x;
	__u8 offset_x;
	__u8 skip_y;
	__u8 offset_y;
	__u8 scale_bottom;
	__u8 scale_top;
	__u8 plane_mode;
	__u8 tap_point;
};

/**
 * struct mali_c55_params_aexp_weights - Array of weights for AEXP metering
 *
 * This struct allows users to configure the weighting for both of the 1024-bin
 * AEXP histograms. The pixel data collected for each zone is multiplied by the
 * corresponding weight from this array, which may be zero if the intention is
 * to mask off the zone entirely.
 *
 * header.type should be set to one of either MALI_C55_PARAM_BLOCK_AEXP_HIST_WEIGHTS
 * or MALI_C55_PARAM_BLOCK_AEXP_IHIST_WEIGHTS from :c:type:`mali_c55_param_block_type`.
 *
 * @header:		The Mali-C55 parameters block header
 * @nodes_used_horiz:	Number of active zones horizontally [0..15]
 * @nodes_used_vert:	Number of active zones vertically [0..15]
 * @zone_weights:	Zone weighting. Index is row*col where 0,0 is the top
 *			left zone continuing in raster order. Each zone can be
 *			weighted in the range [0..15]. The number of rows and
 *			columns is defined by @nodes_used_vert and
 *			@nodes_used_horiz
 */
struct mali_c55_params_aexp_weights {
	struct v4l2_isp_params_block_header header;
	__u8 nodes_used_horiz;
	__u8 nodes_used_vert;
	__u8 zone_weights[MALI_C55_MAX_ZONES];
};

/**
 * struct mali_c55_params_digital_gain - Digital gain value
 *
 * This struct carries a digital gain value to set in the ISP.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_DIGITAL_GAIN from
 * :c:type:`mali_c55_param_block_type` for this block.
 *
 * @header:	The Mali-C55 parameters block header
 * @gain:	The digital gain value to apply, in Q5.8 format.
 */
struct mali_c55_params_digital_gain {
	struct v4l2_isp_params_block_header header;
	__u16 gain;
};

/**
 * enum mali_c55_awb_stats_mode - Statistics mode for AWB
 * @MALI_C55_AWB_MODE_GRBR: Statistics collected as Green/Red and Blue/Red ratios
 * @MALI_C55_AWB_MODE_RGBG: Statistics collected as Red/Green and Blue/Green ratios
 */
enum mali_c55_awb_stats_mode {
	MALI_C55_AWB_MODE_GRBR = 0,
	MALI_C55_AWB_MODE_RGBG,
};

/**
 * struct mali_c55_params_awb_gains - Gain settings for auto white balance
 *
 * This struct allows users to configure the gains for auto-white balance. There
 * are four gain settings corresponding to each colour channel in the bayer
 * domain. Although named generically, the association between the gain applied
 * and the colour channel is done automatically within the ISP depending on the
 * input format, and so the following mapping always holds true::
 *
 *	gain00 = R
 *	gain01 = Gr
 *	gain10 = Gb
 *	gain11 = B
 *
 * All of the gains are stored in Q4.8 format.
 *
 * header.type should be set to one of either MALI_C55_PARAM_BLOCK_AWB_GAINS or
 * MALI_C55_PARAM_BLOCK_AWB_GAINS_AEXP from :c:type:`mali_c55_param_block_type`.
 *
 * @header:	The Mali-C55 parameters block header
 * @gain00:	Multiplier for colour channel 00
 * @gain01:	Multiplier for colour channel 01
 * @gain10:	Multiplier for colour channel 10
 * @gain11:	Multiplier for colour channel 11
 */
struct mali_c55_params_awb_gains {
	struct v4l2_isp_params_block_header header;
	__u16 gain00;
	__u16 gain01;
	__u16 gain10;
	__u16 gain11;
};

/**
 * enum mali_c55_params_awb_tap_points - Tap points for the AWB statistics
 * @MALI_C55_AWB_STATS_TAP_PF: Immediately after the Purple Fringe block
 * @MALI_C55_AWB_STATS_TAP_CNR: Immediately after the CNR block
 */
enum mali_c55_params_awb_tap_points {
	MALI_C55_AWB_STATS_TAP_PF = 0,
	MALI_C55_AWB_STATS_TAP_CNR,
};

/**
 * struct mali_c55_params_awb_config - Stats settings for auto-white balance
 *
 * This struct allows the configuration of the statistics generated for auto
 * white balance. Pixel intensity limits can be set to exclude overly bright or
 * dark regions of an image from the statistics entirely. Colour ratio minima
 * and maxima can be set to discount pixels who's ratios fall outside the
 * defined boundaries; there are two sets of registers to do this - the
 * "min/max" ratios which bound a region and the "high/low" ratios which further
 * trim the upper and lower ratios. For example with the boundaries configured
 * as follows, only pixels whos colour ratios falls into the region marked "A"
 * would be counted::
 *
 *	                                                          cr_high
 *	    2.0 |                                                   |
 *	        |               cb_max --> _________________________v_____
 *	    1.8 |                         |                         \    |
 *	        |                         |                          \   |
 *	    1.6 |                         |                           \  |
 *	        |                         |                            \ |
 *	 c  1.4 |               cb_low -->|\              A             \|<--  cb_high
 *	 b      |                         | \                            |
 *	    1.2 |                         |  \                           |
 *	 r      |                         |   \                          |
 *	 a  1.0 |              cb_min --> |____\_________________________|
 *	 t      |                         ^    ^                         ^
 *	 i  0.8 |                         |    |                         |
 *	 o      |                      cr_min  |                       cr_max
 *	 s  0.6 |                              |
 *	        |                             cr_low
 *	    0.4 |
 *	        |
 *	    0.2 |
 *	        |
 *	    0.0 |_______________________________________________________________
 *	        0.0   0.2   0.4   0.6   0.8   1.0   1.2   1.4   1.6   1.8   2.0
 *	                                   cr ratios
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_AWB_CONFIG from
 * :c:type:`mali_c55_param_block_type` for this block.
 *
 * @header:		The Mali-C55 parameters block header
 * @tap_point:		The tap point from enum mali_c55_params_awb_tap_points
 * @stats_mode:		AWB statistics collection mode, see :c:type:`mali_c55_awb_stats_mode`
 * @white_level:	Upper pixel intensity (I.E. raw pixel values) limit
 * @black_level:	Lower pixel intensity (I.E. raw pixel values) limit
 * @cr_max:		Maximum R/G ratio (Q4.8 format)
 * @cr_min:		Minimum R/G ratio (Q4.8 format)
 * @cb_max:		Maximum B/G ratio (Q4.8 format)
 * @cb_min:		Minimum B/G ratio (Q4.8 format)
 * @nodes_used_horiz:	Number of active zones horizontally [0..15]
 * @nodes_used_vert:	Number of active zones vertically [0..15]
 * @cr_high:		R/G ratio trim high (Q4.8 format)
 * @cr_low:		R/G ratio trim low (Q4.8 format)
 * @cb_high:		B/G ratio trim high (Q4.8 format)
 * @cb_low:		B/G ratio trim low (Q4.8 format)
 */
struct mali_c55_params_awb_config {
	struct v4l2_isp_params_block_header header;
	__u8 tap_point;
	__u8 stats_mode;
	__u16 white_level;
	__u16 black_level;
	__u16 cr_max;
	__u16 cr_min;
	__u16 cb_max;
	__u16 cb_min;
	__u8 nodes_used_horiz;
	__u8 nodes_used_vert;
	__u16 cr_high;
	__u16 cr_low;
	__u16 cb_high;
	__u16 cb_low;
};

#define MALI_C55_NUM_MESH_SHADING_ELEMENTS 3072

/**
 * struct mali_c55_params_mesh_shading_config - Mesh shading configuration
 *
 * The mesh shading correction module allows programming a separate table of
 * either 16x16 or 32x32 node coefficients for 3 different light sources. The
 * final correction coefficients applied are computed by blending the
 * coefficients from two tables together.
 *
 * A page of 1024 32-bit integers is associated to each colour channel, with
 * pages stored consecutively in memory. Each 32-bit integer packs 3 8-bit
 * correction coefficients for a single node, one for each of the three light
 * sources. The 8 most significant bits are unused. The following table
 * describes the layout::
 *
 *	+----------- Page (Colour Plane) 0 -------------+
 *	| @mesh[i]  | Mesh Point | Bits  | Light Source |
 *	+-----------+------------+-------+--------------+
 *	|         0 |        0,0 | 16,23 | LS2          |
 *	|           |            | 08-15 | LS1          |
 *	|           |            | 00-07 | LS0          |
 *	+-----------+------------+-------+--------------+
 *	|         1 |        0,1 | 16,23 | LS2          |
 *	|           |            | 08-15 | LS1          |
 *	|           |            | 00-07 | LS0          |
 *	+-----------+------------+-------+--------------+
 *	|       ... |        ... | ...   | ...          |
 *	+-----------+------------+-------+--------------+
 *	|      1023 |      31,31 | 16,23 | LS2          |
 *	|           |            | 08-15 | LS1          |
 *	|           |            | 00-07 | LS0          |
 *	+----------- Page (Colour Plane) 1 -------------+
 *	| @mesh[i]  | Mesh Point | Bits  | Light Source |
 *	+-----------+------------+-------+--------------+
 *	|      1024 |        0,0 | 16,23 | LS2          |
 *	|           |            | 08-15 | LS1          |
 *	|           |            | 00-07 | LS0          |
 *	+-----------+------------+-------+--------------+
 *	|      1025 |        0,1 | 16,23 | LS2          |
 *	|           |            | 08-15 | LS1          |
 *	|           |            | 00-07 | LS0          |
 *	+-----------+------------+-------+--------------+
 *	|       ... |        ... | ...   | ...          |
 *	+-----------+------------+-------+--------------+
 *	|      2047 |      31,31 | 16,23 | LS2          |
 *	|           |            | 08-15 | LS1          |
 *	|           |            | 00-07 | LS0          |
 *	+----------- Page (Colour Plane) 2 -------------+
 *	| @mesh[i]  | Mesh Point | Bits  | Light Source |
 *	+-----------+------------+-------+--------------+
 *	|      2048 |        0,0 | 16,23 | LS2          |
 *	|           |            | 08-15 | LS1          |
 *	|           |            | 00-07 | LS0          |
 *	+-----------+------------+-------+--------------+
 *	|      2049 |        0,1 | 16,23 | LS2          |
 *	|           |            | 08-15 | LS1          |
 *	|           |            | 00-07 | LS0          |
 *	+-----------+------------+-------+--------------+
 *	|       ... |        ... | ...   | ...          |
 *	+-----------+------------+-------+--------------+
 *	|      3071 |      31,31 | 16,23 | LS2          |
 *	|           |            | 08-15 | LS1          |
 *	|           |            | 00-07 | LS0          |
 *	+-----------+------------+-------+--------------+
 *
 * The @mesh_scale member determines the precision and minimum and maximum gain.
 * For example if @mesh_scale is 0 and therefore selects 0 - 2x gain, a value of
 * 0 in a coefficient means 0.0 gain, a value of 128 means 1.0 gain and 255
 * means 2.0 gain.
 *
 * header.type should be set to MALI_C55_PARAM_MESH_SHADING_CONFIG from
 * :c:type:`mali_c55_param_block_type` for this block.
 *
 * @header:		The Mali-C55 parameters block header
 * @mesh_show:		Output the mesh data rather than image data
 * @mesh_scale:		Set the precision and maximum gain range of mesh shading
 *				- 0 = 0-2x gain
 *				- 1 = 0-4x gain
 *				- 2 = 0-8x gain
 *				- 3 = 0-16x gain
 *				- 4 = 1-2x gain
 *				- 5 = 1-3x gain
 *				- 6 = 1-5x gain
 *				- 7 = 1-9x gain
 * @mesh_page_r:	Mesh page select for red colour plane [0..2]
 * @mesh_page_g:	Mesh page select for green colour plane [0..2]
 * @mesh_page_b:	Mesh page select for blue colour plane [0..2]
 * @mesh_width:		Number of horizontal nodes minus 1 [15,31]
 * @mesh_height:	Number of vertical nodes minus 1 [15,31]
 * @mesh:		Mesh shading correction tables
 */
struct mali_c55_params_mesh_shading_config {
	struct v4l2_isp_params_block_header header;
	__u8 mesh_show;
	__u8 mesh_scale;
	__u8 mesh_page_r;
	__u8 mesh_page_g;
	__u8 mesh_page_b;
	__u8 mesh_width;
	__u8 mesh_height;
	__u32 mesh[MALI_C55_NUM_MESH_SHADING_ELEMENTS];
};

/** enum mali_c55_params_mesh_alpha_bank - Mesh shading table bank selection
 * @MALI_C55_MESH_ALPHA_BANK_LS0_AND_LS1 - Select Light Sources 0 and 1
 * @MALI_C55_MESH_ALPHA_BANK_LS1_AND_LS2 - Select Light Sources 1 and 2
 * @MALI_C55_MESH_ALPHA_BANK_LS0_AND_LS2 - Select Light Sources 0 and 2
 */
enum mali_c55_params_mesh_alpha_bank {
	MALI_C55_MESH_ALPHA_BANK_LS0_AND_LS1 = 0,
	MALI_C55_MESH_ALPHA_BANK_LS1_AND_LS2 = 1,
	MALI_C55_MESH_ALPHA_BANK_LS0_AND_LS2 = 4
};

/**
 * struct mali_c55_params_mesh_shading_selection - Mesh table selection
 *
 * The module computes the final correction coefficients by blending the ones
 * from two light source tables, which are selected (independently for each
 * colour channel) by the @mesh_alpha_bank_r/g/b fields.
 *
 * The final blended coefficients for each node are calculated using the
 * following equation:
 *
 *     Final coefficient = (a * LS\ :sub:`b`\ + (256 - a) * LS\ :sub:`a`\) / 256
 *
 * Where a is the @mesh_alpha_r/g/b value, and LS\ :sub:`a`\ and LS\ :sub:`b`\
 * are the node cofficients for the two tables selected by the
 * @mesh_alpha_bank_r/g/b value.
 *
 * The scale of the applied correction may also be controlled by tuning the
 * @mesh_strength member. This is a modifier to the final coefficients which can
 * be used to globally reduce the gains applied.
 *
 * header.type should be set to MALI_C55_PARAM_MESH_SHADING_SELECTION from
 * :c:type:`mali_c55_param_block_type` for this block.
 *
 * @header:		The Mali-C55 parameters block header
 * @mesh_alpha_bank_r:	Red mesh table select (c:type:`enum mali_c55_params_mesh_alpha_bank`)
 * @mesh_alpha_bank_g:	Green mesh table select (c:type:`enum mali_c55_params_mesh_alpha_bank`)
 * @mesh_alpha_bank_b:	Blue mesh table select (c:type:`enum mali_c55_params_mesh_alpha_bank`)
 * @mesh_alpha_r:	Blend coefficient for R [0..255]
 * @mesh_alpha_g:	Blend coefficient for G [0..255]
 * @mesh_alpha_b:	Blend coefficient for B [0..255]
 * @mesh_strength:	Mesh strength in Q4.12 format [0..4096]
 */
struct mali_c55_params_mesh_shading_selection {
	struct v4l2_isp_params_block_header header;
	__u8 mesh_alpha_bank_r;
	__u8 mesh_alpha_bank_g;
	__u8 mesh_alpha_bank_b;
	__u8 mesh_alpha_r;
	__u8 mesh_alpha_g;
	__u8 mesh_alpha_b;
	__u16 mesh_strength;
};

/**
 * struct mali_c55_params_ccm - Coefficients, offsets and gains for the colour
 *				correction matrix
 *
 * The colour correction module converts images data from a sensor-specific
 * colour space to known one.
 *
 * Colour correction is applied after demosaicing and each pixel is represented
 * as a column vector of the three RGB colour channels on which the following
 * operations take place:
 * 1) An offset is subtracted from each colour channel
 * 2) Each colour channel is multiplied by a gain
 * 3) The pixel column vector is multiplied by the colour correction matrix
 *
 * This struct allows users to configure the coefficients for CCM and the
 * per-channel offsets and gains. The nine matrix coefficients are expressed as
 * 13 bits signed Q4.8 Sign/Magnitude fixed-point numbers, the three gain
 * multipliers are expressed as 12 bits unsigned Q4.8 fixed-point numbers and
 * the three offsets are expressed as a 12 bits unsigned integers.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_CCM from
 * :c:type:`mali_c55_param_block_type`.
 *
 * @header:	The Mali-C55 parameters block header
 * @coeffs:	3x3 color conversion matrix coefficients in sign/magnitude
 *		Q4.8 format
 * @gains:	Gains for red, green and blue channels in unsigned Q4.8 format
 * @offs:	Offsets for red, green and blue channels
 * @__pad:	Reserved bytes
 */
struct mali_c55_params_ccm {
	struct v4l2_isp_params_block_header header;
	__u16 coeffs[3][3];
	__u16 gains[3];
	__u16 offs[3];
	__u16 __pad;
};

/**
 * struct mali_c55_params_gamma - RGB Gamma correction
 *
 * Gamma correction is used to program a standard gamma curve such as the sRGB
 * one. It provides gains and offsets to implement contrast adjustments.
 *
 * Gamma correction is applied on both the FR and DS pipes separately in the RGB
 * colour domain where the following operations take place:
 * 1) An offset is subtracted from each colour channel
 * 2) Each colour channel is multiplied by a gain
 * 3) The Gamma LUT is applied to each colour channel
 *
 * The Gamma LUT has 129 entries where each node is an unsigned 12 bit number.
 * It is expected that LUT[0]=0 and LUT[128]=0xfff, with the other 127 values
 * defining the Gamma correction curve. The three gain multipliers are expressed
 * as 12-bits unsigned Q4.8 fixed-point numbers and the three offsets are
 * expressed as a 12-bits unsigned integers.
 *
 * As one Gamma correction block is available on both the FR and DS pipes, the
 * header.type field should be set to one of either
 * MALI_C55_PARAM_BLOCK_GAMMA_FR or MALI_C55_PARAM_BLOCK_GAMMA_DS from
 * :c:type:`mali_c55_param_block_type`.
 *
 * @header:	The Mali-C55 parameters block header
 * @gains:	Gains for the red, green and blue channel in unsigned Q4.8 format
 * @offs:	Offsets subtracted from the red, green and blue channels
 *		in unsigned 12 bits format
 * @lut:	129-node Gamma LUT in unsigned 12 bits format
 */
struct mali_c55_params_gamma {
	struct v4l2_isp_params_block_header header;
	__u16 gains[3];
	__u16 offs[3];
	__u32 lut[MALI_C55_NUM_GAMMA_LUT_ELEMENTS];
};

/**
 * struct mali_c55_params_raw_frontend - Raw frontend configuration
 *
 * The raw frontend sits ahead of the static defect pixel block in the Bayer
 * domain. Its dynamic defect pixel correction replaces a pixel that deviates
 * from its same-colour neighbours by more than a threshold derived from
 * @dp_threshold and @dp_slope; its green equalisation evens out the Gr and Gb
 * channels. Both are usually tuned against the sensor gain.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_RAW_FRONTEND from
 * :c:type:`mali_c55_param_block_type`. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag bypasses the raw frontend.
 *
 * @header:		The Mali-C55 parameters block header
 * @ge_enable:		Enable green equalisation
 * @dp_enable:		Enable dynamic defect pixel correction
 * @show_dynamic_dp:	Debug: mark the pixels the dynamic correction replaces
 * @dark_disable:	Do not correct pixels darker than their neighbours
 * @bright_disable:	Do not correct pixels brighter than their neighbours
 * @hp_blend:		High-pass blend for the defect detection
 * @dp_slope:		Defect detection slope, 12 bits
 * @dp_threshold:	Defect detection threshold, 12 bits
 * @hpdev_threshold:	High-pass deviation threshold, 16 bits
 * @ge_strength:	Green equalisation strength, 8 bits
 * @ge_sens:		Green equalisation sensitivity, 8 bits
 * @ge_threshold:	Green equalisation threshold, 16 bits
 * @ge_slope:		Green equalisation slope, 12 bits
 * @line_thresh:	Line detection threshold, 16 bits
 * @sigma_in:		Noise sigma input, 16 bits
 */
struct mali_c55_params_raw_frontend {
	struct v4l2_isp_params_block_header header;
	__u8 ge_enable;
	__u8 dp_enable;
	__u8 show_dynamic_dp;
	__u8 dark_disable;
	__u8 bright_disable;
	__u8 hp_blend;
	__u16 dp_slope;
	__u16 dp_threshold;
	__u16 hpdev_threshold;
	__u8 ge_strength;
	__u8 ge_sens;
	__u16 ge_threshold;
	__u16 ge_slope;
	__u16 line_thresh;
	__u16 sigma_in;
	__u16 __pad;
};

/* Number of entries in a noise profile LUT (sinter, temper, demosaic). */
#define MALI_C55_NUM_NP_LUT_ELEMENTS 128

/**
 * struct mali_c55_params_sinter - Sinter spatial noise reduction
 *
 * Sinter filters the Bayer data with four filters (0, 1, 2 and 4) whose
 * thresholds and strengths are set per filter, and scales its thresholds by a
 * noise profile: a 128-entry LUT of the noise against the signal level,
 * offset by @np_global_offset, the usual control of the overall strength.
 * The strength is usually tuned against the sensor gain.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_SINTER from
 * :c:type:`mali_c55_param_block_type`. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag disables sinter.
 *
 * @header:		The Mali-C55 parameters block header
 * @view_filter:	Debug view of one filter's output, 2 bits; 0 for normal
 * @scale_mode:		Threshold scaling mode, 2 bits
 * @filter_select:	Filter selection, 1 bit
 * @int_select:		Intensity selection, 1 bit
 * @int_config:		Intensity blend configuration, 4 bits
 * @nlm_en:		Enable the non-local-means stage
 * @nonlinear_wkgen:	Enable the non-linear weight generation
 * @sad_filt_thresh:	SAD filter threshold
 * @thresh_h:		Horizontal thresholds of filters 0, 1, 2 and 4
 * @thresh_v:		Vertical thresholds of filters 0, 1, 2 and 4
 * @strength:		Strengths of filters 0, 1, 2 and 4
 * @np_use_lut:		Scale the thresholds by @np_lut
 * @np_use_exp_mask:	Use the exposure mask of a stitched frame
 * @np_black_reflect:	Reflect the noise profile below the black level
 * @np_global_offset:	Global noise offset: the overall strength
 * @np_noise_level:	Noise levels for exposures 0-3 of a stitched frame
 * @np_black_level:	Black level of the noise profile, 16 bits
 * @np_thresh:		Exposure thresholds 1-3 of a stitched frame, 16 bits
 * @__pad:		Reserved
 * @np_lut:		The noise profile
 */
struct mali_c55_params_sinter {
	struct v4l2_isp_params_block_header header;
	__u8 view_filter;
	__u8 scale_mode;
	__u8 filter_select;
	__u8 int_select;
	__u8 int_config;
	__u8 nlm_en;
	__u8 nonlinear_wkgen;
	__u8 sad_filt_thresh;
	__u8 thresh_h[4];
	__u8 thresh_v[4];
	__u8 strength[4];
	__u8 np_use_lut;
	__u8 np_use_exp_mask;
	__u8 np_black_reflect;
	__u8 np_global_offset;
	__u8 np_noise_level[4];
	__u16 np_black_level;
	__u16 np_thresh[3];
	__u16 __pad[2];
	__u8 np_lut[MALI_C55_NUM_NP_LUT_ELEMENTS];
};

/**
 * struct mali_c55_params_demosaic_np - Demosaic noise profile
 *
 * The demosaic weighs its direction detection against a noise profile, a
 * 128-entry LUT of the noise against the signal level, offset by @np_offset,
 * which is usually tuned against the sensor gain.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_DEMOSAIC_NP from
 * :c:type:`mali_c55_param_block_type`.
 *
 * @header:		The Mali-C55 parameters block header
 * @np_offset:		Noise profile offset
 * @np_off:		Noise profile black offset, 7 bits
 * @np_off_reflect:	Reflect the noise profile below @np_off
 * @__pad:		Reserved
 * @np_lut:		The noise profile
 */
struct mali_c55_params_demosaic_np {
	struct v4l2_isp_params_block_header header;
	__u8 np_offset;
	__u8 np_off;
	__u8 np_off_reflect;
	__u8 __pad[5];
	__u8 np_lut[MALI_C55_NUM_NP_LUT_ELEMENTS];
};

/* Number of entries in the Iridix asymmetry LUT. */
#define MALI_C55_NUM_IRIDIX_ASYMMETRY_ELEMENTS 65

/**
 * struct mali_c55_params_iridix - Iridix local tone mapping
 *
 * Iridix brightens dark regions and holds bright ones by a local gain derived
 * from the neighbourhood of each pixel. @strength_inroi (inside the region of
 * interest, @roi_*) and @strength_outroi set how far it goes; @dark_enh lifts
 * the darkest regions; the asymmetry LUT shapes its curve. Its gain stage,
 * ahead of it, applies @iridix_gain and @iridix_gain_offset.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_IRIDIX from
 * :c:type:`mali_c55_param_block_type`. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag bypasses Iridix and its gain stage.
 *
 * @header:			The Mali-C55 parameters block header
 * @max_alg_type:		Maximum algorithm type, 1 bit
 * @black_level_amp0:		Black level amplification off, 1 bit
 * @postgamma_pos:		Post-gamma position, 1 bit
 * @collect_ovl:		Statistics collection overlap, 1 bit
 * @collect_rnd:		Statistics collection rounding, 1 bit
 * @stat_norm:			Statistics normalisation, 1 bit
 * @stat_mult:			Statistics multiplier, 2 bits
 * @filter_mux:			Filter multiplexer, 1 bit
 * @variance_space:		Spatial variance, 4 bits
 * @variance_intensity:		Intensity variance, 4 bits
 * @slope_max:			Maximum slope
 * @slope_min:			Minimum slope
 * @fwd_percept_control:	Forward perceptual curve select, 2 bits
 * @rev_percept_control:	Reverse perceptual curve select, 2 bits
 * @svariance:			Strength variance, 4 bits
 * @bright_pr:			Bright preservation
 * @contrast:			Contrast
 * @context_no:			Context number, 2 bits
 * @gtm_select:			Global tone map select, 1 bit
 * @__pad0:			Reserved
 * @strength_inroi:		Strength inside the region of interest, 10 bits
 * @strength_outroi:		Strength outside the region of interest, 10 bits
 * @collection_correction:	Statistics collection correction, 12 bits
 * @dark_enh:			Dark enhancement, 16 bits
 * @roi_hor_start:		Region of interest, first column
 * @roi_hor_end:		Region of interest, last column
 * @roi_ver_start:		Region of interest, first row
 * @roi_ver_end:		Region of interest, last row
 * @gain_r:			Red gain, 12 bits
 * @gain_gr:			Green-on-red gain, 12 bits
 * @gain_gb:			Green-on-blue gain, 12 bits
 * @gain_b:			Blue gain, 12 bits
 * @iridix_gain:		Gain stage multiplier, 12 bits
 * @__pad1:			Reserved
 * @black_level:		Black level, 20 bits
 * @white_level:		White level, 20 bits
 * @fwd_alpha:			Forward perceptual alpha, 18 bits
 * @rev_alpha:			Reverse perceptual alpha, 18 bits
 * @wb_offset:			White balance offset, 20 bits
 * @iridix_gain_offset:		Gain stage offset, 20 bits
 * @asymmetry:			The asymmetry LUT
 * @__pad2:			Reserved
 */
struct mali_c55_params_iridix {
	struct v4l2_isp_params_block_header header;
	__u8 max_alg_type;
	__u8 black_level_amp0;
	__u8 postgamma_pos;
	__u8 collect_ovl;
	__u8 collect_rnd;
	__u8 stat_norm;
	__u8 stat_mult;
	__u8 filter_mux;
	__u8 variance_space;
	__u8 variance_intensity;
	__u8 slope_max;
	__u8 slope_min;
	__u8 fwd_percept_control;
	__u8 rev_percept_control;
	__u8 svariance;
	__u8 bright_pr;
	__u8 contrast;
	__u8 context_no;
	__u8 gtm_select;
	__u8 __pad0;
	__u16 strength_inroi;
	__u16 strength_outroi;
	__u16 collection_correction;
	__u16 dark_enh;
	__u16 roi_hor_start;
	__u16 roi_hor_end;
	__u16 roi_ver_start;
	__u16 roi_ver_end;
	__u16 gain_r;
	__u16 gain_gr;
	__u16 gain_gb;
	__u16 gain_b;
	__u16 iridix_gain;
	__u16 __pad1;
	__u32 black_level;
	__u32 white_level;
	__u32 fwd_alpha;
	__u32 rev_alpha;
	__u32 wb_offset;
	__u32 iridix_gain_offset;
	__u32 asymmetry[MALI_C55_NUM_IRIDIX_ASYMMETRY_ELEMENTS];
	__u32 __pad2;
};

/**
 * enum mali_c55_cnr_segment_id - The piecewise segments of chroma noise reduction
 * @MALI_C55_CNR_UV_SEG1: Chroma level
 * @MALI_C55_CNR_UMEAN1: U mean, first segment
 * @MALI_C55_CNR_UMEAN2: U mean, second segment
 * @MALI_C55_CNR_VMEAN1: V mean, first segment
 * @MALI_C55_CNR_VMEAN2: V mean, second segment
 * @MALI_C55_CNR_UV_VAR1: Chroma variance, first segment
 * @MALI_C55_CNR_UV_VAR2: Chroma variance, second segment
 * @MALI_C55_CNR_UV_DELTA1: Chroma difference, first segment
 * @MALI_C55_CNR_UV_DELTA2: Chroma difference, second segment
 * @MALI_C55_CNR_NUM_SEGMENTS: The number of segments
 */
enum mali_c55_cnr_segment_id {
	MALI_C55_CNR_UV_SEG1,
	MALI_C55_CNR_UMEAN1,
	MALI_C55_CNR_UMEAN2,
	MALI_C55_CNR_VMEAN1,
	MALI_C55_CNR_VMEAN2,
	MALI_C55_CNR_UV_VAR1,
	MALI_C55_CNR_UV_VAR2,
	MALI_C55_CNR_UV_DELTA1,
	MALI_C55_CNR_UV_DELTA2,
	MALI_C55_CNR_NUM_SEGMENTS,
};

/**
 * struct mali_c55_cnr_segment - A piecewise-linear segment
 * @threshold:	Threshold, 12 bits
 * @offset:	Offset, 12 bits
 * @slope:	Slope, 16 bits
 */
struct mali_c55_cnr_segment {
	__u16 threshold;
	__u16 offset;
	__u16 slope;
};

/**
 * struct mali_c55_params_cnr - Chroma noise reduction
 *
 * Chroma noise reduction smooths the chroma in the YUV domain with a kernel
 * whose weight follows the chroma level, the U and V means, the chroma
 * variance and the chroma difference, each through piecewise-linear segments.
 * The chroma difference slopes are usually tuned against the sensor gain.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_CNR from
 * :c:type:`mali_c55_param_block_type`. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag bypasses chroma noise reduction.
 *
 * @header:		The Mali-C55 parameters block header
 * @square_root_enable:	Work on the square root of the data
 * @mode:		Mode
 * @effective_kernel:	Effective kernel, 7 bits
 * @uv_var1_scale:	Scale of the first variance segment, 6 bits
 * @uv_var2_scale:	Scale of the second variance segment, 6 bits
 * @__pad:		Reserved
 * @delta_factor:	Chroma difference factor, 12 bits
 * @u_center:		U centre, 12 bits
 * @v_center:		V centre, 12 bits
 * @global_offset:	Global offset, 12 bits
 * @global_slope:	Global slope, 16 bits
 * @segments:		The segments, indexed by enum mali_c55_cnr_segment_id
 */
struct mali_c55_params_cnr {
	struct v4l2_isp_params_block_header header;
	__u8 square_root_enable;
	__u8 mode;
	__u8 effective_kernel;
	__u8 uv_var1_scale;
	__u8 uv_var2_scale;
	__u8 __pad[3];
	__u16 delta_factor;
	__u16 u_center;
	__u16 v_center;
	__u16 global_offset;
	__u16 global_slope;
	struct mali_c55_cnr_segment segments[MALI_C55_CNR_NUM_SEGMENTS];
};

#define MALI_C55_NONEQU_GAMMA_NODES	65

/**
 * struct mali_c55_params_nonequ_gamma - Non-equally spaced gamma
 *
 * The Amlogic G12B's ISP has a second RGB transfer curve after chroma noise
 * reduction, ahead of the FR and DS pipes: a 65-node look-up table whose nodes
 * are not equally spaced over the input range. Each node is 14 bits. The block
 * exists only on the G12B; other ISPs ignore it.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_NONEQU_GAMMA from
 * :c:type:`mali_c55_param_block_type`. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag bypasses the curve.
 *
 * @header:	The Mali-C55 parameters block header
 * @lut:	The curve's nodes, 14 bits each
 * @__pad:	Reserved
 */
struct mali_c55_params_nonequ_gamma {
	struct v4l2_isp_params_block_header header;
	__u16 lut[MALI_C55_NONEQU_GAMMA_NODES];
	__u16 __pad[3];
};

/**
 * enum mali_c55_pf_segment_id - The detection segments of purple fringe correction
 * @MALI_C55_PF_SAD: Sum of absolute differences, the edge measure
 * @MALI_C55_PF_HUE_LOW: Hue, low side
 * @MALI_C55_PF_HUE_HIGH: Hue, high side
 * @MALI_C55_PF_SAT_LOW: Saturation, low side
 * @MALI_C55_PF_SAT_HIGH: Saturation, high side
 * @MALI_C55_PF_LUMA1_LOW: First luma band, low side
 * @MALI_C55_PF_LUMA1_HIGH: First luma band, high side
 * @MALI_C55_PF_LUMA2_LOW: Second luma band, low side
 * @MALI_C55_PF_LUMA2_HIGH: Second luma band, high side
 * @MALI_C55_PF_HSL: Combined hue, saturation and luma
 * @MALI_C55_PF_NUM_SEGMENTS: The number of segments
 */
enum mali_c55_pf_segment_id {
	MALI_C55_PF_SAD,
	MALI_C55_PF_HUE_LOW,
	MALI_C55_PF_HUE_HIGH,
	MALI_C55_PF_SAT_LOW,
	MALI_C55_PF_SAT_HIGH,
	MALI_C55_PF_LUMA1_LOW,
	MALI_C55_PF_LUMA1_HIGH,
	MALI_C55_PF_LUMA2_LOW,
	MALI_C55_PF_LUMA2_HIGH,
	MALI_C55_PF_HSL,
	MALI_C55_PF_NUM_SEGMENTS,
};

/**
 * struct mali_c55_pf_segment - A purple fringe detection segment
 * @slope:	Slope, 12 bits
 * @offset:	Offset, 12 bits
 * @threshold:	Threshold, 12 bits
 */
struct mali_c55_pf_segment {
	__u16 slope;
	__u16 offset;
	__u16 threshold;
};

#define MALI_C55_PF_RADIAL_LUT_NODES	33

/**
 * struct mali_c55_params_pf_correction - Purple fringe correction
 *
 * The Amlogic G12B's ISP finds purple fringes, saturated purple next to high
 * contrast edges, through a set of piecewise-linear detection segments on the
 * edge measure, hue, saturation and luma, weighted by a radial curve from the
 * optical centre, and desaturates what it finds. It works on the RGB from its
 * own colour matrix.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_PF_CORRECTION from
 * :c:type:`mali_c55_param_block_type`. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag bypasses the correction. The block
 * exists only on the G12B; other ISPs ignore it.
 *
 * @header:			The Mali-C55 parameters block header
 * @use_color_corrected_rgb:	Detect on the colour-corrected RGB
 * @saturation_strength:	Saturation strength, 8 bits
 * @hue_strength:		Hue strength, 12 bits
 * @sat_strength:		Saturation detection strength, 12 bits
 * @luma_strength:		Luma strength, 12 bits
 * @purple_strength:		Purple strength, 12 bits
 * @off_center_mult:		Radial distance multiplier
 * @center_x:			Optical centre, horizontal, in pixels
 * @center_y:			Optical centre, vertical, in pixels
 * @ccm:			The detection's colour matrix, row-major, 13-bit
 *				sign-magnitude (bit 12 the sign) Q4.8
 * @segments:			The segments, indexed by enum mali_c55_pf_segment_id
 * @radial_lut:			The radial weight from the centre outwards
 * @__pad:			Reserved
 */
struct mali_c55_params_pf_correction {
	struct v4l2_isp_params_block_header header;
	__u8 use_color_corrected_rgb;
	__u8 saturation_strength;
	__u16 hue_strength;
	__u16 sat_strength;
	__u16 luma_strength;
	__u16 purple_strength;
	__u16 off_center_mult;
	__u16 center_x;
	__u16 center_y;
	__u16 ccm[9];
	struct mali_c55_pf_segment segments[MALI_C55_PF_NUM_SEGMENTS];
	__u8 radial_lut[MALI_C55_PF_RADIAL_LUT_NODES];
	__u8 __pad[9];
};

#define MALI_C55_CA_FILTER_NODES	32
#define MALI_C55_CA_MESH_WORDS		4096

/**
 * struct mali_c55_params_ca_correction - Chromatic aberration correction
 *
 * The Amlogic G12B's ISP corrects lateral chromatic aberration by shifting the
 * non-green colour planes through a mesh of displacements. Each mesh node is a
 * 16-bit pair of signed 4.4 pixel shifts, one per byte, two nodes to a 32-bit
 * word; a plane's nodes follow each other row by row. The block exists only
 * on the G12B; other ISPs ignore it.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_CA_CORRECTION from
 * :c:type:`mali_c55_param_block_type`. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag bypasses the correction.
 *
 * @header:		The Mali-C55 parameters block header
 * @mesh_scale:		Mesh scale, 2 bits
 * @mesh_width:		Mesh width in nodes, 7 bits
 * @mesh_height:	Mesh height in nodes, 7 bits
 * @__pad:		Reserved
 * @line_offset:	Nodes from one mesh row to the next, 13 bits
 * @plane_offset:	Nodes from one plane to the next, 13 bits
 * @filter:		The interpolation filter's coefficients
 * @mesh:		The mesh, two nodes a word
 */
struct mali_c55_params_ca_correction {
	struct v4l2_isp_params_block_header header;
	__u8 mesh_scale;
	__u8 mesh_width;
	__u8 mesh_height;
	__u8 __pad;
	__u16 line_offset;
	__u16 plane_offset;
	__u32 filter[MALI_C55_CA_FILTER_NODES];
	__u32 mesh[MALI_C55_CA_MESH_WORDS];
};

#define MALI_C55_LUT3D_NODES	1000

/**
 * struct mali_c55_params_lut3d - 3D colour look-up table
 *
 * The Amlogic G12B's ISP maps each RGB pixel through a 3D look-up table of
 * 1000 nodes, one 32-bit word each, after chroma noise reduction. The table
 * is a memory outside the ISP's configuration space, written directly when the
 * block is applied. The block exists only on the G12B; other ISPs ignore it.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_LUT3D from
 * :c:type:`mali_c55_param_block_type`. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag bypasses the table.
 *
 * @header:	The Mali-C55 parameters block header
 * @lut:	The table's nodes
 */
struct mali_c55_params_lut3d {
	struct v4l2_isp_params_block_header header;
	__u32 lut[MALI_C55_LUT3D_NODES];
};

/**
 * struct mali_c55_params_sharpen - Sharpening of an output pipe
 *
 * The sharpener boosts edges in the luma by @strength, with the overshoot
 * clipped to @clip_str_max and @clip_str_min and the undershoot scaled by
 * @alpha_undershoot. The boost is faded out in the darkest and brightest
 * luma: below @luma_thresh_low by @luma_slope_low from @luma_offset_low, above
 * @luma_thresh_high by @luma_slope_high from @luma_offset_high. The strength
 * is usually tuned against the sensor gain.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_FR_SHARPEN from
 * :c:type:`mali_c55_param_block_type`. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag disables the sharpener.
 *
 * @header:		The Mali-C55 parameters block header
 * @control_r:		Red control
 * @control_b:		Blue control
 * @alpha_undershoot:	Undershoot scale
 * @luma_offset_low:	Low luma offset
 * @luma_offset_high:	High luma offset
 * @__pad:		Reserved
 * @strength:		Strength, 9 bits
 * @luma_thresh_low:	Low luma threshold, 10 bits
 * @luma_slope_low:	Low luma slope, 16 bits
 * @luma_thresh_high:	High luma threshold, 10 bits
 * @luma_slope_high:	High luma slope, 16 bits
 * @clip_str_max:	Overshoot clip, 14 bits
 * @clip_str_min:	Undershoot clip, 14 bits
 * @__pad2:		Reserved
 */
struct mali_c55_params_sharpen {
	struct v4l2_isp_params_block_header header;
	__u8 control_r;
	__u8 control_b;
	__u8 alpha_undershoot;
	__u8 luma_offset_low;
	__u8 luma_offset_high;
	__u8 __pad[3];
	__u16 strength;
	__u16 luma_thresh_low;
	__u16 luma_slope_low;
	__u16 luma_thresh_high;
	__u16 luma_slope_high;
	__u16 clip_str_max;
	__u16 clip_str_min;
	__u16 __pad2;
};

/**
 * struct mali_c55_params_temper - Temper temporal noise reduction
 *
 * Temper blends each frame with the previous output, kept in a frame buffer
 * the driver allocates in memory, weighing the blend by a noise profile: a
 * 128-entry LUT of the noise against the signal level, offset by
 * @np_global_offset, the usual control of the overall strength, which is
 * usually tuned against the sensor gain. Temper stays bypassed where the
 * driver has no frame buffer for it.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_TEMPER from
 * :c:type:`mali_c55_param_block_type`. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag bypasses temper.
 *
 * @header:		The Mali-C55 parameters block header
 * @frame_delay:	Frame delay, 1 bit
 * @log_enable:		Work in the log domain, 1 bit
 * @mixer_select:	Mixer selection, 1 bit
 * @recursion_limit:	Recursion limit, 4 bits
 * @delta:		Delta
 * @np_use_lut:		Weigh by @np_lut
 * @np_use_exp_mask:	Use the exposure mask of a stitched frame
 * @np_black_reflect:	Reflect the noise profile below the black level
 * @np_global_offset:	Global noise offset: the overall strength
 * @np_noise_level:	Noise levels for exposures 0-3 of a stitched frame
 * @np_black_level:	Black level of the noise profile, 16 bits
 * @np_thresh:		Exposure thresholds 1-3 of a stitched frame, 16 bits
 * @__pad:		Reserved
 * @np_lut:		The noise profile
 */
struct mali_c55_params_temper {
	struct v4l2_isp_params_block_header header;
	__u8 frame_delay;
	__u8 log_enable;
	__u8 mixer_select;
	__u8 recursion_limit;
	__u8 delta;
	__u8 np_use_lut;
	__u8 np_use_exp_mask;
	__u8 np_black_reflect;
	__u8 np_global_offset;
	__u8 np_noise_level[4];
	__u8 __pad;
	__u16 np_black_level;
	__u16 np_thresh[3];
	__u16 __pad2;
	__u8 np_lut[MALI_C55_NUM_NP_LUT_ELEMENTS];
};

/* Number of radius nodes in a radial shading gain curve. */
#define MALI_C55_NUM_RADIAL_SHADING_ELEMENTS 129

/**
 * struct mali_c55_params_radial_shading - Radial lens shading correction
 *
 * Radial shading multiplies each colour channel by a gain that depends on the
 * pixel's distance from the channel's optical centre, scaled per axis by the
 * off-centre multipliers: a curve of 129 nodes from the centre outwards in
 * which 4096 is a gain of 1.0. It suits a lens whose shading is round;
 * the mesh shading blocks handle the rest.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_RADIAL_SHADING from
 * :c:type:`mali_c55_param_block_type`. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag disables radial shading.
 *
 * @header:	The Mali-C55 parameters block header
 * @center:	Optical centre x, y per channel (R, G, B, IR), 16 bits each
 * @mult:	Off-centre multiplier x, y per channel (R, G, B, IR)
 * @lut:	Gain curves for R, G and B
 * @__pad:	Reserved
 */
struct mali_c55_params_radial_shading {
	struct v4l2_isp_params_block_header header;
	__u16 center[4][2];
	__u16 mult[4][2];
	__u16 lut[3][MALI_C55_NUM_RADIAL_SHADING_ELEMENTS];
	__u16 __pad;
};

/* Number of entries in the static defect pixel table. */
#define MALI_C55_MAX_STATIC_DEFECT_PIXELS 4095

/**
 * struct mali_c55_defect_pixel - Position of one defect pixel
 *
 * Positions are those of a RAW capture of the ISP's uncropped input, from 0, 0.
 *
 * @x:	Column, up to 8190
 * @y:	Row, up to 8190
 */
struct mali_c55_defect_pixel {
	__u16 x;
	__u16 y;
};

/**
 * struct mali_c55_params_static_defect_pixels - Table of known defect pixels
 *
 * Replaces each listed pixel by a value made from its same-colour neighbours,
 * whatever it holds. It suits pixels that are always wrong, found once per
 * sensor from dark frames; the dynamic correction in the raw frontend finds
 * defects by itself but has to leave alone what could be image detail.
 *
 * The table must be in raster order: rising @y, and rising @x within a row.
 * It stays in use until a block replaces or disables it, or streaming stops.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_STATIC_DEFECT_PIXELS from
 * :c:type:`mali_c55_param_block_type`. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag, or with a @count of zero, disables
 * the correction.
 *
 * @header:	The Mali-C55 parameters block header
 * @count:	Number of entries used in @pixels; a larger value than
 *		MALI_C55_MAX_STATIC_DEFECT_PIXELS is lowered to it
 * @show:	Debug: mark the listed pixels in the image
 * @__pad:	Reserved
 * @pixels:	The defect pixels
 */
struct mali_c55_params_static_defect_pixels {
	struct v4l2_isp_params_block_header header;
	__u16 count;
	__u8 show;
	__u8 __pad;
	struct mali_c55_defect_pixel pixels[MALI_C55_MAX_STATIC_DEFECT_PIXELS];
};

/**
 * struct mali_c55_params_companding - Square-root companding
 *
 * Compresses the image with a square root ahead of the raw frontend and expands
 * it with a square after temper, so that defect pixel correction and spatial
 * and temporal noise reduction see noise of about the same size at every
 * brightness. The curve is fixed; only the black level on either side is set.
 * The driver programs the two halves together, as one without the other
 * distorts the image.
 *
 * Measured on the G12B, the compressed value of x at or above @black_level is
 * 64 * sqrt(x - black_level) + black_level_out, in 16 bits. The brightest
 * values clip when @black_level_out is above
 * 65535 - 64 * sqrt(2^20 - black_level), and the smaller it is, the less is
 * left of values below @black_level.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_COMPANDING from
 * :c:type:`mali_c55_param_block_type` for this block. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag bypasses both halves, as does a stream
 * without this block.
 *
 * @header:		The Mali-C55 parameters block header
 * @black_level:	Black level of the image, on the ISP's 20-bit scale. The
 *			expanded image has the same one
 * @black_level_out:	Black level of the compressed image, 16 bits
 * @__pad:		Reserved
 */
struct mali_c55_params_companding {
	struct v4l2_isp_params_block_header header;
	__u32 black_level;
	__u16 black_level_out;
	__u16 __pad;
};

/**
 * struct mali_c55_params_demosaic - Demosaic
 *
 * The demosaic interpolates each missing colour along the direction in which
 * the image changes least, and sharpens the result. It compares gradients in
 * pairs: vertical against horizontal (vh), 45 against 135 degrees (aa), and the
 * winners of those two (va). A fourth stage (uu) finds areas with no direction.
 * In each, a high slope picks one direction and a low slope blends them; the
 * threshold is the difference at which the first one starts to count, and an
 * offset above zero gives it a share before that. Slopes are in 4.4 format
 * where the hardware's description gives one.
 *
 * The fields carry the names of the vendor's register description, which says
 * no more than this about them. The noise profile and its offsets are in
 * &struct mali_c55_params_demosaic_np.
 *
 * header.type should be set to MALI_C55_PARAM_BLOCK_DEMOSAIC from
 * :c:type:`mali_c55_param_block_type` for this block. A block with the
 * V4L2_ISP_PARAMS_FL_BLOCK_DISABLE flag puts back the hardware's reset values,
 * which a stream without this block uses.
 *
 * @header:		The Mali-C55 parameters block header
 * @vh_slope:		Vertical against horizontal: slope
 * @aa_slope:		45 against 135 degrees: slope
 * @va_slope:		Straight against angular: slope
 * @uu_slope:		Areas without a direction: slope
 * @sat_slope:		Saturation: slope
 * @ac_slope:		AC: slope
 * @fc_slope:		False colour correction: slope
 * @fc_alias_slope:	False colour from aliasing: slope
 * @fc_alias_thresh:	False colour from aliasing: threshold
 * @uu_sh_slope:	Sharpening of areas without a direction: slope
 * @sharp_alt_d:	Sharpening strength, directional
 * @sharp_alt_ud:	Sharpening strength, without a direction
 * @sharp_alt_ld:	Sharpening strength, large kernel, directional
 * @sharp_alt_ldu:	Sharpening strength, large kernel, up and down
 * @sharp_alt_lu:	Sharpening strength, large kernel, without a direction
 * @sad_amp:		Amplification of the sum of absolute differences
 * @dmsc_config:	Debug output selection, 0 for the image
 * @sharpen_alg_select:	Sharpening algorithm, 0 or 1
 * @lg_det_thresh:	Large kernel detection: threshold
 * @grey_det_thresh:	Grey detection: threshold
 * @luma_offset_low_d:	Directional sharpening of dark areas: offset
 * @luma_offset_low_ud:	Undirected sharpening of dark areas: offset
 * @__pad:		Reserved
 * @vh_thresh:		Vertical against horizontal: threshold, 12 bits
 * @aa_thresh:		45 against 135 degrees: threshold, 12 bits
 * @va_thresh:		Straight against angular: threshold, 12 bits
 * @uu_thresh:		Areas without a direction: threshold, 12 bits
 * @sat_thresh:		Saturation: threshold, 12 bits
 * @lum_thresh:		Luminance threshold, 12 bits
 * @ac_thresh:		AC: threshold, 12 bits
 * @uu_sh_thresh:	Sharpening of areas without a direction: threshold, 12 bits
 * @vh_offset:		Vertical against horizontal: offset, 12 bits
 * @aa_offset:		45 against 135 degrees: offset, 12 bits
 * @va_offset:		Straight against angular: offset, 12 bits
 * @uu_offset:		Areas without a direction: offset, 12 bits
 * @sat_offset:		Saturation: offset, 12 bits
 * @ac_offset:		AC: offset, 12 bits
 * @uu_sh_offset:	Sharpening of areas without a direction: offset, 12 bits
 * @lg_det_slope:	Large kernel detection: slope
 * @grey_det_slope:	Grey detection: slope
 * @min_d_strength:	Lowest directional sharpening, signed 13 bits
 * @min_ud_strength:	Lowest undirected sharpening, signed 13 bits
 * @max_d_strength:	Highest directional sharpening, signed 13 bits
 * @max_ud_strength:	Highest undirected sharpening, signed 13 bits
 * @luma_thresh_low_d:	Directional sharpening: low luminance threshold, 12 bits
 * @luma_thresh_low_ud:	Undirected sharpening: low luminance threshold, 12 bits
 * @luma_thresh_high_d:	Directional sharpening: high luminance threshold, 12 bits
 * @luma_thresh_high_ud: Undirected sharpening: high luminance threshold, 12 bits
 * @__pad2:		Reserved
 * @luma_slope_low_d:	Directional sharpening: low luminance slope, 20 bits
 * @luma_slope_low_ud:	Undirected sharpening: low luminance slope, 20 bits
 * @luma_slope_high_d:	Directional sharpening: high luminance slope, 20 bits
 * @luma_slope_high_ud:	Undirected sharpening: high luminance slope, 20 bits
 */
struct mali_c55_params_demosaic {
	struct v4l2_isp_params_block_header header;
	__u8 vh_slope;
	__u8 aa_slope;
	__u8 va_slope;
	__u8 uu_slope;
	__u8 sat_slope;
	__u8 ac_slope;
	__u8 fc_slope;
	__u8 fc_alias_slope;
	__u8 fc_alias_thresh;
	__u8 uu_sh_slope;
	__u8 sharp_alt_d;
	__u8 sharp_alt_ud;
	__u8 sharp_alt_ld;
	__u8 sharp_alt_ldu;
	__u8 sharp_alt_lu;
	__u8 sad_amp;
	__u8 dmsc_config;
	__u8 sharpen_alg_select;
	__u8 lg_det_thresh;
	__u8 grey_det_thresh;
	__u8 luma_offset_low_d;
	__u8 luma_offset_low_ud;
	__u8 __pad[2];
	__u16 vh_thresh;
	__u16 aa_thresh;
	__u16 va_thresh;
	__u16 uu_thresh;
	__u16 sat_thresh;
	__u16 lum_thresh;
	__u16 ac_thresh;
	__u16 uu_sh_thresh;
	__u16 vh_offset;
	__u16 aa_offset;
	__u16 va_offset;
	__u16 uu_offset;
	__u16 sat_offset;
	__u16 ac_offset;
	__u16 uu_sh_offset;
	__u16 lg_det_slope;
	__u16 grey_det_slope;
	__s16 min_d_strength;
	__s16 min_ud_strength;
	__s16 max_d_strength;
	__s16 max_ud_strength;
	__u16 luma_thresh_low_d;
	__u16 luma_thresh_low_ud;
	__u16 luma_thresh_high_d;
	__u16 luma_thresh_high_ud;
	__u16 __pad2[3];
	__u32 luma_slope_low_d;
	__u32 luma_slope_low_ud;
	__u32 luma_slope_high_d;
	__u32 luma_slope_high_ud;
};

/**
 * define MALI_C55_PARAMS_MAX_SIZE - Maximum size of all Mali C55 Parameters
 *
 * Though the parameters for the Mali-C55 are passed as optional blocks, the
 * driver still needs to know the absolute maximum size so that it can allocate
 * a buffer sized appropriately to accommodate userspace attempting to set all
 * possible parameters in a single frame.
 *
 * Some structs are in this list multiple times. Where that's the case, it just
 * reflects the fact that the same struct can be used with multiple different
 * header types from :c:type:`mali_c55_param_block_type`.
 */
#define MALI_C55_PARAMS_MAX_SIZE				\
	(sizeof(struct mali_c55_params_sensor_off_preshading) +	\
	sizeof(struct mali_c55_params_aexp_hist) +		\
	sizeof(struct mali_c55_params_aexp_weights) +		\
	sizeof(struct mali_c55_params_aexp_hist) +		\
	sizeof(struct mali_c55_params_aexp_weights) +		\
	sizeof(struct mali_c55_params_digital_gain) +		\
	sizeof(struct mali_c55_params_awb_gains) +		\
	sizeof(struct mali_c55_params_awb_config) +		\
	sizeof(struct mali_c55_params_awb_gains) +		\
	sizeof(struct mali_c55_params_mesh_shading_config) +	\
	sizeof(struct mali_c55_params_mesh_shading_selection) +	\
	sizeof(struct mali_c55_params_ccm) +			\
	sizeof(struct mali_c55_params_gamma) +			\
	sizeof(struct mali_c55_params_gamma) +			\
	sizeof(struct mali_c55_params_raw_frontend) +		\
	sizeof(struct mali_c55_params_sinter) +			\
	sizeof(struct mali_c55_params_demosaic_np) +		\
	sizeof(struct mali_c55_params_iridix) +			\
	sizeof(struct mali_c55_params_cnr) +			\
	sizeof(struct mali_c55_params_nonequ_gamma) +		\
	sizeof(struct mali_c55_params_pf_correction) +		\
	sizeof(struct mali_c55_params_ca_correction) +		\
	sizeof(struct mali_c55_params_lut3d) +			\
	sizeof(struct mali_c55_params_sharpen) +		\
	sizeof(struct mali_c55_params_temper) +			\
	sizeof(struct mali_c55_params_radial_shading) +		\
	sizeof(struct mali_c55_params_static_defect_pixels) +	\
	sizeof(struct mali_c55_params_companding) +		\
	sizeof(struct mali_c55_params_demosaic))

#endif /* __UAPI_MALI_C55_CONFIG_H */
