/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2018 BayLibre, SAS
 * Author: Maxime Jourdan <mjourdan@baylibre.com>
 */

#ifndef __MESON_VDEC_HELPERS_H_
#define __MESON_VDEC_HELPERS_H_

#include "vdec.h"

struct firmware;

/* amvdec_fw_identify() is in the amlogic-fw-id module, <media/amlogic-fw-id.h>. */

/**
 * amvdec_request_firmware - request_firmware(), preferring the vendor copy.
 *
 * @fw: as request_firmware()
 * @name: the firmware name the driver's tables give ("meson/vdec/x.bin")
 * @dev: as request_firmware()
 *
 * Tries "<name without extension>-libre-computer<extension>" first
 * ("meson/vdec/x-libre-computer.bin"), quietly, then @name. A vendor firmware
 * package installs its images under that name, beside the distribution's own
 * and never over them, so a system without it loads the distribution's file
 * unchanged. Which file was used is logged when it is the vendor copy.
 *
 * Return: as request_firmware() for @name when no vendor copy exists.
 */
int amvdec_request_firmware(const struct firmware **fw, const char *name,
			    struct device *dev);

/**
 * amvdec_request_firmware_nowarn - amvdec_request_firmware() for an optional image.
 *
 * @fw: as request_firmware()
 * @name: as amvdec_request_firmware()
 * @dev: as request_firmware()
 *
 * Looks for the same two files, but a missing image is not logged: the caller
 * has another one to fall back to.
 *
 * Return: as firmware_request_nowarn() for @name when no vendor copy exists.
 */
int amvdec_request_firmware_nowarn(const struct firmware **fw,
				   const char *name, struct device *dev);

/**
 * amvdec_set_canvases() - Map VB2 buffers to canvases
 *
 * @sess: current session
 * @reg_base: Registry bases of where to write the canvas indexes
 * @reg_num: number of contiguous registers after each reg_base (including it)
 */
int amvdec_set_canvases(struct amvdec_session *sess,
			u32 reg_base[], u32 reg_num[]);

/**
 * amvdec_fw_buf_idx() - The firmware's number of a CAPTURE buffer
 *
 * @core: the engine; its current session is meant
 * @vb2_idx: the V4L2 index, which a codec's recycle hook gets
 *
 * They are equal only if the client queued its buffers in index order before
 * the start. After a seek with buffers held by the client they are not.
 *
 * Return: -ENOENT for a buffer that was not queued then: the firmware does not
 * know it, and a number made up for it can free a picture that is still in use.
 */
int amvdec_fw_buf_idx(struct amvdec_core *core, u32 vb2_idx);

/**
 * amvdec_set_scratch_canvases() - Program firmware canvas registers from raw
 * bridge-owned scratch paddrs (NON-ZERO-COPY MPEG-1/2 bridge).
 *
 * @sess: current session
 * @regs: array of canvas-ID register offsets (e.g. AV_SCRATCH_0 + i*4)
 * @paddrs: array of contiguous NV12 scratch buffer physical addresses
 * @count: number of canvases to program
 */
int amvdec_set_scratch_canvases(struct amvdec_session *sess,
				u32 regs[], dma_addr_t paddrs[], u32 count);

/**
 * amvdec_alloc_dst_canvas() - Take the Y and U/V canvas of a CAPTURE buffer
 *
 * @sess: current session
 * @canvas: V << 16 | U << 8 | Y, for amvdec_move_dst_canvas()
 */
int amvdec_alloc_dst_canvas(struct amvdec_session *sess, u32 *canvas);

/**
 * amvdec_bind_slot() - Give a CAPTURE buffer without a slot an empty one
 *
 * @sess: current session
 * @vb: the CAPTURE buffer, not yet on the queue of ready buffers
 *
 * Returns true if it got one now. The slot is free for the firmware already,
 * so the buffer must not be recycled.
 */
bool amvdec_bind_slot(struct amvdec_session *sess, struct vb2_buffer *vb);

/**
 * amvdec_slot_lost() - Drop a picture that was decoded into an empty slot
 *
 * @sess: current session
 * @slot: the firmware's slot number
 * @offset: offset of the picture in the VIFIFO, -1 if not known
 *
 * Returns false if the slot has a buffer: then the picture can be delivered.
 */
bool amvdec_slot_lost(struct amvdec_session *sess, u32 slot, u32 offset);

bool amvdec_flush_pending_frames(struct amvdec_session *sess);
bool amvdec_cap_collected(struct amvdec_session *sess);
/*
 * A VDEC_1 firmware with no more than this in the VIFIFO waits for input: the
 * H.263 one wants more than 1 KiB before each MB, the others less.
 */
#define VDEC_1_VIFIFO_STARVED	SZ_1K

bool amvdec_client_holds_buf(struct amvdec_session *sess);
bool amvdec_no_more_input(struct amvdec_session *sess);
bool amvdec_drain_feeding(struct amvdec_session *sess);
bool amvdec_lock_unless_stopping(struct amvdec_session *sess);
bool amvdec_drain_paused(struct amvdec_session *sess);
bool amvdec_input_before_stop(struct amvdec_session *sess);
void amvdec_free_canvases(struct amvdec_session *sess);

/**
 * amvdec_add_spares() - Fill the firmware's slots up with memory of the driver
 *
 * @sess: current session
 * @reg_base: register of the canvases of slot 0
 * @total: number of slots wanted
 *
 * For a start with CAPTURE buffers missing, after amvdec_set_canvases(). A
 * picture in such a slot is copied to a buffer that stands by, and that buffer
 * takes the slot over. The next one that the client gives back stands by then,
 * so it may keep some for good. NV12 and NV21 only, in one or two planes.
 * With too little memory, or buffers that the CPU cannot write, there are fewer
 * slots.
 */
void amvdec_add_spares(struct amvdec_session *sess, u32 reg_base, u32 total);

/**
 * amvdec_slot_returned() - The client gave a CAPTURE buffer back
 *
 * @sess: current session
 * @vb2_idx: V4L2 index of the buffer
 * @slot: its slot, or -1
 *
 * For a start with want_spares, from the recycle thread. Returns true if the
 * firmware is to be told that @slot is free.
 */
bool amvdec_slot_returned(struct amvdec_session *sess, u32 vb2_idx, int slot);
void amvdec_return_slots(struct amvdec_session *sess);

/* True if the session uses the LC stateless V4L2 Request API path. */
bool amvdec_is_stateless(struct amvdec_session *sess);

/* Helpers to read/write to the various IPs (DOS, PARSER) */
u32 amvdec_read_dos(struct amvdec_core *core, u32 reg);
void amvdec_write_dos(struct amvdec_core *core, u32 reg, u32 val);
void amvdec_write_dos_bits(struct amvdec_core *core, u32 reg, u32 val);
void amvdec_dmc_ports(struct amvdec_core *core, u32 ports, bool on);
bool amvdec_dmc_quiet(struct amvdec_core *core, u32 ports);
void amvdec_clear_dos_bits(struct amvdec_core *core, u32 reg, u32 val);
u32 amvdec_read_parser(struct amvdec_core *core, u32 reg);
void amvdec_write_parser(struct amvdec_core *core, u32 reg, u32 val);

/*
 * FBC compressed body size per block.
 *
 * 8-bit decode uses "mem_saving_mode" which compresses each 64x32 block
 * to 3200 bytes (enabled via SAO_CTRL5 BIT(9), already set by the HEVC
 * codec init path).  10-bit decode uses 4096 bytes/block.  The allocator
 * MUST match what the hardware actually writes; undersized buffers
 * corrupt the next-adjacent allocation when decoding completes.
 *
 * When `is_10bit` is ignored or when you cannot cheaply know bit depth,
 * pass true to get the conservative 4096-byte sizing (always large
 * enough; wastes ~20% for 8-bit).
 */
u32 amvdec_am21c_body_size(u32 width, u32 height, bool is_10bit);
u32 amvdec_am21c_head_size(u32 width, u32 height);
u32 amvdec_am21c_size(u32 width, u32 height, bool is_10bit);

/**
 * amvdec_dst_buf_done_idx() - Signal that a buffer is done decoding
 *
 * @sess: current session
 * @buf_idx: hardware buffer index
 * @offset: VIFIFO bitstream offset corresponding to the buffer
 * @field: V4L2 interlaced field
 */
void amvdec_dst_buf_done_idx(struct amvdec_session *sess, u32 buf_idx,
			     u32 offset, u32 field);
void amvdec_dst_buf_done(struct amvdec_session *sess,
			 struct vb2_v4l2_buffer *vbuf, u32 field);
void amvdec_dst_buf_done_ts(struct amvdec_session *sess,
			    struct vb2_v4l2_buffer *vbuf, u32 field,
			    u64 timestamp, struct v4l2_timecode timecode,
			    u32 flags);
void amvdec_dst_buf_done_offset(struct amvdec_session *sess,
				struct vb2_v4l2_buffer *vbuf,
				u32 offset, u32 field, bool allow_drop);

/**
 * amvdec_add_ts() - Add a timestamp to the list
 *
 * @sess: current session
 * @ts: timestamp to add
 * @tc: timecode to add
 * @offset: offset in the VIFIFO where the associated packet was written
 * @flags: the vb2_v4l2_buffer flags
 * @in_order: in display order already, see struct amvdec_input
 */
int amvdec_add_ts(struct amvdec_session *sess, u64 ts,
		  struct v4l2_timecode tc, u32 offset, u32 flags,
		  bool in_order);
void amvdec_remove_ts(struct amvdec_session *sess, u64 ts);

/**
 * amvdec_claim_ts() - Put the timestamp of a finished picture in its place
 *
 * For a firmware that reports pictures in display order. The records are in
 * decode order and are used from the head; a picture may wait for its buffer.
 *
 * @sess: current session
 * @b_picture: the reference picture decoded before it is still to come, so its
 *	       record is the one behind that
 *
 * Returns false if there is no record left.
 */
bool amvdec_claim_ts(struct amvdec_session *sess, bool b_picture);
int amvdec_drop_stale_ts(struct amvdec_session *sess);

/**
 * amvdec_set_par_from_dar() - Set Pixel Aspect Ratio from Display Aspect Ratio
 *
 * @sess: current session
 * @dar_num: numerator of the DAR
 * @dar_den: denominator of the DAR
 */
void amvdec_set_par_from_dar(struct amvdec_session *sess,
			     u32 dar_num, u32 dar_den);

/*
 * VP9 and HEVC: the largest picture in blocks of 64x64, that of 4096x2304.
 * The MMU header of a picture and VP9's segment map are made for that many.
 */
#define VDEC_HEVC_MAX_BLOCKS	2304

/**
 * amvdec_max_other_side() - How long the other side of a picture may be
 *
 * @fmt: the coded format
 * @side: width or height of the picture
 *
 * The limit of the area. The limits of each side are those of the format.
 */
u32 amvdec_max_other_side(const struct amvdec_format *fmt, u32 side);

/**
 * amvdec_src_change() - Notify new resolution/DPB size to the core
 *
 * @sess: current session
 * @width: picture width detected by the hardware
 * @height: picture height detected by the hardware
 * @dpb_size: Decoded Picture Buffer size (= amount of buffers for decoding)
 */
void amvdec_src_change(struct amvdec_session *sess, u32 width,
		       u32 height, u32 dpb_size);

/* The same for a cropped picture: the engine writes coded_width x coded_height */
void amvdec_src_change_cropped(struct amvdec_session *sess, u32 width,
			       u32 height, u32 coded_width, u32 coded_height,
			       u32 dpb_size);

/**
 * amvdec_last_step() - Return the LAST buffer of the old sequence, if owed
 *
 * @sess: current session
 *
 * Takes the first free CAPTURE buffer.  Without one it stays owed, and the next
 * buffer that the client queues pays it.
 */
void amvdec_last_step(struct amvdec_session *sess);

/**
 * amvdec_change_last() - Return the empty LAST buffer that ends the sequence
 * before a source change
 *
 * @sess: current session
 *
 * Return: false if the client has queued no buffer for it yet: call it again.
 * True if it is done, or no longer owed because the client has answered.
 */
bool amvdec_change_last(struct amvdec_session *sess);

/**
 * amvdec_abort() - Abort the current decoding session
 *
 * @sess: current session
 */
void amvdec_abort(struct amvdec_session *sess);

/**
 * amvdec_complete_held_src() - complete sess->held_src and its Request
 *
 * @sess: current session
 * @state: the source buffer's completion state
 */
void amvdec_lose_picture(struct amvdec_session *sess,
			 const struct vb2_v4l2_buffer *dst);
enum vb2_buffer_state amvdec_picture_state(struct amvdec_session *sess,
					   const struct vb2_v4l2_buffer *dst);
void amvdec_nv12_addr(struct vb2_buffer *vb, u32 luma_size,
		      dma_addr_t *y, dma_addr_t *uv);
void amvdec_move_dst_canvas(struct amvdec_session *sess, struct vb2_buffer *vb,
			    u32 canvas);
void amvdec_complete_held_src(struct amvdec_session *sess,
			      enum vb2_buffer_state state);

/**
 * amvdec_complete_src_req() - complete a source buffer taken from
 * sess->held_src, then its Request
 *
 * @sess: current session
 * @src: the source buffer (NULL: nothing to do)
 * @state: the source buffer's completion state
 */
void amvdec_complete_src_req(struct amvdec_session *sess,
			     struct vb2_v4l2_buffer *src,
			     enum vb2_buffer_state state);

/**
 * amvdec_scratch_init() - Allocate scratch DMA buffer and canvas entries
 *
 * @core: amvdec core
 *
 * Allocates a shared scratch buffer used by decoder engines to prevent
 * firmware from writing decoded frames to uninitialized canvas addresses
 * (which default to canvas ID 0 = DRM framebuffer after engine reset).
 */
int amvdec_scratch_init(struct amvdec_core *core);
void amvdec_scratch_free(struct amvdec_core *core);

/**
 * amvdec_fill_scratch_canvases() - Fill VDEC_1 canvas registers with scratch
 *
 * @core: amvdec core
 *
 * Writes the scratch canvas packed ID to all VDEC_1 output canvas registers
 * (AV_SCRATCH_0..L, ANC0_CANVAS_ADDR..+23) so firmware has safe DMA targets
 * before real capture buffers are configured.
 */
void amvdec_fill_scratch_canvases(struct amvdec_core *core);

/**
 * amvdec_fill_scratch_hevc() - Fill HEVC AXI table with scratch buffer
 *
 * @core: amvdec core
 *
 * Fills the HEVC ANC2AXI table and canvas data with safe scratch addresses
 * so the firmware doesn't write to uninitialized locations before real
 * capture buffers are configured via codec_hevc_setup_buffers().
 */
void amvdec_fill_scratch_hevc(struct amvdec_core *core);
#endif
