// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2025 Etnaviv Project
 */

#include <linux/delay.h>
#include <linux/dev_printk.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>

#include "etnaviv_buffer.h"
#include "etnaviv_cmdbuf.h"
#include "etnaviv_gpu.h"
#include "etnaviv_mmu.h"
#include "cmdstream.xml.h"
#include "state.xml.h"
#include "state_3d.xml.h"

#include "etnaviv_flop_reset.h"

static int etnaviv_force_flop_reset;
module_param_named(force_flop_reset, etnaviv_force_flop_reset, int, 0);

#define PPU_IMAGE_STRIDE 64
#define PPU_IMAGE_XSIZE 64
#define PPU_IMAGE_YSIZE 6

#define PPU_FLOP_RESET_INSTR_DWORD_COUNT 16

static void etnaviv_emit_flop_reset_state_ppu(struct etnaviv_cmdbuf *cmdbuf,
					      u32 buffer_base, u32 input_offset,
					      u32 output_offset,
					      u32 shader_offset,
					      u32 shader_size,
					      u32 shader_register_count)
{
	CMD_LOAD_STATE(cmdbuf, VIVS_GL_API_MODE, VIVS_GL_API_MODE_OPENCL);
	CMD_SEM(cmdbuf, SYNC_RECIPIENT_FE, SYNC_RECIPIENT_PE);
	CMD_STALL(cmdbuf, SYNC_RECIPIENT_FE, SYNC_RECIPIENT_PE);

	CMD_LOAD_STATES_START(cmdbuf, VIVS_SH_HALTI5_UNIFORMS(0), 4);

	OUT(cmdbuf, buffer_base + input_offset);
	OUT(cmdbuf, PPU_IMAGE_STRIDE);
	OUT(cmdbuf, PPU_IMAGE_XSIZE | (PPU_IMAGE_YSIZE << 16));
	OUT(cmdbuf, 0x444051f0);
	OUT(cmdbuf, 0xffffffff);

	CMD_LOAD_STATES_START(cmdbuf, VIVS_SH_HALTI5_UNIFORMS(4), 4);
	OUT(cmdbuf, buffer_base + output_offset);
	OUT(cmdbuf, PPU_IMAGE_STRIDE);
	OUT(cmdbuf, PPU_IMAGE_XSIZE | (PPU_IMAGE_YSIZE << 16));
	OUT(cmdbuf, 0x444051f0);
	OUT(cmdbuf, 0xffffffff);

	CMD_LOAD_STATE(cmdbuf, VIVS_CL_CONFIG,
		       VIVS_CL_CONFIG_DIMENSIONS(2) |
			       VIVS_CL_CONFIG_VALUE_ORDER(3));
	CMD_LOAD_STATE(cmdbuf, VIVS_VS_ICACHE_INVALIDATE, 0x1f);
	CMD_LOAD_STATE(cmdbuf, VIVS_PS_VARYING_NUM_COMPONENTS(0), 0);
	CMD_LOAD_STATE(cmdbuf, VIVS_PS_TEMP_REGISTER_CONTROL,
		       shader_register_count);
	CMD_LOAD_STATE(cmdbuf, VIVS_PS_SAMPLER_BASE, 0x0);
	CMD_LOAD_STATE(cmdbuf, VIVS_PS_UNIFORM_BASE, 0x0);
	CMD_LOAD_STATE(cmdbuf, VIVS_PS_NEWRANGE_LOW, 0x0);
	CMD_LOAD_STATE(cmdbuf, VIVS_PS_NEWRANGE_HIGH, shader_size / 16);
	CMD_LOAD_STATE(cmdbuf, VIVS_PS_INST_ADDR, buffer_base + shader_offset);
	CMD_LOAD_STATE(cmdbuf, VIVS_SH_CONFIG, VIVS_SH_CONFIG_RTNE_ROUNDING);
	CMD_LOAD_STATE(cmdbuf, VIVS_VS_ICACHE_CONTROL,
		       VIVS_VS_ICACHE_CONTROL_ENABLE);
	CMD_LOAD_STATE(cmdbuf, VIVS_PS_ICACHE_COUNT, shader_size / 16 - 1);
	CMD_LOAD_STATE(cmdbuf, VIVS_PS_INPUT_COUNT, 0x1f01);
	CMD_LOAD_STATE(cmdbuf, VIVS_VS_HALTI5_UNK008A0, 0x0);
	CMD_LOAD_STATE(cmdbuf, VIVS_PA_VS_OUTPUT_COUNT, 0x0);
	CMD_LOAD_STATE(cmdbuf, VIVS_GL_VARYING_TOTAL_COMPONENTS, 0x0);
	CMD_LOAD_STATE(cmdbuf, VIVS_PS_CONTROL_EXT, 0x0);
	CMD_LOAD_STATE(cmdbuf, VIVS_VS_OUTPUT_COUNT, 0x1);
	CMD_LOAD_STATE(cmdbuf, VIVS_GL_HALTI5_SH_SPECIALS, 0x0);
	CMD_LOAD_STATE(cmdbuf, VIVS_PS_ICACHE_PREFETCH, 0x0);
	CMD_LOAD_STATE(cmdbuf, VIVS_CL_UNK00924, 0x0);
	CMD_LOAD_STATE(cmdbuf, VIVS_CL_THREAD_ALLOCATION, 0x1);

	CMD_LOAD_STATE(cmdbuf, VIVS_CL_GLOBAL_WORK_OFFSET_X, 0x0);
	CMD_LOAD_STATE(cmdbuf, VIVS_CL_GLOBAL_WORK_OFFSET_Y, 0x0);
	CMD_LOAD_STATE(cmdbuf, VIVS_CL_GLOBAL_WORK_OFFSET_Z, 0x0);

	CMD_LOAD_STATES_START(cmdbuf, VIVS_CL_WORKGROUP_COUNT_X, 9);
	OUT(cmdbuf, 0xf);
	OUT(cmdbuf, 0x5);
	OUT(cmdbuf, 0xffffffff);
	OUT(cmdbuf, 0x0);
	OUT(cmdbuf, 0x0);
	OUT(cmdbuf, 0x3ff);
	OUT(cmdbuf, 0x0);
	OUT(cmdbuf, 0x4);
	OUT(cmdbuf, 0x1);
	OUT(cmdbuf, 0x0);

	CMD_LOAD_STATE(cmdbuf, VIVS_CL_KICKER, 0xbadabeeb);
	CMD_LOAD_STATE(cmdbuf, VIVS_GL_FLUSH_CACHE,
		       VIVS_GL_FLUSH_CACHE_SHADER_L1 |
			       VIVS_GL_FLUSH_CACHE_UNK10 |
			       VIVS_GL_FLUSH_CACHE_UNK11);
}

static void etnaviv_flop_reset_ppu_fill_input(u32 *buffer, u32 size)
{
	memset32(buffer, 0x01010101, size / 4);
}

static void etnaviv_flop_reset_ppu_set_shader(u8 *dest)
{
	static const u32 inst[PPU_FLOP_RESET_INSTR_DWORD_COUNT] = {
		/* img_load.u8 r1, c0, r0.xy */
		0x78011779,
		0x39000804,
		0x00A90050,
		0x00000000,
		/* img_load.u8 r2, c0, r0.xy */
		0x78021779,
		0x39000804,
		0x00A90050,
		0x00000000,
		/* dp2x8 r1, r1, r2, c3_512 */
		0xB8017145,
		0x390018FC,
		0x01C90140,
		0x40390028,
		/* img_store.u8 r1, c2, r0.xy, r1 */
		0x380007BA,
		0x39001804,
		0x00A90050,
		0x00390018,
	};
	memcpy(dest, inst, sizeof(inst));
}

static const struct etnaviv_flop_reset_entry {
	u16 chip_model;
	u16 revision;
	u32 flags;
} etnaviv_flop_reset_db[] = {
	{
		.chip_model = 0x8000,
		.revision = 0x6205,
	},
};

bool etnaviv_flop_reset_ppu_require(const struct etnaviv_chip_identity *chip_id)
{
	const struct etnaviv_flop_reset_entry *e = etnaviv_flop_reset_db;

	for (int i = 0; i < ARRAY_SIZE(etnaviv_flop_reset_db); ++i, ++e) {
		if (chip_id->model == e->chip_model &&
		    chip_id->revision == e->revision)
			return true;
	}

	if (etnaviv_force_flop_reset) {
		if (!(chip_id->features & chipFeatures_PIPE_3D)) {
			pr_warn("Etnaviv: model: 0x%04x, revision: 0x%04x does not support PIPE_3D\n",
				chip_id->model, chip_id->revision);
			pr_warn("Request to force PPU flop reset ignored.\n");
			return false;
		}

		pr_info("Force PPU flop reset for model: 0x%04x, revision: 0x%04x\n",
			chip_id->model, chip_id->revision);
		return true;
	}

	return false;
}

static const u32 image_data_size = PPU_IMAGE_STRIDE * PPU_IMAGE_YSIZE;
static const u32 output_offset = ALIGN(image_data_size, 64);
static const u32 shader_offset = ALIGN(output_offset + image_data_size, 64);
static const u32 shader_size = PPU_FLOP_RESET_INSTR_DWORD_COUNT * sizeof(u32);
static const u32 shader_register_count = 3;
static const u32 buffer_size = shader_offset + shader_size;

int etnaviv_flop_reset_ppu_init(struct etnaviv_drm_private *priv)
{
	/* Get some space from the ring buffer to put the payload
	 * (input and output image, and shader), we keep this buffer
	 * for the whole life time the driver is bound
	 */
	priv->flop_reset_data_ppu = kzalloc_obj(*priv->flop_reset_data_ppu);

	if (!priv->flop_reset_data_ppu)
		return -ENOMEM;

	int ret = etnaviv_cmdbuf_init(priv->cmdbuf_suballoc,
				      priv->flop_reset_data_ppu, buffer_size);
	if (ret) {
		kfree(priv->flop_reset_data_ppu);
		return ret;
	}

	void *buffer_base = priv->flop_reset_data_ppu->vaddr;
	u32 *input_data = (u32 *)buffer_base;
	u8 *shader_data = (u8 *)buffer_base + shader_offset;

	etnaviv_flop_reset_ppu_fill_input(input_data, image_data_size);
	etnaviv_flop_reset_ppu_set_shader(shader_data);

	return 0;
}

void etnaviv_flop_reset_ppu_run(struct etnaviv_gpu *gpu)
{
	struct etnaviv_drm_private *priv = gpu->drm->dev_private;

	if (!priv->flop_reset_data_ppu) {
		dev_err(gpu->dev,
			"Oops: Flop reset data was not initialized, skipping\n");
		return;
	}

	u32 buffer_base = etnaviv_cmdbuf_get_va(priv->flop_reset_data_ppu,
						&gpu->mmu_context->cmdbuf_mapping);

	etnaviv_emit_flop_reset_state_ppu(&gpu->buffer, buffer_base, 0,
					  output_offset, shader_offset,
					  shader_size, shader_register_count);
}

/*
 * NN flop reset: run a minimal NN convolution to initialize hardware state.
 * This is required on NPU-only devices (VIPNano/VIPPico) to reset internal
 * flip-flop state. Based on galcore's gckHARDWARE_ResetFlopWithNN.
 *
 * The nn_data buffer layout (GPU VA mapped via sualloc):
 *   0x000: NN instruction (128 bytes)
 *   0x100: NN kernel coefficients (128 bytes)
 *   0x200: NN input data (64 bytes)
 *   0x300: NN output data (64 bytes)
 */

/* PS/PA/GL_API_MODE registers used by NPU paths -- definitions live in state.xml.h */

/* BSP NN instruction data for VIPPico v3 (customerID 0x99, INT8) */
static const u32 nn_flop_ins[32] = {
	0xA0100048, 0x001000C0, 0xC8000000, 0x00080080,
	0x02084001, 0x037FD200, 0xDFF6F000, 0xDFF6E000,
	0x00012004, 0x00000000, 0x00000000, 0x00000800,
	0x00000880, 0x00000000, 0x00000800, 0x00000000,
	0x00020003, 0x01000002, 0x00000000, 0x03FFFFFF,
	0x00000000, 0x03FFFFFF, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000
};

/* BSP NN kernel coefficients for VIPPico v3 (2x2x1 INT8 conv) */
static const u32 nn_flop_ker[32] = {
	0x01020411, 0x00000100, 0x00000000, 0x00000000,
	0x00000000, 0x26540781, 0x00000000, 0x00000069,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x0073FFE0, 0xC0003800, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000
};

/*
 * A311D (VIPNano-QI, customer 0x88) flop-reset template: a minimal 1x1 conv
 * (out 4x4x1) captured from a REAL mesa-emitted A311D NN_INST and verified to
 * execute on the A311D NN engine,
 * so the encoding is engine-valid -- the 0x88 NN format differs from the 0x99
 * nn_flop_ins above. inst[5/6/7] (kernel/in/out addr) are patched to the
 * flop-reset buffers, identical to the 0x99 path.
 */
static const u32 nn_flop_ins_a311d[32] = {
	0xa0100048, 0x00200100, 0xb8000000, 0x00200100,
	0x08104001, 0x03fffc00, 0xffff4000, 0xffff3000,
	0x00042004, 0x00000000, 0x00000000, 0x00000800,
	0x00000a00, 0x00000000, 0x00000800, 0x00000200,
	0x00040004, 0x00000004, 0x00000000, 0x03ffffff,
	0x00000000, 0x03ffffff, 0x00008080, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x03ffffff, 0x7f800000, 0xff800000, 0x00000000
};
/* A311D 1x1 kernel coefficients (mesa-compressed, 19-u32 nonzero prefix). */
static const u32 nn_flop_ker_a311d[19] = {
	0x00000040, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x6b000100, 0x00000a80, 0x00808080
};

/*
 * nn_flop_node / tp_flop_node are inserted into whichever CLIENT context is
 * current at the first idleloop after a load and are deliberately never
 * removed (the NN/TP engines retain state referencing those VAs).  A drm_mm
 * node must not outlive its drm_mm, and a client context dies when its last
 * reference goes -- at etnaviv_postclose(), at the context switch in
 * etnaviv_iommuv2_restore() once a recovery's etnaviv_hw_reset() has dropped
 * the GPU's own reference, or at unload -- so the GPU holds a reference on
 * the hosting context for the lifetime of the node and releases node,
 * mapping and reference together in etnaviv_gpu_unbind().  Before this every
 * such teardown tripped drm_mm_takedown()'s "Memory manager not clean during
 * takedown" WARN (TAINT_WARN, taint 1026 -> 1538) on the shipped driver.
 */
static void etnaviv_gpu_flop_node_pin(struct etnaviv_iommu_context **slot,
				      struct etnaviv_iommu_context *context)
{
	if (!*slot)
		*slot = etnaviv_iommu_context_get(context);
}

static void etnaviv_gpu_flop_node_release(struct etnaviv_gpu *gpu,
					  struct etnaviv_iommu_context **slot,
					  struct drm_mm_node *node)
{
	struct etnaviv_iommu_context *context = *slot;
	u64 off;

	if (!context)
		return;

	mutex_lock(&context->lock);
	if (drm_mm_node_allocated(node)) {
		/* the flop-reset pages were mapped one SZ_4K at a time */
		for (off = 0; off < node->size; off += SZ_4K)
			context->global->ops->unmap(context, node->start + off,
						    SZ_4K);
		dev_printk(KERN_DEBUG, gpu->dev,
			   "flop node 0x%08llx+0x%llx released with its context since qi:N1510\n",
			   (unsigned long long)node->start,
			   (unsigned long long)node->size);
		drm_mm_remove_node(node);
	}
	mutex_unlock(&context->lock);

	etnaviv_iommu_context_put(context);
	*slot = NULL;
}

void etnaviv_flop_reset_nn_run(struct etnaviv_gpu *gpu)
{
	struct etnaviv_cmdbuf *buffer = &gpu->buffer;
	struct etnaviv_iommu_context *context = gpu->mmu_context;
	struct drm_mm_node *nn_node = &gpu->nn_flop_node;
	void *data_cpu = gpu->nn_data_vaddr;
	dma_addr_t data_paddr = gpu->nn_data_paddr;
	u32 data_va, inst_va, ker_va, in_va, out_va;
	u32 *inst;
	u16 prefetch;
	u32 cmd_va;
	int i, ret;

	if (gpu->identity.nn_core_count == 0 || !data_cpu)
		return;

	/* NN flop reset: 0x99 (VIPPico) and 0x88 (VIPNano-QI/A311D) use DIFFERENT
	 * NN instruction encodings; each has its own captured template
	 * (nn_flop_ins / nn_flop_ins_a311d). Any other customer is unsupported.
	 */
	if (gpu->identity.customer_id != 0x99 &&
	    gpu->identity.customer_id != 0x88)
		return;

	/*
	 * Flop reset is a one-time hardware init. The NN engine retains
	 * register state from this reset and must not be re-initialized
	 * on every context switch -- the reserved VAs are stored in the
	 * gpu struct so they persist across client contexts. Use
	 * drm_mm_node_allocated() to detect previous success (handles
	 * partial completion where TP reset failed on a prior call).
	 */
	if (drm_mm_node_allocated(nn_node))
		return;

	/*
	 * Map the NN data page into GPU VA space above the VIP SRAM window.
	 * SRAM_REMAP_ADDRESS=0x400000 makes VAs [0x400000, 0x400000+sram_size)
	 * map to VIP SRAM instead of the MMU. Our data must be above this
	 * window so the NN engine reads/writes DDR via MMU, not SRAM.
	 */
	{
		u32 sram_end = 0x00400000 + gpu->identity.on_chip_sram_size;

		/* Align up to page boundary */
		sram_end = ALIGN(sram_end, PAGE_SIZE);
		if (sram_end < ETNAVIV_SOFTPIN_START_ADDRESS)
			sram_end = ETNAVIV_SOFTPIN_START_ADDRESS;

		mutex_lock(&context->lock);
		ret = drm_mm_insert_node_in_range(&context->mm, nn_node,
						  PAGE_SIZE, 0, 0,
						  sram_end,
						  U64_MAX, DRM_MM_INSERT_LOW);
	}
	mutex_unlock(&context->lock);
	if (ret) {
		dev_err(gpu->dev, "NN flop reset: VA alloc failed: %d\n", ret);
		return;
	}

	data_va = nn_node->start;
	ret = context->global->ops->map(context, data_va, data_paddr,
					PAGE_SIZE,
					ETNAVIV_PROT_READ | ETNAVIV_PROT_WRITE);
	if (ret) {
		dev_err(gpu->dev, "NN flop reset: IOMMU map failed: %d\n", ret);
		goto out_remove;
	}

	inst_va = data_va + 0x000;
	ker_va  = data_va + 0x100;
	in_va   = data_va + 0x200;
	out_va  = data_va + 0x300;

	/* Copy the per-chip NN instruction template and patch addresses.
	 * DW5/6/7 = kernel/in/out address are at the same offsets for both
	 * encodings, so the patching is shared. */
	inst = data_cpu;
	if (gpu->identity.customer_id == 0x88)
		memcpy(inst, nn_flop_ins_a311d, sizeof(nn_flop_ins_a311d));
	else
		memcpy(inst, nn_flop_ins, sizeof(nn_flop_ins));
	inst[5] = (ker_va >> 6) & 0x03FFFFFF;
	inst[6] = in_va;
	inst[7] = out_va;

	/* Copy NN kernel coefficients at offset 0x100 (per-chip). */
	if (gpu->identity.customer_id == 0x88)
		memcpy(data_cpu + 0x100, nn_flop_ker_a311d,
		       sizeof(nn_flop_ker_a311d));
	else
		memcpy(data_cpu + 0x100, nn_flop_ker, sizeof(nn_flop_ker));

	/* Fill input at offset 0x200: 6 bytes of 0x33 (3x2x1 INT8) */
	memset(data_cpu + 0x200, 0x33, 64);

	/* Pre-fill output at offset 0x300 with 0xAA to detect NN writes */
	memset(data_cpu + 0x300, 0xAA, 64);

	wmb();

	dev_info(gpu->dev,
		 "NN flop reset: inst[0..7]=%08x %08x %08x %08x %08x %08x %08x %08x\n",
		 inst[0], inst[1], inst[2], inst[3],
		 inst[4], inst[5], inst[6], inst[7]);
	dev_info(gpu->dev,
		 "NN flop reset: inst[8..15]=%08x %08x %08x %08x %08x %08x %08x %08x\n",
		 inst[8], inst[9], inst[10], inst[11],
		 inst[12], inst[13], inst[14], inst[15]);
	dev_info(gpu->dev,
		 "NN flop reset: data_paddr=0x%llx data_va=0x%08x\n",
		 (u64)data_paddr, data_va);

	/*
	 * Build the NNCmd in the ring buffer.
	 * SRAM_REMAP_ADDRESS=0x400000: VAs 0-0x3FFFFF → VIP SRAM,
	 * VAs >= 0x400000 → MMU. NN cache uses SRAM, data uses MMU.
	 *
	 * Note: GL registers like SRAM_REMAP and NN_CONFIG cannot be read
	 * via AHB on this chip (sync abort), but can be written via FE
	 * LOAD_STATE commands.
	 */
#define LS(reg, val) do {					\
	cmd[i++] = VIV_FE_LOAD_STATE_HEADER_OP_LOAD_STATE |	\
		   VIV_FE_LOAD_STATE_HEADER_COUNT(1) |		\
		   VIV_FE_LOAD_STATE_HEADER_OFFSET(		\
			(reg) >> VIV_FE_LOAD_STATE_HEADER_OFFSET__SHR); \
	cmd[i++] = (val);					\
} while (0)

	{
		u32 *cmd = buffer->vaddr;

		i = 0;
		/*
		 * HI_REORDER fix: set bit 6 of reg 0x0090 for NN chips
		 * without AXI SRAM. Cannot read this register via AHB
		 * (sync abort), so write via FE LOAD_STATE. After reset
		 * the register is 0, so just write 0x40.
		 */
		LS(VIVS_HI_COMPRESSION_FLAGS, 0x40);
		/*
		 * Flush MMU TLB: new IOMMU mapping was just created
		 * for the NN data page. Without this, the GPU's TLB
		 * may not see the mapping and NN reads/writes go to
		 * the safe address.  On 0x99 the MMU walks the master TLB
		 * latched at restore: sync it now that the data page is
		 * mapped (the context's own address elsewhere).
		 */
		LS(VIVS_MMUv2_CONFIGURATION,
		   VIVS_MMUv2_CONFIGURATION_MODE_MASK |
		   VIVS_MMUv2_CONFIGURATION_FLUSH_FLUSH |
		   etnaviv_iommuv2_sync_hw_mtlb(context));
		/* WAIT for TLB flush to complete (no PE for STALL) */
		cmd[i++] = VIV_FE_WAIT_HEADER_OP_WAIT | 32000;
		cmd[i++] = 0; /* pad to 64-bit alignment */
		/*
		 * PA_SYSTEM_MODE and GL_API_MODE must be set before
		 * NN_INST_ADDR — without OPENCL mode the NN engine
		 * ignores NN_INST_ADDR writes entirely.
		 */
		LS(VIVS_PA_SYSTEM_MODE, 0x11);
		LS(VIVS_GL_API_MODE, VIVS_GL_API_MODE_OPENCL);
		LS(VIVS_GL_SRAM_REMAP_ADDRESS, 0x00400000);
		LS(VIVS_GL_SRAM_REMAP_ADDRESS, 0x00400000);
		LS(VIVS_GL_OCB_REMAP_START, 0x0);
		LS(VIVS_GL_OCB_REMAP_END, 0x0);
		/* A311D (0x88) uses FE-stall at NN_INST, NOT SMALL_BATCH (the
		 * 0x99/VIPPico completion mode). With SMALL_BATCH off, the FE
		 * naturally waits for the NN op before the END. */
		LS(VIVS_GL_NN_CONFIG,
		   etnaviv_npu_nn_config(gpu,
			gpu->identity.customer_id == 0x88 ?
			0 : VIVS_GL_NN_CONFIG_SMALL_BATCH));
		LS(VIVS_GL_UNK03950, 0x0);
		LS(VIVS_GL_SHADER_INDEX, 0x0);
		LS(VIVS_PS_NN_INST_ADDR, (inst_va >> 6) << 6);
		LS(VIVS_PS_UNK10A4, 0x0);
		/*
		 * No FLUSH_CACHE here! SMALL_BATCH doesn't stall the
		 * FE on NN_INST_ADDR on this chip, so FE would race
		 * ahead to FLUSH_CACHE while the NN is still running,
		 * causing the SH/FE to hang permanently. Instead we
		 * END here, poll for NN idle, then issue FLUSH_CACHE
		 * in a separate FE execution.
		 */
		cmd[i++] = VIV_FE_END_HEADER_OP_END;
		cmd[i++] = 0;

		buffer->user_size = i * 4;
	}
#undef LS

	prefetch = buffer->user_size / 8;
	cmd_va = etnaviv_cmdbuf_get_va(buffer,
				       &gpu->mmu_context->cmdbuf_mapping);

	/* Wait for FE to be fully idle before kicking */
	if (etnaviv_gpu_wait_idle(gpu, 200)) {
		dev_warn(gpu->dev,
			 "NN flop reset: FE not idle before kick, idle=0x%08x\n",
			 gpu_read(gpu, VIVS_HI_IDLE_STATE));
	}

	{
		u32 *cmd = buffer->vaddr;
		dev_info(gpu->dev,
			 "NN flop reset: cmd_va=0x%08x data_va=0x%08x idle=0x%08x prefetch=%u\n",
			 cmd_va, data_va, gpu_read(gpu, VIVS_HI_IDLE_STATE), prefetch);
		dev_info(gpu->dev,
			 "NN flop reset: cmd[0..7]=%08x %08x %08x %08x %08x %08x %08x %08x\n",
			 cmd[0], cmd[1], cmd[2], cmd[3],
			 cmd[4], cmd[5], cmd[6], cmd[7]);
	}

	etnaviv_gpu_start_fe(gpu, cmd_va, prefetch);

	/*
	 * Poll for NN idle. SMALL_BATCH doesn't stall the FE on this
	 * chip, so the FE reaches END while the NN is still running.
	 * We must wait for the NN to complete before issuing FLUSH_CACHE.
	 */
	for (i = 0; i < 50000; i++) {
		u32 idle = gpu_read(gpu, VIVS_HI_IDLE_STATE);

		if (idle == 0x7FFFFFFF)
			break;
		udelay(10);
	}

	{
		u32 idle = gpu_read(gpu, VIVS_HI_IDLE_STATE);
		u32 dma = gpu_read(gpu, VIVS_FE_DMA_ADDRESS);
		u8 *out = data_cpu + 0x300;

		dev_info(gpu->dev,
			 "NN flop reset: after NN idle=0x%08x dma=0x%08x loops=%d out=[%02x %02x %02x %02x %02x %02x %02x %02x]\n",
			 idle, dma, i, out[0], out[1], out[2], out[3],
			 out[4], out[5], out[6], out[7]);

		if (idle != 0x7FFFFFFF) {
			dev_warn(gpu->dev,
				 "NN flop reset: NN did not complete, mmu_status=0x%08x exc[0..3]=%08x %08x %08x %08x\n",
				 gpu_read(gpu, VIVS_MMUv2_STATUS),
				 gpu_read(gpu, VIVS_MMUv2_EXCEPTION_ADDR(0)),
				 gpu_read(gpu, VIVS_MMUv2_EXCEPTION_ADDR(1)),
				 gpu_read(gpu, VIVS_MMUv2_EXCEPTION_ADDR(2)),
				 gpu_read(gpu, VIVS_MMUv2_EXCEPTION_ADDR(3)));
			goto out_unmap;
		}
	}

	/*
	 * NN completed. Now issue FLUSH_CACHE in a separate FE
	 * execution — safe because SH is idle now.
	 */
	{
		u32 *cmd = buffer->vaddr;

		i = 0;
		cmd[i++] = VIV_FE_LOAD_STATE_HEADER_OP_LOAD_STATE |
			   VIV_FE_LOAD_STATE_HEADER_COUNT(1) |
			   VIV_FE_LOAD_STATE_HEADER_OFFSET(
				VIVS_GL_FLUSH_CACHE >> VIV_FE_LOAD_STATE_HEADER_OFFSET__SHR);
		cmd[i++] = 0x00000C23;
		cmd[i++] = VIV_FE_LOAD_STATE_HEADER_OP_LOAD_STATE |
			   VIV_FE_LOAD_STATE_HEADER_COUNT(1) |
			   VIV_FE_LOAD_STATE_HEADER_OFFSET(
				VIVS_GL_FLUSH_CACHE >> VIV_FE_LOAD_STATE_HEADER_OFFSET__SHR);
		cmd[i++] = 0x00000C23;
		cmd[i++] = VIV_FE_END_HEADER_OP_END;
		cmd[i++] = 0;

		buffer->user_size = i * 4;
		prefetch = buffer->user_size / 8;
		etnaviv_gpu_start_fe(gpu, cmd_va, prefetch);

		if (etnaviv_gpu_wait_idle(gpu, 200))
			dev_warn(gpu->dev,
				 "NN flop reset: FLUSH_CACHE timeout idle=0x%08x\n",
				 gpu_read(gpu, VIVS_HI_IDLE_STATE));
		else
			dev_info(gpu->dev, "NN flop reset: FLUSH_CACHE OK\n");
	}

	/*
	 * Second NN run: verify we can run another NN operation after
	 * FLUSH_CACHE. Reset output and re-run the same instruction.
	 */
	{
		u8 *out = data_cpu + 0x300;

		memset(data_cpu + 0x300, 0xBB, 64);
		wmb();

		/* Re-build the NNCmd (same as above) */
		i = 0;
#define LS(reg, val) do { \
	cmd[i++] = VIV_FE_LOAD_STATE_HEADER_OP_LOAD_STATE | \
		   VIV_FE_LOAD_STATE_HEADER_COUNT(1) | \
		   VIV_FE_LOAD_STATE_HEADER_OFFSET( \
			(reg) >> VIV_FE_LOAD_STATE_HEADER_OFFSET__SHR); \
	cmd[i++] = (val); \
} while (0)
		{
			u32 *cmd = buffer->vaddr;

			LS(VIVS_PA_SYSTEM_MODE, 0x11);
			LS(VIVS_GL_API_MODE, VIVS_GL_API_MODE_OPENCL);
			LS(VIVS_GL_SRAM_REMAP_ADDRESS, 0x00400000);
			LS(VIVS_GL_SRAM_REMAP_ADDRESS, 0x00400000);
			LS(VIVS_GL_OCB_REMAP_START, 0x0);
			LS(VIVS_GL_OCB_REMAP_END, 0x0);
			LS(VIVS_GL_NN_CONFIG,
			   etnaviv_npu_nn_config(gpu, 0x10));
			LS(VIVS_GL_SHADER_INDEX, 0x0);
			LS(VIVS_PS_NN_INST_ADDR, (inst_va >> 6) << 6);
			LS(VIVS_PS_UNK10A4, 0x0);
			cmd[i++] = VIV_FE_END_HEADER_OP_END;
			cmd[i++] = 0;

			buffer->user_size = i * 4;
			prefetch = buffer->user_size / 8;
			etnaviv_gpu_start_fe(gpu, cmd_va, prefetch);
		}
#undef LS

		for (i = 0; i < 50000; i++) {
			u32 idle = gpu_read(gpu, VIVS_HI_IDLE_STATE);
			if (idle == 0x7FFFFFFF)
				break;
			udelay(10);
		}

		dev_info(gpu->dev,
			 "NN flop reset 2nd: idle=0x%08x loops=%d out=[%02x %02x %02x %02x]\n",
			 gpu_read(gpu, VIVS_HI_IDLE_STATE), i,
			 out[0], out[1], out[2], out[3]);

		/* FLUSH_CACHE after 2nd run */
		{
			u32 *cmd = buffer->vaddr;
			i = 0;
			cmd[i++] = VIV_FE_LOAD_STATE_HEADER_OP_LOAD_STATE |
				   VIV_FE_LOAD_STATE_HEADER_COUNT(1) |
				   VIV_FE_LOAD_STATE_HEADER_OFFSET(
					VIVS_GL_FLUSH_CACHE >> VIV_FE_LOAD_STATE_HEADER_OFFSET__SHR);
			cmd[i++] = 0x00000C23;
			cmd[i++] = VIV_FE_LOAD_STATE_HEADER_OP_LOAD_STATE |
				   VIV_FE_LOAD_STATE_HEADER_COUNT(1) |
				   VIV_FE_LOAD_STATE_HEADER_OFFSET(
					VIVS_GL_FLUSH_CACHE >> VIV_FE_LOAD_STATE_HEADER_OFFSET__SHR);
			cmd[i++] = 0x00000C23;
			cmd[i++] = VIV_FE_END_HEADER_OP_END;
			cmd[i++] = 0;

			buffer->user_size = i * 4;
			prefetch = buffer->user_size / 8;
			etnaviv_gpu_start_fe(gpu, cmd_va, prefetch);

			if (etnaviv_gpu_wait_idle(gpu, 200))
				dev_warn(gpu->dev,
					 "NN flop reset 2nd: FLUSH_CACHE timeout idle=0x%08x\n",
					 gpu_read(gpu, VIVS_HI_IDLE_STATE));
			else
				dev_info(gpu->dev, "NN flop reset 2nd: FLUSH_CACHE OK\n");
		}
	}

	/*
	 * Keep the NN data page mapped in GPU VA space. The NN/TP engines
	 * retain stale register state referencing the flop reset's VAs.
	 * If we unmap, subsequent mesa TP/NN operations hit MMU faults
	 * at these stale addresses (observed: fault at 0x00480400).
	 * The DMA-coherent page persists for the GPU's lifetime anyway.
	 */

	/*
	 * Stage 2 (A311D batching re-enable): stage the flop-reset op in the
	 * CROSS-CONTEXT flop-reset DDR flat-map (ETNAVIV_FLOP_RESET_VA, mapped
	 * into EVERY MMUv2 context by etnaviv_iommu_install_flop_reset). The
	 * per-context DDR nn_data above is mapped only in this init context, so
	 * a per-submit emission from a client context would MMU-fault on it.
	 * DDR-backed (NOT the AXI-SRAM/OCB flat-map): audit y6 proved the NN
	 * cannot fetch a descriptor from the on-chip OCB region (AXI-SRAM
	 * descriptor never completed, MC stuck busy). gpu->nn_flop_inst_va != 0
	 * then activates the per-submit emission in etnaviv_buffer_v8_qi.c.
	 */
	if (gpu->identity.customer_id == 0x88 && context->global->flop_cpu) {
		void *base = context->global->flop_cpu;
		u32 va = ETNAVIV_FLOP_RESET_VA;
		u32 *fi = base;

		memcpy(fi, nn_flop_ins_a311d, sizeof(nn_flop_ins_a311d));
		fi[5] = ((va + 0x100) >> 6) & 0x03FFFFFF; /* kernel coef */
		fi[6] = va + 0x200;                        /* input */
		fi[7] = va + 0x300;                        /* output */
		memcpy((u8 *)base + 0x100, nn_flop_ker_a311d,
		       sizeof(nn_flop_ker_a311d));
		memset((u8 *)base + 0x200, 0x00, 64);      /* input (garbage OK) */
		memset((u8 *)base + 0x300, 0xAA, 64);      /* output (discarded) */
		wmb();
		gpu->nn_flop_inst_va = va;
		dev_info(gpu->dev,
			 "Stage2: DDR flop-reset staged at VA=0x%08x (dma=0x%llx)\n",
			 va, (unsigned long long)context->global->flop_dma);
	}

	/* nn_flop_node stays in this context's drm_mm: keep the context alive */
	etnaviv_gpu_flop_node_pin(&gpu->nn_flop_ctx, context);
	return;

out_unmap:
	context->global->ops->unmap(context, data_va, PAGE_SIZE);
out_remove:
	mutex_lock(&context->lock);
	drm_mm_remove_node(nn_node);
	mutex_unlock(&context->lock);
}

/*
 * TP flop reset: run a minimal TP transpose to initialize TP hardware state.
 * Required on VIPPico v3 (customerID 0x99) and VIPNano-SI+ (0x88) where
 * TP flip-flops are in undefined state after power-on.
 * Based on galcore's gckHARDWARE_ResetFlopWithTP.
 *
 * Data layout within the nn_data buffer (2 pages):
 *   0x400: TP instructions (8 cores x 128 bytes = 1024 bytes)
 *   0x800: TP input (64 bytes)
 *   0x840: TP output (64 bytes)
 *   0x1000: TP kernel (2048 bytes)
 */

/* TP dimensions: 1x1x2 input, 1x1x2 kernel (64 units), 1x64x1 output */
#define TP_CORE_COUNT		8

/*
 * BSP TP instruction template for VIPPico v3 (customerID 0x99, INT8).
 * 8 cores x 32 dwords each. Words [10], [11], [13] are patched with
 * GPU addresses for input, kernel, and output respectively.
 * Word [12] has the chain bit: 0xC0000002 for cores 0-6, 0x80000002 for core 7.
 * Kernel addresses differ per core (+0x100 each), output addresses differ (+8 each).
 */
static const u32 tp_flop_ins[256] = {
	/* Core 0 */
	0x00000001, 0x00020001, 0x00000001, 0x00000001,
	0x00000000, 0x00000000, 0xA0000E1B, 0x00000000,
	0x00010001, 0x00010001, 0xDFF6F000, 0xDFF62000,
	0xC0000002, 0xDFF6E000, 0x00000000, 0x00000000,
	0x00010001, 0x00000000, 0x00000000, 0x00010001,
	0x00000001, 0x00000000, 0x00010008, 0x00000000,
	0x0000240A, 0x00000000, 0x03FFFFFF, 0x00000000,
	0x03FFFFFF, 0x00000000, 0x00008100, 0x00000000,
	/* Core 1 */
	0x00000001, 0x00020001, 0x00000001, 0x00000001,
	0x00000000, 0x00000000, 0xA0000E1B, 0x00000000,
	0x00010001, 0x00010001, 0xDFF6F000, 0xDFF62100,
	0xC0000002, 0xDFF6E008, 0x00000000, 0x00000000,
	0x00010001, 0x00000000, 0x00000000, 0x00010001,
	0x00000001, 0x00000000, 0x00010008, 0x00000000,
	0x0000240A, 0x00000000, 0x03FFFFFF, 0x00000000,
	0x03FFFFFF, 0x00000000, 0x00008100, 0x00000000,
	/* Core 2 */
	0x00000001, 0x00020001, 0x00000001, 0x00000001,
	0x00000000, 0x00000000, 0xA0000E1B, 0x00000000,
	0x00010001, 0x00010001, 0xDFF6F000, 0xDFF62200,
	0xC0000002, 0xDFF6E010, 0x00000000, 0x00000000,
	0x00010001, 0x00000000, 0x00000000, 0x00010001,
	0x00000001, 0x00000000, 0x00010008, 0x00000000,
	0x0000240A, 0x00000000, 0x03FFFFFF, 0x00000000,
	0x03FFFFFF, 0x00000000, 0x00008100, 0x00000000,
	/* Core 3 */
	0x00000001, 0x00020001, 0x00000001, 0x00000001,
	0x00000000, 0x00000000, 0xA0000E1B, 0x00000000,
	0x00010001, 0x00010001, 0xDFF6F000, 0xDFF62300,
	0xC0000002, 0xDFF6E018, 0x00000000, 0x00000000,
	0x00010001, 0x00000000, 0x00000000, 0x00010001,
	0x00000001, 0x00000000, 0x00010008, 0x00000000,
	0x0000240A, 0x00000000, 0x03FFFFFF, 0x00000000,
	0x03FFFFFF, 0x00000000, 0x00008100, 0x00000000,
	/* Core 4 */
	0x00000001, 0x00020001, 0x00000001, 0x00000001,
	0x00000000, 0x00000000, 0xA0000E1B, 0x00000000,
	0x00010001, 0x00010001, 0xDFF6F000, 0xDFF62400,
	0xC0000002, 0xDFF6E020, 0x00000000, 0x00000000,
	0x00010001, 0x00000000, 0x00000000, 0x00010001,
	0x00000001, 0x00000000, 0x00010008, 0x00000000,
	0x0000240A, 0x00000000, 0x03FFFFFF, 0x00000000,
	0x03FFFFFF, 0x00000000, 0x00008100, 0x00000000,
	/* Core 5 */
	0x00000001, 0x00020001, 0x00000001, 0x00000001,
	0x00000000, 0x00000000, 0xA0000E1B, 0x00000000,
	0x00010001, 0x00010001, 0xDFF6F000, 0xDFF62500,
	0xC0000002, 0xDFF6E028, 0x00000000, 0x00000000,
	0x00010001, 0x00000000, 0x00000000, 0x00010001,
	0x00000001, 0x00000000, 0x00010008, 0x00000000,
	0x0000240A, 0x00000000, 0x03FFFFFF, 0x00000000,
	0x03FFFFFF, 0x00000000, 0x00008100, 0x00000000,
	/* Core 6 */
	0x00000001, 0x00020001, 0x00000001, 0x00000001,
	0x00000000, 0x00000000, 0xA0000E1B, 0x00000000,
	0x00010001, 0x00010001, 0xDFF6F000, 0xDFF62600,
	0xC0000002, 0xDFF6E030, 0x00000000, 0x00000000,
	0x00010001, 0x00000000, 0x00000000, 0x00010001,
	0x00000001, 0x00000000, 0x00010008, 0x00000000,
	0x0000240A, 0x00000000, 0x03FFFFFF, 0x00000000,
	0x03FFFFFF, 0x00000000, 0x00008100, 0x00000000,
	/* Core 7 (last: chain bit = 0) */
	0x00000001, 0x00020001, 0x00000001, 0x00000001,
	0x00000000, 0x00000000, 0xA0000E1B, 0x00000000,
	0x00010001, 0x00010001, 0xDFF6F000, 0xDFF62700,
	0x80000002, 0xDFF6E038, 0x00000000, 0x00000000,
	0x00010001, 0x00000000, 0x00000000, 0x00010001,
	0x00000001, 0x00000000, 0x00010008, 0x00000000,
	0x0000240A, 0x00000000, 0x03FFFFFF, 0x00000000,
	0x03FFFFFF, 0x00000000, 0x00008100, 0x00000000,
};

/*
 * BSP TP kernel data for VIPPico v3 (0x99).
 * 512 dwords = 2048 bytes (TPkerLen=0x800).
 * 8 blocks of 64 dwords each. Each block has a header word (0x21),
 * followed by zeros and two sets of {0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F}.
 */
static const u32 tp_flop_ker[512] = {
	/* Block 0 */
	0x00000021, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	/* Block 1 */
	0x00000021, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	/* Block 2 */
	0x00000021, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	/* Block 3 */
	0x00000021, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	/* Block 4 */
	0x00000021, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	/* Block 5 */
	0x00000021, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	/* Block 6 */
	0x00000021, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	/* Block 7 */
	0x00000021, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0xFFFFFFF0, 0xFFFFFFFF, 0x0000000F, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
};

void etnaviv_flop_reset_tp_run(struct etnaviv_gpu *gpu)
{
	struct etnaviv_cmdbuf *buffer = &gpu->buffer;
	struct etnaviv_iommu_context *context = gpu->mmu_context;
	struct drm_mm_node *tp_node = &gpu->tp_flop_node;
	void *data_cpu = gpu->nn_data_vaddr;
	dma_addr_t data_paddr = gpu->nn_data_paddr;
	u32 data_va, inst_va, ker_va, in_va, out_va;
	u32 *inst;
	u16 prefetch;
	u32 cmd_va;
	u32 ker_anchor, out_anchor;
	int i, k, ret;

	if (gpu->identity.nn_core_count == 0 || !data_cpu)
		return;

	/* Only for customerID 0x99 (S905D3 VIPPico v3).
	 * A311D (0x88, VIPNano-QI) has 4 TP cores vs 8 in S905D3, with
	 * different TP instruction encoding.  The current tp_flop_ins[]
	 * template is S905D3-specific and crashes A311D by accessing
	 * nonexistent TP cores 4-7.  Disable until A311D template is added.
	 */
	if (gpu->identity.customer_id != 0x99)
		return;

	/*
	 * Flop reset is a one-time hardware init. The TP engine retains
	 * register state referencing the reserved VAs, so the mapping and
	 * its drm_mm node live in the gpu struct across the driver's
	 * lifetime. Use drm_mm_node_allocated() to detect previous success.
	 */
	if (drm_mm_node_allocated(tp_node))
		return;

	/*
	 * Map 2 pages into GPU VA space for TP data.
	 * Page 1: TP instructions (0x400), TP input (0x800), TP output (0x840)
	 * Page 2: TP kernel (0x1000)
	 */
	{
		u32 sram_end = 0x00400000 + gpu->identity.on_chip_sram_size;

		sram_end = ALIGN(sram_end, PAGE_SIZE);
		if (sram_end < ETNAVIV_SOFTPIN_START_ADDRESS)
			sram_end = ETNAVIV_SOFTPIN_START_ADDRESS;

		mutex_lock(&context->lock);
		ret = drm_mm_insert_node_in_range(&context->mm, tp_node,
						  ETNAVIV_FLOP_DATA_SIZE, 0, 0,
						  sram_end,
						  U64_MAX, DRM_MM_INSERT_LOW);
	}
	mutex_unlock(&context->lock);
	if (ret) {
		dev_err(gpu->dev, "TP flop reset: VA alloc failed: %d\n", ret);
		return;
	}

	data_va = tp_node->start;
	/* Map each page individually (IOMMU only supports SZ_4K per call) */
	ret = context->global->ops->map(context, data_va, data_paddr,
					SZ_4K,
					ETNAVIV_PROT_READ | ETNAVIV_PROT_WRITE);
	if (ret) {
		dev_err(gpu->dev, "TP flop reset: IOMMU map page 0 failed: %d\n", ret);
		goto out_remove;
	}
	ret = context->global->ops->map(context, data_va + SZ_4K,
					data_paddr + SZ_4K,
					SZ_4K,
					ETNAVIV_PROT_READ | ETNAVIV_PROT_WRITE);
	if (ret) {
		dev_err(gpu->dev, "TP flop reset: IOMMU map page 1 failed: %d\n", ret);
		goto out_unmap_p0;
	}

	inst_va = data_va + 0x400;
	in_va   = data_va + 0x800;
	out_va  = data_va + 0x840;
	ker_va  = data_va + 0x1000;

	/* Copy TP instructions and patch addresses */
	inst = data_cpu + 0x400;
	memcpy(inst, tp_flop_ins, sizeof(tp_flop_ins));

	/*
	 * Patch per-core addresses in TP instructions.
	 * BSP patches: word[10] = inputAddress (same for all cores)
	 *              word[11] = kernelAddress + (orig[11] - anchor)
	 *              word[13] = outputAddress + (orig[13] - anchor)
	 * Anchors are from the BSP template's core 0 values.
	 */
	ker_anchor = tp_flop_ins[11]; /* 0xDFF62000 */
	out_anchor = tp_flop_ins[13]; /* 0xDFF6E000 */
	for (k = 0; k < TP_CORE_COUNT; k++) {
		u32 orig_ker = tp_flop_ins[k * 32 + 11];
		u32 orig_out = tp_flop_ins[k * 32 + 13];

		inst[k * 32 + 10] = in_va;
		inst[k * 32 + 11] = ker_va + (orig_ker - ker_anchor);
		inst[k * 32 + 13] = out_va + (orig_out - out_anchor);
	}

	/* Copy TP kernel at offset 0x1000 */
	memcpy(data_cpu + 0x1000, tp_flop_ker, sizeof(tp_flop_ker));

	/* Fill TP input at offset 0x800: 2 bytes of 0x33 (1x1x2 INT8) */
	memset(data_cpu + 0x800, 0x33, 64);

	/* Pre-fill TP output at offset 0x840 with 0xCC to detect writes */
	memset(data_cpu + 0x840, 0xCC, 64);

	wmb();

	dev_info(gpu->dev,
		 "TP flop reset: inst_va=0x%08x ker_va=0x%08x in_va=0x%08x out_va=0x%08x\n",
		 inst_va, ker_va, in_va, out_va);

	/*
	 * Build the TPCmd in the ring buffer.
	 * For each core: SRAM_REMAP, OCB_REMAP_START/END, TP_CONFIG=2,
	 * UNK03950=8, SHADER_INDEX=0, TP_INST_ADDR with chain bit.
	 * Last core: UNK03950=0, no chain bit.
	 * Then: PS_UNK10A4=0, END (poll idle, then FLUSH_CACHE separately).
	 */
#define LS(reg, val) do {					\
	cmd[i++] = VIV_FE_LOAD_STATE_HEADER_OP_LOAD_STATE |	\
		   VIV_FE_LOAD_STATE_HEADER_COUNT(1) |		\
		   VIV_FE_LOAD_STATE_HEADER_OFFSET(		\
			(reg) >> VIV_FE_LOAD_STATE_HEADER_OFFSET__SHR); \
	cmd[i++] = (val);					\
} while (0)

	{
		u32 *cmd = buffer->vaddr;
		u32 core_inst_va;

		i = 0;

		/*
		 * HI_COMPRESSION_FLAGS and MMU TLB flush, same as NN reset
		 * (0x99: the latched master TLB, synced after the TP pages
		 * were mapped).
		 */
		LS(VIVS_HI_COMPRESSION_FLAGS, 0x40);
		LS(VIVS_MMUv2_CONFIGURATION,
		   VIVS_MMUv2_CONFIGURATION_MODE_MASK |
		   VIVS_MMUv2_CONFIGURATION_FLUSH_FLUSH |
		   etnaviv_iommuv2_sync_hw_mtlb(context));
		cmd[i++] = VIV_FE_WAIT_HEADER_OP_WAIT | 32000;
		cmd[i++] = 0;
		LS(VIVS_PA_SYSTEM_MODE, 0x11);
		LS(VIVS_GL_API_MODE, VIVS_GL_API_MODE_OPENCL);

		for (k = 0; k < TP_CORE_COUNT; k++) {
			LS(VIVS_GL_SRAM_REMAP_ADDRESS, 0x00400000);
			LS(VIVS_GL_OCB_REMAP_START, 0x0);
			LS(VIVS_GL_OCB_REMAP_END, 0x0);
			LS(VIVS_GL_TP_CONFIG, 0x2);

			if (k < TP_CORE_COUNT - 1) {
				LS(VIVS_GL_UNK03950, 0x8);
				LS(VIVS_GL_SHADER_INDEX, 0x0);

				/* TP_INST_ADDR with chain bit for cores 0..6 */
				core_inst_va = ((inst_va + k * 128) & 0xFFFFFFC0) | 0x1;
				LS(VIVS_PS_TP_INST_ADDR, core_inst_va);
			} else {
				/* Last core: UNK03950=0, no chain bit */
				LS(VIVS_GL_UNK03950, 0x0);
				LS(VIVS_GL_SHADER_INDEX, 0x0);

				core_inst_va = (inst_va + k * 128) & 0xFFFFFFC0;
				LS(VIVS_PS_TP_INST_ADDR, core_inst_va);
			}
		}

		LS(VIVS_PS_UNK10A4, 0x0);
		cmd[i++] = VIV_FE_END_HEADER_OP_END;
		cmd[i++] = 0;

		buffer->user_size = i * 4;
	}
#undef LS

	prefetch = buffer->user_size / 8;
	cmd_va = etnaviv_cmdbuf_get_va(buffer,
				       &gpu->mmu_context->cmdbuf_mapping);

	if (etnaviv_gpu_wait_idle(gpu, 200)) {
		dev_warn(gpu->dev,
			 "TP flop reset: FE not idle before kick, idle=0x%08x\n",
			 gpu_read(gpu, VIVS_HI_IDLE_STATE));
	}

	dev_info(gpu->dev,
		 "TP flop reset: cmd_va=0x%08x idle=0x%08x prefetch=%u\n",
		 cmd_va, gpu_read(gpu, VIVS_HI_IDLE_STATE), prefetch);

	etnaviv_gpu_start_fe(gpu, cmd_va, prefetch);

	/* Poll for TP idle */
	for (i = 0; i < 50000; i++) {
		u32 idle = gpu_read(gpu, VIVS_HI_IDLE_STATE);

		if (idle == 0x7FFFFFFF)
			break;
		udelay(10);
	}

	{
		u32 idle = gpu_read(gpu, VIVS_HI_IDLE_STATE);
		u8 *out = data_cpu + 0x840;

		dev_info(gpu->dev,
			 "TP flop reset: idle=0x%08x loops=%d out=[%02x %02x %02x %02x %02x %02x %02x %02x]\n",
			 idle, i, out[0], out[1], out[2], out[3],
			 out[4], out[5], out[6], out[7]);

		if (idle != 0x7FFFFFFF) {
			dev_warn(gpu->dev,
				 "TP flop reset: TP did not complete, mmu_status=0x%08x exc[0..3]=%08x %08x %08x %08x\n",
				 gpu_read(gpu, VIVS_MMUv2_STATUS),
				 gpu_read(gpu, VIVS_MMUv2_EXCEPTION_ADDR(0)),
				 gpu_read(gpu, VIVS_MMUv2_EXCEPTION_ADDR(1)),
				 gpu_read(gpu, VIVS_MMUv2_EXCEPTION_ADDR(2)),
				 gpu_read(gpu, VIVS_MMUv2_EXCEPTION_ADDR(3)));
			goto out_unmap;
		}
	}

	/* FLUSH_CACHE after TP completion */
	{
		u32 *cmd = buffer->vaddr;

		i = 0;
		cmd[i++] = VIV_FE_LOAD_STATE_HEADER_OP_LOAD_STATE |
			   VIV_FE_LOAD_STATE_HEADER_COUNT(1) |
			   VIV_FE_LOAD_STATE_HEADER_OFFSET(
				VIVS_GL_FLUSH_CACHE >> VIV_FE_LOAD_STATE_HEADER_OFFSET__SHR);
		cmd[i++] = 0x00000C23;
		cmd[i++] = VIV_FE_LOAD_STATE_HEADER_OP_LOAD_STATE |
			   VIV_FE_LOAD_STATE_HEADER_COUNT(1) |
			   VIV_FE_LOAD_STATE_HEADER_OFFSET(
				VIVS_GL_FLUSH_CACHE >> VIV_FE_LOAD_STATE_HEADER_OFFSET__SHR);
		cmd[i++] = 0x00000C23;
		cmd[i++] = VIV_FE_END_HEADER_OP_END;
		cmd[i++] = 0;

		buffer->user_size = i * 4;
		prefetch = buffer->user_size / 8;
		etnaviv_gpu_start_fe(gpu, cmd_va, prefetch);

		if (etnaviv_gpu_wait_idle(gpu, 200))
			dev_warn(gpu->dev,
				 "TP flop reset: FLUSH_CACHE timeout idle=0x%08x\n",
				 gpu_read(gpu, VIVS_HI_IDLE_STATE));
		else
			dev_info(gpu->dev, "TP flop reset: FLUSH_CACHE OK\n");
	}

	/*
	 * Keep TP data pages mapped. gpu->tp_flop_node is persistent, so
	 * the drm_mm rbtree has a valid long-lived pointer that will not
	 * be invalidated by stack reuse. The node is detected on the next
	 * call via drm_mm_node_allocated() and the function returns early.
	 * The context that hosts it is pinned until etnaviv_gpu_unbind().
	 */
	etnaviv_gpu_flop_node_pin(&gpu->tp_flop_ctx, context);
	return;

out_unmap:
	context->global->ops->unmap(context, data_va + SZ_4K, SZ_4K);
out_unmap_p0:
	context->global->ops->unmap(context, data_va, SZ_4K);
out_remove:
	mutex_lock(&context->lock);
	drm_mm_remove_node(tp_node);
	mutex_unlock(&context->lock);
}

void etnaviv_flop_reset_npu_fini(struct etnaviv_gpu *gpu)
{
	etnaviv_gpu_flop_node_release(gpu, &gpu->nn_flop_ctx, &gpu->nn_flop_node);
	etnaviv_gpu_flop_node_release(gpu, &gpu->tp_flop_ctx, &gpu->tp_flop_node);
}
