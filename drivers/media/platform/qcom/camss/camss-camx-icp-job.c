// SPDX-License-Identifier: GPL-2.0-only
/* CamX ICP frame submission and buffer lifetime. */

#include <linux/bitmap.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/jiffies.h>
#include <linux/mm.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/uaccess.h>

#include "../cam-req-mgr-mem.h"
#include "../cam-sync.h"
#include "camss-camx-priv.h"
#include "camss-camx-icp-priv.h"

#define CAMX_ICP_MAX_BUFFERS	(CAMSS_ICP_MAX_BATCH * 12 + 64)
#define CAMX_ICP_SHADOW_SIZE	SZ_512K
#define CAMX_ICP_CDM_SIZE	SZ_512K
#define CAMX_ICP_SLOT_SIZE	(CAMX_ICP_SHADOW_SIZE + CAMX_ICP_CDM_SIZE)
#define CAMX_ICP_MAX_PROGRAMS	64
#define CAMX_ICP_MAX_STRIPES	64
#define CAMX_ICP_WAIT_MS		5000
#define CAMX_ICP_MAX_VOTE_PATHS	32
#define CAMX_ICP_COMMON_CDM_ARRAYS	10
#define CAMX_ICP_IPE_CDM_ARRAYS	(CAMX_ICP_COMMON_CDM_ARRAYS + 2 * CAMSS_ICP_MAX_BATCH)

#define CDM_WRITE_DMI		1
#define CDM_WRITE_CONTINUOUS	3
#define CDM_WRITE_RANDOM	4
#define CDM_WRITE_DMI32		10
#define CDM_WRITE_DMI64		11
#define CDM_LAST_BPS_LUT	8
#define CDM_FIRST_IPE_LUT	9
#define CDM_LAST_IPE_PROGRAM	19
#define CDM_GENERIC_PROGRAM	20
#define CDM_SKIP_PROGRAM	255

struct camx_icp_buffer {
	u32 handle;
	struct cam_crm_buffer *buffer;
};

struct camx_icp_job {
	struct list_head entry;
	struct device *dma_device;
	void *shadow;
	dma_addr_t shadow_dma;
	int shadow_slot;
	size_t used;
	u64 request_id;
	u64 config_generation;
	unsigned int num_buffers;
	unsigned int frames;
	bool bps;
	struct camss_icp_vote vote;
	union camss_icp_config *reconfigure;
	struct camx_icp_buffer buffers[CAMX_ICP_MAX_BUFFERS];
	struct dma_fence *inputs[CAMSS_ICP_IPE_PORTS];
	struct dma_fence *outputs[CAMSS_ICP_IPE_PORTS];
	union camss_icp_frame frame;
};

struct camx_icp_job_context {
	struct camx_icp_job *job;
	struct cam_crm_memory *memory;
	const struct camx_icp_packet *packet;
	DECLARE_BITMAP(applied, CAMX_ICP_MAX_PATCHES);
};

struct camx_icp_image_port {
	const struct camx_icp_plane_config *io;
	u64 end[CAMSS_ICP_FRAME_PLANES];
	u32 handle[CAMSS_ICP_FRAME_PLANES];
	bool populated;
};

struct camx_icp_registers {
	u16 start;
	u16 end;
};

struct camx_icp_dmi {
	u16 reg;
	u16 banks;
};

struct camx_icp_cdm_program {
	__le32 address;
	__le32 length;
	__le32 type;
	__le32 id;
	__le32 single_register;
	__le32 internally_allocated;
};

struct camx_icp_cdm_array {
	__le32 allocator;
	__le32 count;
	struct camx_icp_cdm_program programs[];
};

enum camx_icp_frame_blob {
	CAMX_ICP_BLOB_CLOCK = 1,
	CAMX_ICP_BLOB_IO_CONFIG,
	CAMX_ICP_BLOB_CLOCK_V2 = 5,
};

struct camx_icp_legacy_vote {
	u64 budget_ns;
	u32 frame_cycles;
	u32 realtime;
	u64 uncompressed_bps;
	u64 compressed_bps;
};

struct camx_icp_path_vote {
	u32 usage;
	u32 direction;
	u32 path;
	u32 reserved;
	u64 camnoc_bps;
	u64 mnoc_average;
	u64 mnoc_peak;
	u64 ddr_average;
	u64 ddr_peak;
};

struct camx_icp_frame_vote {
	u64 budget_ns;
	u32 frame_cycles;
	u32 realtime;
	u32 reserved;
	u32 num_paths;
	struct camx_icp_path_vote paths[];
};

/* IQ register spans and DMI banks emitted by the Titan 175 CamX modules. */
static const struct camx_icp_registers camx_bps_registers[] = {
	{ 0x1668, 0x167c }, { 0x1868, 0x18a8 }, { 0x1a68, 0x1ab8 },
	{ 0x1c68, 0x1c8c }, { 0x1e68, 0x1e84 }, { 0x2070, 0x20c8 },
	{ 0x2268, 0x2320 }, { 0x2668, 0x2684 }, { 0x2868, 0x2880 },
	{ 0x2e68, 0x2e8c }, { 0x3468, 0x3498 }, { 0x3c68, 0x3d28 },
};

static const struct camx_icp_registers camx_ipe_registers[] = {
	{ 0x1c70, 0x1c74 }, { 0x1c80, 0x1d04 }, { 0x1d40, 0x1dc8 },
	{ 0x1dd0, 0x1e08 }, { 0x1e28, 0x20d0 }, { 0x20f0, 0x221c },
	{ 0x2e68, 0x2fe0 }, { 0x5268, 0x5270 }, { 0x5a68, 0x5a98 },
	{ 0x5e68, 0x5e8c }, { 0x6268, 0x6294 }, { 0x6468, 0x6488 },
	{ 0x6668, 0x6710 }, { 0x6868, 0x6904 }, { 0x6a68, 0x6ad4 },
	{ 0x6ad8, 0x6ae8 }, { 0x6aec, 0x6b4c }, { 0x6b50, 0x6b78 },
};

static const struct camx_icp_dmi camx_bps_dmi[] = {
	{ 0x1608, 0x6 }, { 0x1808, 0x2 }, { 0x1a08, 0x2 },
	{ 0x2008, 0x2 }, { 0x2208, 0x1e }, { 0x2608, 0x6 },
	{ 0x3008, 0x2 }, { 0x3208, 0xe }, { 0x3c08, 0x7e },
};

static const struct camx_icp_dmi camx_ipe_dmi[] = {
	{ 0x1208, 0x6 }, { 0x1608, 0x6 }, { 0x5c08, 0x3ffe },
	{ 0x6008, 0xe }, { 0x6208, 0x1ffe }, { 0x6a08, 0x1ffe },
	{ 0x7008, 0xe },
};

static bool camx_icp_register_range(bool bps, u32 reg, u32 count)
{
	const struct camx_icp_registers *ranges = bps ? camx_bps_registers : camx_ipe_registers;
	unsigned int n = bps ? ARRAY_SIZE(camx_bps_registers) : ARRAY_SIZE(camx_ipe_registers);
	unsigned int i;

	if (!count || !IS_ALIGNED(reg, sizeof(u32)))
		return false;

	for (i = 0; i < n; i++)
		if (ranges[i].start <= reg && reg < ranges[i].end &&
		    count <= (ranges[i].end - reg) / sizeof(u32))
			return true;

	return false;
}

static bool camx_icp_dmi_bank(bool bps, u32 channel)
{
	const struct camx_icp_dmi *banks = bps ? camx_bps_dmi : camx_ipe_dmi;
	unsigned int n = bps ? ARRAY_SIZE(camx_bps_dmi) : ARRAY_SIZE(camx_ipe_dmi);
	u32 reg = channel & GENMASK(23, 0);
	u32 bank = channel >> 24;
	unsigned int i;

	if (bank >= 16)
		return false;

	for (i = 0; i < n; i++)
		if (banks[i].reg == reg && (banks[i].banks & BIT(bank)))
			return true;

	return false;
}

static int camx_icp_get_patch(struct camx_icp_job_context *ctx, u32 handle, u32 offset,
			      const struct camx_icp_patch **match)
{
	const struct camx_icp_patch *patches = ctx->packet->patches;
	unsigned int i;

	*match = NULL;
	for (i = 0; i < ctx->packet->header.num_patches; i++) {
		const struct camx_icp_patch *p = &patches[i];

		if (p->dst_handle != handle || p->dst_offset != offset)
			continue;
		if (*match || !p->src_handle)
			return -EINVAL;
		*match = p;
		set_bit(i, ctx->applied);
	}

	return 0;
}

static struct cam_crm_buffer *camx_icp_get_buffer(struct camx_icp_job_context *ctx, u32 handle)
{
	struct camx_icp_job *job = ctx->job;
	struct cam_crm_buffer *buffer;
	unsigned int i;

	for (i = 0; i < job->num_buffers; i++)
		if (job->buffers[i].handle == handle)
			return job->buffers[i].buffer;

	if (job->num_buffers == ARRAY_SIZE(job->buffers))
		return ERR_PTR(-ENOSPC);

	buffer = cam_crm_mem_get(ctx->memory, handle);
	if (!buffer)
		return ERR_PTR(-ENOENT);

	job->buffers[job->num_buffers++] = (struct camx_icp_buffer) {
		.handle = handle,
		.buffer = buffer,
	};

	return buffer;
}

static int camx_icp_set_dma(struct camx_icp_job_context *ctx, const struct camx_icp_patch *patch,
			   enum dma_data_direction direction, size_t len, __le32 *target)
{
	struct cam_crm_dma_view view;
	struct cam_crm_buffer *buffer;
	int ret;

	if (!patch)
		return !len && !*target ? 0 : -EINVAL;
	if (!len)
		return -EINVAL;

	/* Still frames can reference the allocation made before the ICP import. */
	if (ctx->job->bps && direction == DMA_TO_DEVICE) {
		struct camx_icp_job *job = ctx->job;

		if (job->num_buffers == ARRAY_SIZE(job->buffers))
			return -ENOSPC;
		ret = cam_crm_mem_get_view(ctx->memory, patch->src_handle, CAM_CRM_ICP_DMA_TOKEN,
					   direction, patch->src_offset, len, &buffer, &view);
		if (ret)
			return ret;
		job->buffers[job->num_buffers++] = (struct camx_icp_buffer) {
			.handle = patch->src_handle,
			.buffer = buffer,
		};
	} else {
		buffer = camx_icp_get_buffer(ctx, patch->src_handle);
		if (IS_ERR(buffer))
			return PTR_ERR(buffer);

		ret = cam_crm_mem_dma_view(buffer, CAM_CRM_ICP_DMA_TOKEN, direction,
					   patch->src_offset, len, &view);
		if (ret)
			return ret;
	}
	if (upper_32_bits(view.iova) || len - 1 > U32_MAX - view.iova)
		return -ERANGE;

	*target = cpu_to_le32(view.iova);
	return 0;
}

static void *camx_icp_shadow_alloc(struct camx_icp_job *job, size_t size, __le32 *address)
{
	size_t offset = ALIGN(job->used, 8);

	if (!size || size > CAMX_ICP_SHADOW_SIZE - offset)
		return ERR_PTR(-ENOSPC);

	job->used = offset + size;
	*address = cpu_to_le32(job->shadow_dma + offset);
	return job->shadow + offset;
}

static int camx_icp_shadow_copy(struct camx_icp_job_context *ctx,
				const struct camx_icp_patch *patch, size_t size,
				__le32 *address, void **copy)
{
	void *data;

	if (!patch)
		return -EINVAL;

	data = camx_icp_shadow_alloc(ctx->job, size, address);
	if (IS_ERR(data))
		return PTR_ERR(data);
	if (copy)
		*copy = data;

	return camss_camx_read(ctx->memory, patch->src_handle, patch->src_offset, size, size, data);
}

static int camx_icp_copy_lut(struct camx_icp_job_context *ctx,
			     const struct camx_icp_patch *patch, size_t bytes, __le32 *address)
{
	struct cam_crm_buffer *buffer;
	void *data;

	if (!patch)
		return -EINVAL;

	buffer = camx_icp_get_buffer(ctx, patch->src_handle);
	if (IS_ERR(buffer))
		return PTR_ERR(buffer);

	data = camx_icp_shadow_alloc(ctx->job, bytes, address);
	if (IS_ERR(data))
		return PTR_ERR(data);

	return cam_crm_mem_read_cdm(buffer, CAM_CRM_ICP_DMA_TOKEN, patch->src_offset, bytes, data);
}

static int camx_icp_cdm_program(struct camx_icp_job_context *ctx,
			       const struct camx_icp_patch *source, size_t size, __le32 *address)
{
	const struct camx_icp_patch *patch;
	__le32 *data;
	size_t index = 0, words = size / sizeof(*data);
	unsigned int i;
	void *copy;
	int ret;

	if (!IS_ALIGNED(size, sizeof(*data)) || size > SZ_32K)
		return -EINVAL;
	ret = camx_icp_shadow_copy(ctx, source, size, address, &copy);
	if (ret)
		return ret;

	data = copy;
	while (index < words) {
		u32 header = le32_to_cpu(data[index]);
		u32 count = header & GENMASK(15, 0);
		size_t left = words - index;
		u32 offset;

		switch (header >> 24) {
		case CDM_WRITE_CONTINUOUS:
			if (header & GENMASK(23, 16))
				return -EINVAL;
			if (left < 2 || count > left - 2 ||
			    !camx_icp_register_range(ctx->job->bps,
						     le32_to_cpu(data[index + 1]), count))
				return -EACCES;
			index += count + 2;
			break;
		case CDM_WRITE_RANDOM:
			if (header & GENMASK(23, 16) || !count || count > (left - 1) / 2)
				return -EINVAL;
			for (i = 0; i < count; i++)
				if (!camx_icp_register_range(ctx->job->bps,
							     le32_to_cpu(data[index + 1 + i * 2]), 1))
					return -EACCES;
			index += 1 + count * 2;
			break;
		case CDM_WRITE_DMI:
		case CDM_WRITE_DMI32:
		case CDM_WRITE_DMI64:
			/* CamX leaves the reserved DMI byte from the previous use. */
			data[index] = cpu_to_le32(header & ~GENMASK(23, 16));
			if (left < 3 || !camx_icp_dmi_bank(ctx->job->bps, le32_to_cpu(data[index + 2])) ||
			    check_add_overflow(source->src_offset, (u32)(index + 1) * 4, &offset))
				return -EACCES;
			ret = camx_icp_get_patch(ctx, source->src_handle, offset, &patch);
			if (ret)
				return ret;
			ret = camx_icp_copy_lut(ctx, patch, count + 1, &data[index + 1]);
			if (ret)
				return ret;
			index += 3;
			break;
		default:
			return -EOPNOTSUPP;
		}
	}

	return 0;
}

/*
 * CamX can disable a program after generating its DMI commands. Check
 * the nested patches like an active program, but discard the snapshot.
 */
static int camx_icp_skip_program(struct camx_icp_job_context *ctx,
				 const struct camx_icp_patch *source, size_t len)
{
	size_t used = ctx->job->used;
	unsigned int i;

	if (!source)
		return 0;

	for (i = 0; i < ctx->packet->header.num_patches; i++) {
		const struct camx_icp_patch *p = &ctx->packet->patches[i];
		__le32 address;
		int ret;

		if (p->dst_handle != source->src_handle || p->dst_offset < source->src_offset ||
		    p->dst_offset - source->src_offset >= len)
			continue;

		ret = camx_icp_cdm_program(ctx, source, len, &address);
		ctx->job->used = used;
		return ret;
	}

	return 0;
}

static int camx_icp_cdm_header(struct camx_icp_job_context *ctx, u32 handle, u32 offset,
			      size_t *size)
{
	struct camx_icp_cdm_array header;
	u32 count;
	int ret;

	ret = camss_camx_read(ctx->memory, handle, offset, sizeof(header), sizeof(header), &header);
	if (ret)
		return ret;
	count = le32_to_cpu(header.count);
	if (header.allocator || count > CAMX_ICP_MAX_PROGRAMS)
		return -EINVAL;
	*size = struct_size(&header, programs, count);

	return 0;
}

static int camx_icp_cdm_array(struct camx_icp_job_context *ctx, struct camx_icp_cdm_array *array,
			     u32 handle, u32 offset, size_t size)
{
	unsigned int i, count = le32_to_cpu(array->count);

	if (array->allocator || count > CAMX_ICP_MAX_PROGRAMS ||
	    struct_size(array, programs, count) != size)
		return -EINVAL;

	for (i = 0; i < count; i++) {
		struct camx_icp_cdm_program *program = &array->programs[i];
		const struct camx_icp_patch *patch;
		u32 encoded_len = le32_to_cpu(program->length);
		u32 type = le32_to_cpu(program->type);
		size_t len = (encoded_len >> 12) + 1;
		u32 slot = offsetof(struct camx_icp_cdm_array, programs[i].address);
		u32 patch_offset;
		int ret;

		if (check_add_overflow(offset, slot, &patch_offset))
			return -EINVAL;

		ret = camx_icp_get_patch(ctx, handle, patch_offset, &patch);
		if (ret)
			return ret;

		if (type == CDM_SKIP_PROGRAM) {
			ret = camx_icp_skip_program(ctx, patch, len);
			if (ret)
				return ret;

			memset(program, 0, sizeof(*program));
			program->type = cpu_to_le32(CDM_SKIP_PROGRAM);
			continue;
		}
		if (type != CDM_GENERIC_PROGRAM &&
		    (ctx->job->bps ? type > CDM_LAST_BPS_LUT :
		     type < CDM_FIRST_IPE_LUT || type > CDM_LAST_IPE_PROGRAM))
			return -EINVAL;
		if (encoded_len & GENMASK(11, 0) || program->single_register ||
		    program->internally_allocated)
			return -EINVAL;

		ret = camx_icp_cdm_program(ctx, patch, len, &program->address);
		if (ret) {
			pr_warn_ratelimited("camss: ICP program %u type %u bytes %zu failed: %d\n",
					    i, type, len, ret);
			return ret;
		}
	}

	return 0;
}

static int camx_icp_copy_cdm(struct camx_icp_job_context *ctx,
			    const struct camx_icp_patch *patch, const u32 *offsets,
			    size_t count, __le32 *address)
{
	size_t lengths[CAMX_ICP_IPE_CDM_ARRAYS];
	struct camx_icp_cdm_array *pre = NULL;
	bool shared_ltm = false;
	size_t size = 0;
	void *shadow;
	unsigned int i, j;
	int ret;

	if (!patch || count > ARRAY_SIZE(lengths))
		return -EINVAL;

	for (i = 0; i < count; i++) {
		size_t bytes;
		u32 offset;

		if (!IS_ALIGNED(offsets[i], sizeof(u32)) || offsets[i] >= SZ_64K ||
		    check_add_overflow(patch->src_offset, offsets[i], &offset))
			return -EINVAL;

		ret = camx_icp_cdm_header(ctx, patch->src_handle, offset, &bytes);
		if (ret)
			return ret;
		for (j = 0; j < i; j++) {
			if (offsets[i] == offsets[j]) {
				if (bytes != lengths[j])
					return -EINVAL;
				continue;
			}
			/* CamX places the post-LTM header over the final pre-LTM flags. */
			if (!ctx->job->bps && i == 1 && !j &&
			    lengths[0] == struct_size(pre, programs, 2) &&
			    offsets[1] == offsets[0] + 2 * sizeof(*pre->programs)) {
				shared_ltm = true;
				continue;
			}
			if (offsets[i] < offsets[j] + lengths[j] && offsets[j] < offsets[i] + bytes)
				return -EINVAL;
		}
		lengths[i] = bytes;
		size = max(size, offsets[i] + bytes);
	}

	ret = camx_icp_shadow_copy(ctx, patch, size, address, &shadow);
	if (ret)
		return ret;

	if (shared_ltm) {
		__le32 dma;

		/* Give the two arrays separate storage before patching either. */
		pre = camx_icp_shadow_alloc(ctx->job, lengths[0], &dma);
		if (IS_ERR(pre))
			return PTR_ERR(pre);
		memcpy(pre, shadow + offsets[0], lengths[0]);
		pre->programs[1].single_register = 0;
		pre->programs[1].internally_allocated = 0;
		ctx->job->frame.ipe.cdm_pre_ltm = cpu_to_le32(le32_to_cpu(dma) -
							      le32_to_cpu(*address));
	}

	for (i = 0; i < count; i++) {
		void *array = !i && pre ? pre : shadow + offsets[i];

		for (j = 0; j < i; j++)
			if (offsets[i] == offsets[j])
				break;
		if (j != i)
			continue;

		ret = camx_icp_cdm_array(ctx, array, patch->src_handle,
					 patch->src_offset + offsets[i], lengths[i]);
		if (ret)
			return ret;
	}

	return 0;
}

struct camx_icp_stripes {
	u16 header_size;
	u16 num_passes_offset;
	u16 first_pass_count;
	u16 num_passes;
	u16 pass_size;
	u16 stripe_size;
};

static int camx_icp_copy_striping(struct camx_icp_job_context *ctx,
				 const struct camx_icp_patch *patch, __le32 *address)
{
	const struct camx_icp_stripes bps = { 424, 4, 204, 2, 204, 376 };
	const struct camx_icp_stripes ipe = { 2288, 20, 432, 4, 416, 628 };
	const struct camx_icp_stripes *layout = ctx->job->bps ? &bps : &ipe;
	unsigned int passes, i;
	size_t bytes = layout->header_size;
	size_t sum = layout->header_size;
	void *header __free(kfree) = NULL;
	void *data;
	int ret;

	if (!patch)
		return -EINVAL;
	header = kmalloc(layout->header_size, GFP_KERNEL_ACCOUNT);
	if (!header)
		return -ENOMEM;

	ret = camss_camx_read(ctx->memory, patch->src_handle, patch->src_offset,
			       layout->header_size, layout->header_size, header);
	if (ret)
		return ret;

	passes = get_unaligned_le32(header + layout->num_passes_offset);
	if (!passes || passes > layout->num_passes)
		return -EINVAL;

	for (i = 0; i < passes; i++) {
		size_t pos = layout->first_pass_count + layout->pass_size * i;
		u16 stripes = get_unaligned_le16(header + pos);
		u32 offset = get_unaligned_le32(header + pos + 4);
		u32 base = layout->num_passes_offset + sizeof(__le32) + i * layout->pass_size;

		/* Both striping libraries use offsets relative to each pass. */
		if (check_add_overflow(offset, base, &offset))
			return -EINVAL;
		if (!stripes || stripes > CAMX_ICP_MAX_STRIPES ||
		    offset < layout->header_size || offset > CAMX_ICP_SHADOW_SIZE ||
		    !IS_ALIGNED(offset, sizeof(u32)))
			return -EINVAL;
		bytes = max_t(size_t, bytes, offset + stripes * layout->stripe_size);
		sum += stripes * layout->stripe_size;
	}

	ret = camx_icp_shadow_copy(ctx, patch, max(bytes, sum), address, &data);
	if (ret)
		return ret;

	return memcmp(header, data, layout->header_size) ? -EINVAL : 0;
}

static int camx_icp_frame_patch(struct camx_icp_job_context *ctx, size_t member,
				const struct camx_icp_patch **patch)
{
	const struct camx_cmd_buf *cmd = ctx->packet->firmware;
	u32 offset;

	if (check_add_overflow(cmd->offset, (u32)member, &offset))
		return -EINVAL;

	return camx_icp_get_patch(ctx, cmd->handle, offset, patch);
}

static int camx_icp_image_plane(struct camx_icp_job_context *ctx,
				const struct camss_icp_image_desc *format,
				struct camx_icp_image_port *port,
				struct camss_icp_frame_buffer *frame, size_t offset,
				unsigned int plane, enum dma_data_direction direction)
{
	const struct camss_icp_buffer_layout *layout = &format->buffers[plane];
	const struct camss_icp_buffer_layout *metadata = &format->metadata[plane];
	const struct camx_icp_plane_config *io = port->io;
	const struct camx_icp_patch *pixel, *meta;
	size_t size, meta_size;
	u32 expected;
	int ret;

	ret = camx_icp_frame_patch(ctx, offset + offsetof(struct camss_icp_frame_buffer, planes[plane]),
				    &pixel);
	if (ret)
		return ret;
	ret = camx_icp_frame_patch(ctx,
				    offset + offsetof(struct camss_icp_frame_buffer, metadata[plane]),
				    &meta);
	if (ret)
		return ret;

	if (!layout->stride)
		return pixel || meta || frame->planes[plane] || frame->metadata[plane] ? -EINVAL : 0;
	if (!pixel && !meta && !frame->planes[plane] && !frame->metadata[plane])
		return 0;

	size = array_size(le32_to_cpu(layout->stride), le32_to_cpu(layout->height));
	meta_size = array_size(le32_to_cpu(metadata->stride), le32_to_cpu(metadata->height));
	if (size == SIZE_MAX || meta_size == SIZE_MAX || !pixel || !!meta != !!meta_size)
		return -EINVAL;

	if (io) {
		const struct camx_icp_plane *p = &io->planes[plane];
		bool first_buffer = io->handles[plane] == pixel->src_handle;
		u32 frame_offset;

		if (p->stride < le32_to_cpu(layout->stride) ||
		    p->slice_height < le32_to_cpu(layout->height) ||
		    check_add_overflow(io->offsets[plane], p->meta_size, &expected) ||
		    pixel->src_offset < p->meta_size)
			return -EINVAL;
		if ((!port->populated && (!first_buffer || pixel->src_offset != expected)) ||
		    (direction == DMA_TO_DEVICE && !first_buffer) ||
		    (first_buffer && pixel->src_offset < expected))
			return -EINVAL;
		frame_offset = pixel->src_offset - p->meta_size;
		if (meta && (meta->src_handle != pixel->src_handle ||
			     meta->src_offset != frame_offset ||
			     p->meta_size < meta_size))
			return -EINVAL;
		if (direction == DMA_FROM_DEVICE && port->handle[plane] == pixel->src_handle &&
		    frame_offset < port->end[plane])
			return -EINVAL;
		port->handle[plane] = pixel->src_handle;
		port->end[plane] = (u64)pixel->src_offset + size;
	}

	ret = camx_icp_set_dma(ctx, pixel, direction, size, &frame->planes[plane]);
	if (ret)
		return ret;

	return camx_icp_set_dma(ctx, meta, direction, meta_size, &frame->metadata[plane]);
}

static int camx_icp_image_set(struct camx_icp_job_context *ctx,
			      const struct camss_icp_image_desc *formats,
			      struct camx_icp_image_port *ports,
			      unsigned int frame_id, unsigned int count,
			      unsigned int first_out)
{
	struct camx_icp_job *job = ctx->job;
	struct camss_icp_frame_buffer *buffers;
	size_t offset;
	unsigned int i, plane;

	if (job->bps) {
		buffers = job->frame.bps.buffers;
		offset = offsetof(struct camss_icp_bps_frame, buffers);
	} else {
		buffers = job->frame.ipe.frame[frame_id].buffers;
		offset = offsetof(struct camss_icp_ipe_frame, frame[frame_id].buffers);
	}

	for (i = 0; i < count; i++) {
		struct camss_icp_frame_buffer *buffer = &buffers[i];
		enum dma_data_direction dir = i < first_out ? DMA_TO_DEVICE : DMA_FROM_DEVICE;

		if (!formats[i].format) {
			if (memchr_inv(buffer, 0, sizeof(*buffer)))
				return -EINVAL;
			continue;
		}

		for (plane = 0; plane < CAMSS_ICP_FRAME_PLANES; plane++) {
			int ret = camx_icp_image_plane(ctx, &formats[i], &ports[i], buffer,
						      offset + i * sizeof(*buffer), plane, dir);

			if (ret) {
				pr_warn_ratelimited("camss: ICP image port %u plane %u failed: %d\n",
						    i, plane, ret);
				return ret;
			}
		}
		if (!buffer->planes[0] && (!i || buffer->planes[1]))
			return -EINVAL;
		if (buffer->planes[0] && formats[i].buffers[1].stride && !buffer->planes[1])
			return -EINVAL;
		ports[i].populated |= buffer->planes[0] != 0;
	}

	return 0;
}

static int camx_icp_job_images(struct camx_icp_job_context *ctx,
			      const union camss_icp_config *config)
{
	struct camx_icp_job *job = ctx->job;
	const struct camx_icp_plane_config *io;
	struct camx_icp_image_port ports[CAMSS_ICP_IPE_PORTS] = {};
	const struct camss_icp_image_desc *formats = job->bps ? config->bps.images : config->ipe.images;
	unsigned int count = job->bps ? CAMSS_ICP_BPS_PORTS : CAMSS_ICP_IPE_PORTS;
	unsigned int first_out = job->bps ? 1 : 8;
	unsigned int i, j, output = 0;
	int ret;

	for (i = 0; i < ctx->packet->header.num_io_configs; i++) {
		io = &ctx->packet->io[i];
		if (io->port >= count || ports[io->port].io || !formats[io->port].format ||
		    io->direction != (io->port < first_out ? 1 : 2) ||
		    io->handles[2] || io->batch_size > job->frames)
			return -EINVAL;

		ports[io->port].io = io;
	}

	if (!ports[0].io)
		return -EINVAL;

	for (i = 0; i < job->frames; i++) {
		ret = camx_icp_image_set(ctx, formats, ports, i, count, first_out);
		if (ret)
			return ret;
	}

	for (i = 0; i < count; i++) {
		struct dma_fence **fence = i < first_out ? &job->inputs[i] : &job->outputs[i];

		io = ports[i].io;
		if (!io)
			continue;
		if (!ports[i].populated)
			return -EINVAL;
		if (io->fence <= 0)
			continue;
		if (i < first_out) {
			*fence = cam_sync_input_fence_get(io->fence);
		} else {
			*fence = cam_sync_output_fence_get(io->fence);
			output++;
		}
		if (IS_ERR(*fence)) {
			ret = PTR_ERR(*fence);
			*fence = NULL;
			return ret;
		}
	}

	for (i = 0; i < first_out; i++)
		for (j = first_out; job->inputs[i] && j < count; j++)
			if (job->inputs[i] == job->outputs[j])
				return -EINVAL;

	return output ? 0 : -EINVAL;
}

static int camx_icp_resize_span(struct camx_icp_job_context *ctx, size_t member,
				__le32 *address, u32 size,
				enum dma_data_direction direction)
{
	const struct camx_icp_patch *patch;
	int ret;

	if (size > SZ_64M)
		return -EINVAL;

	ret = camx_icp_frame_patch(ctx, member, &patch);
	if (ret)
		return ret;

	return camx_icp_set_dma(ctx, patch, direction, size, address);
}

static int camx_icp_prepare_bps(struct camx_icp_job_context *ctx)
{
	struct camss_icp_bps_frame *frame = &ctx->job->frame.bps;
	const struct camx_icp_patch *patch;
	const u32 cdm_offset = 0;
	int ret;

	ret = camx_icp_frame_patch(ctx, offsetof(struct camss_icp_bps_frame, iq_settings), &patch);
	if (ret)
		return ret;
	ret = camx_icp_shadow_copy(ctx, patch, 684, &frame->iq_settings, NULL);
	if (ret)
		return ret;

	ret = camx_icp_frame_patch(ctx, offsetof(struct camss_icp_bps_frame, striping), &patch);
	if (ret)
		return ret;
	ret = camx_icp_copy_striping(ctx, patch, &frame->striping);
	if (ret)
		return ret;

	ret = camx_icp_frame_patch(ctx, offsetof(struct camss_icp_bps_frame, cdm_program), &patch);
	if (ret)
		return ret;
	ret = camx_icp_copy_cdm(ctx, patch, &cdm_offset, 1, &frame->cdm_program);
	if (ret)
		return ret;

	ret = camx_icp_resize_span(ctx, offsetof(struct camss_icp_bps_frame, cdm_buffer),
				   &frame->cdm_buffer, le32_to_cpu(frame->cdm_buffer_size),
				   DMA_BIDIRECTIONAL);
	if (ret)
		return ret;

	frame->max_cores = cpu_to_le32(1);
	frame->request_id = cpu_to_le32(ctx->job->request_id);
	frame->user_arg = 0;

	return camx_icp_resize_span(ctx, offsetof(struct camss_icp_bps_frame, ubwc_stats),
				     &frame->ubwc_stats, le32_to_cpu(frame->ubwc_stats_size),
				     DMA_FROM_DEVICE);
}

static int camx_icp_prepare_ipe(struct camx_icp_job_context *ctx)
{
	struct camss_icp_ipe_frame *frame = &ctx->job->frame.ipe;
	const struct camx_icp_patch *patch;
	u32 offsets[CAMX_ICP_IPE_CDM_ARRAYS] = {
		le32_to_cpu(frame->cdm_pre_ltm), le32_to_cpu(frame->cdm_post_ltm),
		le32_to_cpu(frame->cdm_anr[0]), le32_to_cpu(frame->cdm_anr[1]),
		le32_to_cpu(frame->cdm_anr[2]), le32_to_cpu(frame->cdm_anr[3]),
		le32_to_cpu(frame->cdm_tf[0]), le32_to_cpu(frame->cdm_tf[1]),
		le32_to_cpu(frame->cdm_tf[2]), le32_to_cpu(frame->cdm_tf[3]),
	};
	unsigned int i, num_offsets = CAMX_ICP_COMMON_CDM_ARRAYS;
	int ret;

	for (i = 0; i < ctx->job->frames; i++) {
		offsets[num_offsets++] = le32_to_cpu(frame->frame[i].cdm_ica1);
		offsets[num_offsets++] = le32_to_cpu(frame->frame[i].cdm_ica2);
	}

	ret = camx_icp_frame_patch(ctx, offsetof(struct camss_icp_ipe_frame, iq_settings), &patch);
	if (ret)
		return ret;
	ret = camx_icp_shadow_copy(ctx, patch, 2584, &frame->iq_settings, NULL);
	if (ret)
		return ret;

	ret = camx_icp_frame_patch(ctx, offsetof(struct camss_icp_ipe_frame, striping), &patch);
	if (ret)
		return ret;
	ret = camx_icp_copy_striping(ctx, patch, &frame->striping);
	if (ret)
		return ret;

	ret = camx_icp_frame_patch(ctx, offsetof(struct camss_icp_ipe_frame, cdm_program_base), &patch);
	if (ret)
		return ret;
	ret = camx_icp_copy_cdm(ctx, patch, offsets, num_offsets, &frame->cdm_program_base);
	if (ret)
		return ret;

	ret = camx_icp_resize_span(ctx, offsetof(struct camss_icp_ipe_frame, cdm_buffer),
				   &frame->cdm_buffer, le32_to_cpu(frame->cdm_buffer_size),
				   DMA_BIDIRECTIONAL);
	if (ret)
		return ret;
	ret = camx_icp_resize_span(ctx, offsetof(struct camss_icp_ipe_frame, scratch_buffer),
				   &frame->scratch_buffer, le32_to_cpu(frame->scratch_buffer_size),
				   DMA_BIDIRECTIONAL);
	if (ret)
		return ret;

	frame->max_cores = cpu_to_le32(clamp_t(u32, le32_to_cpu(frame->max_cores), 1, 2));
	frame->request_id = cpu_to_le32(ctx->job->request_id);
	frame->user_arg = 0;
	frame->reserved = 0;
	memset(frame->frame + ctx->job->frames, 0,
	       (ARRAY_SIZE(frame->frame) - ctx->job->frames) * sizeof(*frame->frame));

	return camx_icp_resize_span(ctx, offsetof(struct camss_icp_ipe_frame, ubwc_stats),
				     &frame->ubwc_stats, le32_to_cpu(frame->ubwc_stats_size),
				     DMA_FROM_DEVICE);
}

static int camx_icp_read_vote(struct camss_icp_vote *vote, u8 type,
			      const void *data, size_t size)
{
	struct camx_icp_frame_vote header;
	struct camx_icp_legacy_vote legacy;
	unsigned int i;

	if (vote->budget_ns)
		return -EINVAL;

	if (type == CAMX_ICP_BLOB_CLOCK) {
		if (size != sizeof(legacy))
			return -EINVAL;
		memcpy(&legacy, data, sizeof(legacy));
		vote->budget_ns = legacy.budget_ns;
		vote->frame_cycles = legacy.frame_cycles;
		vote->average_bps = legacy.compressed_bps;
		vote->peak_bps = max(legacy.uncompressed_bps, legacy.compressed_bps);
		return vote->budget_ns ? 0 : -EINVAL;
	}

	if (size < sizeof(header))
		return -EINVAL;
	memcpy(&header, data, sizeof(header));
	if (!header.budget_ns || header.num_paths > CAMX_ICP_MAX_VOTE_PATHS ||
	    struct_size(&header, paths, header.num_paths) != size)
		return -EINVAL;

	vote->budget_ns = header.budget_ns;
	vote->frame_cycles = header.frame_cycles;
	data += sizeof(header);
	for (i = 0; i < header.num_paths; i++) {
		struct camx_icp_path_vote path;
		u64 average, peak;

		memcpy(&path, data + i * sizeof(path), sizeof(path));
		average = max(path.ddr_average, path.mnoc_average);
		peak = max3(path.ddr_peak, path.mnoc_peak, path.camnoc_bps);
		if (check_add_overflow(vote->average_bps, average, &vote->average_bps) ||
		    check_add_overflow(vote->peak_bps, max(peak, average), &vote->peak_bps))
			return -ERANGE;
	}

	return 0;
}

static int camx_icp_read_frame_controls(struct camx_icp_job_context *ctx,
					enum camss_icp_engine engine)
{
	const struct camx_cmd_buf *desc = ctx->packet->generic;
	struct camx_icp_job *job = ctx->job;
	u8 *data __free(kfree) = NULL;
	const u8 *blob;
	size_t remaining;
	int ret;

	if (!desc || !desc->length)
		return 0;
	if (desc->length > PAGE_SIZE)
		return -EINVAL;
	data = kmalloc(desc->length, GFP_KERNEL_ACCOUNT);
	if (!data)
		return -ENOMEM;
	ret = camss_camx_read(ctx->memory, desc->handle, desc->offset,
			       desc->size, desc->length, data);
	if (ret)
		return ret;

	blob = data;
	remaining = desc->length;
	while (remaining >= sizeof(u32)) {
		u32 header = get_unaligned_le32(blob);
		u32 size = header >> 8;
		u8 type = header;

		if (!size || ALIGN(size, sizeof(u32)) > remaining - sizeof(u32))
			return -EINVAL;
		blob += sizeof(u32);
		if (type == CAMX_ICP_BLOB_CLOCK || type == CAMX_ICP_BLOB_CLOCK_V2) {
			ret = camx_icp_read_vote(&job->vote, type, blob, size);
		} else if (type == CAMX_ICP_BLOB_IO_CONFIG) {
			struct camx_icp_acquire_info info;

			if (job->reconfigure || size != sizeof(u64))
				return -EINVAL;
			if (copy_from_user(&info, u64_to_user_ptr(get_unaligned_le64(blob)),
					   offsetof(struct camx_icp_acquire_info, outputs)))
				return -EFAULT;
			if (info.secure_mode || info.engine != engine || info.config_handle <= 0)
				return -EINVAL;
			job->reconfigure = kzalloc(sizeof(*job->reconfigure), GFP_KERNEL_ACCOUNT);
			if (!job->reconfigure)
				return -ENOMEM;
			ret = camx_icp_read_config(ctx->memory, engine, info.config_handle, 0,
						   info.config_size, job->reconfigure);
		} else {
			return -EOPNOTSUPP;
		}
		if (ret)
			return ret;

		blob += ALIGN(size, sizeof(u32));
		remaining -= sizeof(u32) + ALIGN(size, sizeof(u32));
	}

	return remaining ? -EINVAL : 0;
}

static struct camx_icp_job *camx_icp_job_alloc(struct camx_icp_device *dev)
{
	struct camx_icp_job *job;

	scoped_guard(spinlock, &dev->jobs_lock) {
		job = list_first_entry_or_null(&dev->free_jobs, struct camx_icp_job, entry);
		if (job) {
			list_del(&job->entry);
			dev->free_jobs_count--;
		}
	}
	if (job)
		memset(job, 0, sizeof(*job));
	else
		job = kzalloc(sizeof(*job), GFP_KERNEL_ACCOUNT);
	if (job)
		job->shadow_slot = -1;

	return job;
}

static int camx_icp_shadow_acquire(struct camx_icp_device *dev, struct camx_icp_job *job)
{
	int slot_idx = -1, empty_idx = -1;
	void *cpu = NULL;
	dma_addr_t dma = 0;

	scoped_guard(spinlock, &dev->jobs_lock) {
		for (unsigned int i = 0; i < CAMX_ICP_SHADOW_SLOTS; i++) {
			if (dev->shadow_slots[i].in_use)
				continue;
			if (dev->shadow_slots[i].cpu) {
				slot_idx = i;
				break;
			}
			if (empty_idx < 0)
				empty_idx = i;
		}
		if (slot_idx < 0)
			slot_idx = empty_idx;
		if (slot_idx >= 0) {
			dev->shadow_slots[slot_idx].in_use = true;
			cpu = dev->shadow_slots[slot_idx].cpu;
			dma = dev->shadow_slots[slot_idx].dma;
		}
	}

	if (!cpu) {
		cpu = dma_alloc_coherent(job->dma_device, CAMX_ICP_SLOT_SIZE,
					 &dma, GFP_KERNEL);
		if (!cpu) {
			if (slot_idx >= 0) {
				scoped_guard(spinlock, &dev->jobs_lock)
					dev->shadow_slots[slot_idx].in_use = false;
			}
			return -ENOMEM;
		}
		if (upper_32_bits(dma) || CAMX_ICP_SLOT_SIZE - 1 > U32_MAX - dma) {
			dma_free_coherent(job->dma_device, CAMX_ICP_SLOT_SIZE, cpu, dma);
			if (slot_idx >= 0) {
				scoped_guard(spinlock, &dev->jobs_lock)
					dev->shadow_slots[slot_idx].in_use = false;
			}
			return -ERANGE;
		}
		if (slot_idx >= 0) {
			scoped_guard(spinlock, &dev->jobs_lock) {
				dev->shadow_slots[slot_idx].cpu = cpu;
				dev->shadow_slots[slot_idx].dma = dma;
			}
		}
	}

	job->shadow_slot = slot_idx;
	job->shadow = cpu;
	job->shadow_dma = dma;
	return 0;
}

static void camx_icp_job_free(struct camx_icp_device *dev, struct camx_icp_job *job,
			      bool signal, int error)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(job->inputs); i++)
		dma_fence_put(job->inputs[i]);
	for (i = 0; i < ARRAY_SIZE(job->outputs); i++) {
		if (signal && job->outputs[i])
			cam_sync_fence_signal(job->outputs[i], error);
		dma_fence_put(job->outputs[i]);
	}
	for (i = 0; i < job->num_buffers; i++)
		cam_crm_mem_put(job->buffers[i].buffer);
	if (job->shadow_slot < 0 && job->shadow)
		dma_free_coherent(job->dma_device, CAMX_ICP_SLOT_SIZE,
				  job->shadow, job->shadow_dma);

	kfree(job->reconfigure);
	scoped_guard(spinlock, &dev->jobs_lock) {
		if (job->shadow_slot >= 0)
			dev->shadow_slots[job->shadow_slot].in_use = false;
		if (dev->free_jobs_count < CAMX_ICP_SHADOW_SLOTS) {
			list_add(&job->entry, &dev->free_jobs);
			dev->free_jobs_count++;
			job = NULL;
		}
	}
	kfree(job);
}

static int camx_icp_job_wait(struct camx_icp_device *dev, const struct camx_icp_job *job)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(CAMX_ICP_WAIT_MS);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(job->inputs); i++) {
		struct dma_fence *fence = job->inputs[i];
		int status;

		if (!fence)
			continue;
		while (!(status = dma_fence_get_status(fence))) {
			if (READ_ONCE(dev->stopping))
				return -ECANCELED;
			if (time_after_eq(jiffies, deadline))
				return -ETIMEDOUT;

			dma_fence_wait_timeout(fence, false, msecs_to_jiffies(20));
		}
		if (status < 0)
			return status;
	}

	return READ_ONCE(dev->stopping) ? -ECANCELED : 0;
}

static int camx_icp_run_job(struct camx_icp_device *dev, struct camx_icp_job *job)
{
	__le32 *cdm, *cdm_size;
	size_t used = PAGE_ALIGN(job->used);
	int ret, unmap;

	ret = camx_icp_job_wait(dev, job);
	if (ret)
		return ret;

	if (job->reconfigure) {
		ret = camss_icp_session_configure(dev->hw, &dev->session, job->reconfigure,
						 &dev->requirements);
		if (ret)
			return ret;
		dev->active_config = *job->reconfigure;
		dev->active_generation = job->config_generation;
	}
	if (job->config_generation != dev->active_generation)
		return -ESTALE;
	if (job->bps) {
		cdm = &job->frame.bps.cdm_buffer;
		cdm_size = &job->frame.bps.cdm_buffer_size;
	} else {
		struct camss_icp_ipe_frame *ipe = &job->frame.ipe;

		if (le32_to_cpu(ipe->scratch_buffer_size) < dev->requirements.scratch_size)
			return -ENOSPC;
		cdm = &ipe->cdm_buffer;
		cdm_size = &ipe->cdm_buffer_size;
	}

	/* CamX sizes CDM per stream, but A5 can request a larger workspace. */
	if (le32_to_cpu(*cdm_size) < dev->requirements.cdm_size) {
		if (!*cdm || dev->requirements.cdm_size > CAMX_ICP_CDM_SIZE)
			return -ENOSPC;
		*cdm = cpu_to_le32(job->shadow_dma + CAMX_ICP_SHADOW_SIZE);
		*cdm_size = cpu_to_le32(CAMX_ICP_CDM_SIZE);
		used = CAMX_ICP_SLOT_SIZE;
	}

	dma_wmb();
	if (job->shadow_slot >= 0) {
		struct camx_icp_shadow_slot *slot = &dev->shadow_slots[job->shadow_slot];

		if (!slot->mapped) {
			ret = camss_icp_session_map(dev->hw, &dev->session, slot->dma,
						    CAMX_ICP_SLOT_SIZE, true);
			if (ret)
				return ret;
			slot->mapped = true;
		}
		return camss_icp_session_process(dev->hw, &dev->session, &job->frame,
						 job->request_id, &job->vote);
	}

	ret = camss_icp_session_map(dev->hw, &dev->session, job->shadow_dma, used, true);
	if (ret)
		return ret;

	ret = camss_icp_session_process(dev->hw, &dev->session, &job->frame,
					job->request_id, &job->vote);
	unmap = camss_icp_session_map(dev->hw, &dev->session, job->shadow_dma, used, false);

	return ret ?: unmap;
}

static void camx_icp_job_worker(struct work_struct *work)
{
	struct camx_icp_device *dev = container_of(work, struct camx_icp_device, work);
	struct camx_icp_job *job;
	int ret;

	for (;;) {
		spin_lock(&dev->jobs_lock);
		job = list_first_entry_or_null(&dev->jobs, struct camx_icp_job, entry);
		if (job) {
			list_del(&job->entry);
			dev->active_request = job->request_id;
		}
		spin_unlock(&dev->jobs_lock);
		if (!job)
			return;

		ret = camx_icp_run_job(dev, job);
		camx_icp_job_free(dev, job, true, ret);
		spin_lock(&dev->jobs_lock);
		dev->active_request = 0;
		spin_unlock(&dev->jobs_lock);
		atomic_dec(&dev->pending);
	}
}

void camx_icp_jobs_init(struct camx_icp_device *dev)
{
	INIT_LIST_HEAD(&dev->jobs);
	INIT_LIST_HEAD(&dev->free_jobs);
	spin_lock_init(&dev->jobs_lock);
	atomic_set(&dev->pending, 0);
	INIT_WORK(&dev->work, camx_icp_job_worker);
}

void camx_icp_jobs_stop(struct camx_icp_device *dev)
{
	/*
	 * Each submission waits for its firmware reply. Once the worker
	 * drains there is no frame left for A5 to abort.
	 */
	WRITE_ONCE(dev->stopping, true);
	flush_work(&dev->work);
	dev->config = dev->active_config;
	dev->config_generation = dev->active_generation;
}

void camx_icp_jobs_release(struct camx_icp_device *dev)
{
	struct device *dma_dev = camss_icp_dma_device(dev->hw);
	struct camx_icp_job *job, *next;

	for (unsigned int i = 0; i < CAMX_ICP_SHADOW_SLOTS; i++) {
		struct camx_icp_shadow_slot *slot = &dev->shadow_slots[i];

		if (slot->mapped) {
			camss_icp_session_map(dev->hw, &dev->session, slot->dma,
					      CAMX_ICP_SLOT_SIZE, false);
			slot->mapped = false;
		}
		if (slot->cpu) {
			dma_free_coherent(dma_dev, CAMX_ICP_SLOT_SIZE, slot->cpu, slot->dma);
			slot->cpu = NULL;
		}
		slot->in_use = false;
	}

	list_for_each_entry_safe(job, next, &dev->free_jobs, entry) {
		list_del(&job->entry);
		kfree(job);
	}
	dev->free_jobs_count = 0;
}

int camx_icp_job_cancel(struct camx_icp_device *dev, u64 request_id)
{
	struct camx_icp_job *job;

	spin_lock(&dev->jobs_lock);
	if (dev->active_request == request_id) {
		spin_unlock(&dev->jobs_lock);
		return -EBUSY;
	}
	list_for_each_entry(job, &dev->jobs, entry) {
		if (job->request_id != request_id)
			continue;
		if (job->reconfigure) {
			spin_unlock(&dev->jobs_lock);
			return -EBUSY;
		}
		list_del(&job->entry);
		spin_unlock(&dev->jobs_lock);
		camx_icp_job_free(dev, job, true, -ECANCELED);
		atomic_dec(&dev->pending);
		return 0;
	}
	spin_unlock(&dev->jobs_lock);

	return 0;
}

int camx_icp_queue_frame(struct camx_icp_device *dev, struct cam_crm_memory *mem,
			 const struct camx_icp_packet *packet)
{
	const struct camx_cmd_buf *cmd = packet->firmware;
	struct camx_icp_job_context ctx = { .packet = packet, .memory = mem };
	struct camx_icp_job *job;
	const union camss_icp_config *config;
	size_t size;
	int ret;

	if (READ_ONCE(dev->stopping) || !cmd || !packet->header.request_id)
		return -EINVAL;
	if (atomic_read(&dev->pending) >= CAMX_ICP_MAX_REQUESTS)
		return -ENOSPC;

	job = camx_icp_job_alloc(dev);
	if (!job)
		return -ENOMEM;

	ctx.job = job;
	job->dma_device = camss_icp_dma_device(dev->hw);
	job->request_id = packet->header.request_id;
	job->bps = dev->session.engine == CAMSS_ICP_BPS;
	size = job->bps ? sizeof(job->frame.bps) : sizeof(job->frame.ipe);
	if (cmd->length < size) {
		ret = -EINVAL;
		goto fail;
	}

	ret = camss_camx_read(mem, cmd->handle, cmd->offset, cmd->size, size, &job->frame);
	if (ret)
		goto fail;
	ret = camx_icp_read_frame_controls(&ctx, dev->session.engine);
	if (ret)
		goto fail;
	config = job->reconfigure ?: &dev->config;
	job->frames = job->bps ? 1 : le32_to_cpu(job->frame.ipe.frames);
	if (!job->frames || job->frames > CAMSS_ICP_MAX_BATCH ||
	    (!job->bps && job->frames > max_t(u32, le32_to_cpu(config->ipe.max_batch_size), 1))) {
		ret = -EINVAL;
		goto fail;
	}
	ret = camx_icp_shadow_acquire(dev, job);
	if (ret)
		goto fail;

	if (job->bps)
		ret = camx_icp_prepare_bps(&ctx);
	else
		ret = camx_icp_prepare_ipe(&ctx);
	if (ret)
		goto fail;

	ret = camx_icp_job_images(&ctx, config);
	if (ret)
		goto fail;
	if (bitmap_weight(ctx.applied, packet->header.num_patches) != packet->header.num_patches) {
		unsigned int index = find_first_zero_bit(ctx.applied, packet->header.num_patches);

		pr_warn_ratelimited("camss: ICP unused patch %u of %u at offset %u\n",
				    index, packet->header.num_patches,
				    packet->patches[index].dst_offset);
		ret = -EOPNOTSUPP;
		goto fail;
	}
	if (job->reconfigure) {
		dev->config = *job->reconfigure;
		dev->config_generation++;
	}
	job->config_generation = dev->config_generation;

	atomic_inc(&dev->pending);
	spin_lock(&dev->jobs_lock);
	list_add_tail(&job->entry, &dev->jobs);
	spin_unlock(&dev->jobs_lock);
	queue_work(system_unbound_wq, &dev->work);

	return 0;

fail:
	camx_icp_job_free(dev, job, false, 0);
	return ret;
}
