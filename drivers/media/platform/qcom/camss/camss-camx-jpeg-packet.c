// SPDX-License-Identifier: GPL-2.0-only
/* Snapshot and validate the CamX Titan JPEG packet before it reaches MMIO. */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/dma-fence.h>
#include <linux/log2.h>
#include <linux/overflow.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include "../cam-sync.h"
#include "camss-camx-jpeg.h"
#include "camss-camx-priv.h"

#define CAMX_JPEG_INPUT		1
#define CAMX_JPEG_MAX_PATCHES	(2 * CAMSS_JPEG_MAX_PLANES)
#define CAMX_JPEG_CDM_WRITE	0x03000001

#define CAMX_FORMAT_PLAIN8	12
#define CAMX_FORMAT_NV21	31
#define CAMX_FORMAT_NV12	32
#define CAMX_FORMAT_YUV422	34
#define CAMX_FORMAT_Y_ONLY	45

#define JPEG_ENCODE_CORE_CFG	0x00c
#define JPEG_ENCODE_CMD		0x010
#define JPEG_ENCODE_IRQ_MASK	0x018
#define JPEG_ENCODE_FE_CFG	0x024
#define JPEG_ENCODE_FE_PLANES	GENMASK(18, 16)
#define JPEG_ENCODE_WE_CFG	0x0c0
#define JPEG_ENCODE_WE_LIMIT	0x0e8
#define JPEG_ENCODE_WE_STRIDE	0x0f4
#define JPEG_ENCODE_WE_H_INIT	0x100
#define JPEG_ENCODE_WE_V_INIT	0x10c
#define JPEG_ENCODE_WE_STEP	0x118
#define JPEG_ENCODE_WE_HEIGHT	0x124
#define JPEG_ENCODE_DMI_CFG	0x298
#define JPEG_ENCODE_DMI_ADDR	0x29c
#define JPEG_ENCODE_DMI_DATA	0x2a0

struct camx_jpeg_params {
	s32 clock_index;
	s32 result_size;
};

struct camx_jpeg_cdm_write {
	__le32 header;
	__le32 reg;
	__le32 value;
};

struct camx_jpeg_packet {
	struct camx_cmd_buf desc[2];
	struct camx_packet_patch patches[CAMX_JPEG_MAX_PATCHES];
	struct camx_io_config io[2];
	unsigned int num_patches;
};

static const u16 camx_jpeg_read_addr[] = { 0x038, 0x044, 0x050 };
static const u16 camx_jpeg_write_addr[] = { 0x0cc, 0x0d0, 0x0d4 };
static const u16 camx_jpeg_read_size[] = { 0x060, 0x068, 0x070 };
static const u16 camx_jpeg_read_stride[] = { 0x064, 0x06c, 0x08c };

static bool camx_jpeg_register_ok(u32 reg, u32 value)
{
	switch (reg) {
	case JPEG_ENCODE_CORE_CFG:
		return (value & ~BIT(7)) == 0x01080013;
	case JPEG_ENCODE_CMD:
		return value == 0x770;
	case JPEG_ENCODE_IRQ_MASK:
		return value == 0x6455ca9c || value == U32_MAX;
	case JPEG_ENCODE_FE_CFG:
		return value == 0x0a012270 || value == 0x0a032170 ||
		       value == 0x0a033170 || value == 0x0a072070;
	case JPEG_ENCODE_WE_CFG:
		return value == 0x15011030;
	case JPEG_ENCODE_DMI_CFG:
		return !value || value == 0x11;
	case 0x03c:
	case 0x048:
	case 0x054:
	case 0x074 ... 0x088:
	case JPEG_ENCODE_WE_H_INIT:
	case JPEG_ENCODE_WE_V_INIT:
	case 0x14c ... 0x17c:
	case JPEG_ENCODE_DMI_ADDR:
		return !value;
	case 0x038:
	case 0x044:
	case 0x050:
	case 0x060 ... 0x070:
	case 0x08c:
	case 0x0cc ... 0x0d4:
	case JPEG_ENCODE_WE_LIMIT:
	case JPEG_ENCODE_WE_STRIDE:
	case JPEG_ENCODE_WE_STEP:
	case JPEG_ENCODE_WE_HEIGHT:
	case 0x130:
	case 0x13c:
	case 0x140:
	case 0x26c ... 0x284:
	case 0x28c ... 0x294:
	case JPEG_ENCODE_DMI_DATA:
	case 0x2e8 ... 0x300:
		return true;
	default:
		return false;
	}
}

static int camx_jpeg_read_packet(struct cam_crm_memory *mem,
				 const struct cam_config_dev_cmd *cmd,
				 enum camss_jpeg_engine kind,
				 struct camx_jpeg_packet *jpeg, u64 *request_id)
{
	struct camx_packet pkt;
	int ret;

	if (cmd->packet_handle > U32_MAX || cmd->offset > SIZE_MAX ||
	    !IS_ALIGNED(cmd->offset, sizeof(u64)))
		return -EINVAL;

	ret = camss_camx_read(mem, cmd->packet_handle, cmd->offset,
			      sizeof(pkt), sizeof(pkt), &pkt);
	if (ret)
		return ret;
	if ((pkt.op_code & 0xff) != kind || !pkt.request_id ||
	    pkt.size > SZ_64K || pkt.num_io_configs != ARRAY_SIZE(jpeg->io) ||
	    pkt.num_cmd_buf != ARRAY_SIZE(jpeg->desc) ||
	    pkt.num_patches > ARRAY_SIZE(jpeg->patches))
		return -EINVAL;

	ret = camss_camx_read_packet_section(mem, cmd, &pkt, pkt.cmd_buf_offset,
					     sizeof(jpeg->desc), jpeg->desc);
	if (ret)
		return ret;
	ret = camss_camx_read_packet_section(mem, cmd, &pkt, pkt.io_configs_offset,
					     sizeof(jpeg->io), jpeg->io);
	if (ret)
		return ret;

	if (kind == CAMSS_JPEG_ENCODER) {
		const struct camx_cmd_buf *cdm = &jpeg->desc[0];

		if (!pkt.num_patches || pkt.kmd_cmd_buf_index ||
		    pkt.kmd_cmd_buf_offset != cdm->length ||
		    !cdm->length || cdm->length > cdm->size ||
		    cdm->length % sizeof(struct camx_jpeg_cdm_write) ||
		    cdm->length > CAMSS_JPEG_MAX_WRITES * sizeof(struct camx_jpeg_cdm_write) ||
		    !IS_ALIGNED(cdm->offset, sizeof(u32)))
			return -EINVAL;
		ret = camss_camx_read_packet_section(mem, cmd, &pkt, pkt.patch_offset,
						     pkt.num_patches * sizeof(*jpeg->patches),
						     jpeg->patches);
		if (ret)
			return ret;
	}

	jpeg->num_patches = pkt.num_patches;
	*request_id = pkt.request_id;

	return 0;
}

static int camx_jpeg_map_plane(struct cam_crm_memory *mem, const struct camx_io_config *io,
			       unsigned int plane, u32 length, struct camx_jpeg_plane *out)
{
	enum dma_data_direction dir = io->direction == CAMX_IO_OUTPUT ?
				       DMA_FROM_DEVICE : DMA_TO_DEVICE;
	int ret;

	out->buffer = cam_crm_mem_get(mem, io->handles[plane]);
	if (!out->buffer)
		return -ENOENT;

	out->offset = io->offsets[plane];
	out->length = length;
	ret = cam_crm_mem_dma_view(out->buffer, CAM_CRM_JPEG_DMA_TOKEN, dir,
				   out->offset, out->length, &out->dma);
	if (ret)
		return ret;
	if (out->dma.iova > U32_MAX || length - 1 > U32_MAX - out->dma.iova)
		return -ERANGE;

	return 0;
}

static int camx_jpeg_num_planes(const struct camx_io_config *io)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(io->handles); i++)
		if (!io->handles[i])
			break;
	if (!i || memchr_inv(&io->handles[i], 0, sizeof(u32) * (ARRAY_SIZE(io->handles) - i)))
		return -EINVAL;

	return i;
}

static unsigned int camx_jpeg_format_planes(const struct camx_io_config *io)
{
	switch (io->format) {
	case CAMX_FORMAT_PLAIN8:
	case CAMX_FORMAT_Y_ONLY:
		return 1;
	case CAMX_FORMAT_NV12:
	case CAMX_FORMAT_NV21:
		return 2;
	case CAMX_FORMAT_YUV422:
		return 3;
	default:
		return 0;
	}
}

static int camx_jpeg_layout(const struct camx_io_plane *plane, u32 *length)
{
	if (!plane->width || plane->width > CAMSS_JPEG_MAX_DIM ||
	    !plane->height || plane->height > CAMSS_JPEG_MAX_DIM ||
	    plane->stride < plane->width || plane->stride > U16_MAX ||
	    plane->slice_height < plane->height ||
	    plane->slice_height > CAMSS_JPEG_MAX_DIM ||
	    plane->meta_stride || plane->meta_size || plane->meta_offset ||
	    check_mul_overflow(plane->stride, plane->slice_height, length))
		return -EINVAL;

	return 0;
}

static int camx_jpeg_plane_for_reg(u32 reg, bool *output)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(camx_jpeg_read_addr); i++) {
		if (reg == camx_jpeg_read_addr[i]) {
			*output = false;
			return i;
		}
		if (reg == camx_jpeg_write_addr[i]) {
			*output = true;
			return i;
		}
	}

	return -ENOENT;
}

static int camx_jpeg_apply_patches(const struct camx_jpeg_packet *pkt,
				   const struct camx_io_config *in,
				   const struct camx_io_config *out,
				   struct camx_jpeg_job *job)
{
	const struct camx_cmd_buf *desc = &pkt->desc[0];
	unsigned long inputs = 0, outputs = 0;
	unsigned int i;

	for (i = 0; i < pkt->num_patches; i++) {
		const struct camx_packet_patch *patch = &pkt->patches[i];
		struct camss_jpeg_write *write;
		bool output;
		u32 offset;
		int plane;

		if (patch->dst_handle != desc->handle || patch->dst_offset < desc->offset)
			return -EINVAL;
		offset = patch->dst_offset - desc->offset;
		if (offset >= desc->length ||
		    offset % sizeof(struct camx_jpeg_cdm_write) !=
		    offsetof(struct camx_jpeg_cdm_write, value))
			return -EINVAL;

		write = &job->frame.writes[offset / sizeof(struct camx_jpeg_cdm_write)];
		plane = camx_jpeg_plane_for_reg(write->reg, &output);
		if (plane < 0 || write->value)
			return -EINVAL;

		if (output) {
			if (!job->output[plane].buffer || test_and_set_bit(plane, &outputs) ||
			    patch->src_handle != out->handles[plane] ||
			    patch->src_offset != out->offsets[plane])
				return -EINVAL;
			write->value = job->output[plane].dma.iova;
		} else {
			if (!job->input[plane].buffer || test_and_set_bit(plane, &inputs) ||
			    patch->src_handle != in->handles[plane] ||
			    patch->src_offset != in->offsets[plane])
				return -EINVAL;
			write->value = job->input[plane].dma.iova;
		}
	}

	return inputs == GENMASK(job->frame.num_inputs - 1, 0) && (outputs & 1) ?
		0 : -EINVAL;
}

static int camx_jpeg_read_cdm(struct cam_crm_memory *mem, const struct camx_cmd_buf *desc,
			     struct camss_jpeg_frame *frame, u32 *regs)
{
	DECLARE_BITMAP(seen, 0x300 / sizeof(u32) + 1) = { };
	struct camx_jpeg_cdm_write *cmds;
	unsigned int i, num_quant = 0;
	bool dmi = false;
	int ret;

	cmds = kmalloc(desc->length, GFP_KERNEL_ACCOUNT);
	if (!cmds)
		return -ENOMEM;

	ret = camss_camx_read(mem, desc->handle, desc->offset, desc->length,
			      desc->length, cmds);
	if (ret)
		goto free;

	frame->num_writes = desc->length / sizeof(*cmds);
	for (i = 0; i < frame->num_writes; i++) {
		u32 reg = le32_to_cpu(cmds[i].reg);
		u32 value = le32_to_cpu(cmds[i].value);
		bool output;

		if (le32_to_cpu(cmds[i].header) != CAMX_JPEG_CDM_WRITE ||
		    !IS_ALIGNED(reg, sizeof(u32)) || !camx_jpeg_register_ok(reg, value)) {
			ret = -EINVAL;
			goto free;
		}
		if (reg == JPEG_ENCODE_DMI_CFG) {
			if (value ? dmi || num_quant : !dmi || num_quant != 128) {
				ret = -EINVAL;
				goto free;
			}
			dmi = value;
		} else if (reg == JPEG_ENCODE_DMI_DATA) {
			if (!dmi || ++num_quant > 128) {
				ret = -EINVAL;
				goto free;
			}
		} else if (test_and_set_bit(reg / sizeof(u32), seen) &&
			   reg != JPEG_ENCODE_IRQ_MASK) {
			ret = -EINVAL;
			goto free;
		}
		if (camx_jpeg_plane_for_reg(reg, &output) >= 0 && value) {
			ret = -EINVAL;
			goto free;
		}
		frame->writes[i] = (struct camss_jpeg_write) { reg, value };
		regs[reg / sizeof(u32)] = value;
	}

	if (dmi || !test_bit(JPEG_ENCODE_CORE_CFG / sizeof(u32), seen) ||
	    !test_bit(JPEG_ENCODE_CMD / sizeof(u32), seen) ||
	    !test_bit(JPEG_ENCODE_WE_CFG / sizeof(u32), seen) ||
	    !test_bit(JPEG_ENCODE_FE_CFG / sizeof(u32), seen))
		ret = -EINVAL;

free:
	kfree(cmds);

	return ret;
}

static int camx_jpeg_encoder_planes(struct cam_crm_memory *mem,
				    const struct camx_io_config *in,
				    const struct camx_io_config *out,
				    struct camx_jpeg_job *job, const u32 *regs)
{
	u32 limit = regs[JPEG_ENCODE_WE_LIMIT / 4];
	u32 stride = regs[JPEG_ENCODE_WE_STRIDE / 4];
	u32 height = regs[JPEG_ENCODE_WE_HEIGHT / 4];
	u32 fe = regs[JPEG_ENCODE_FE_CFG / 4];
	int inputs = camx_jpeg_num_planes(in);
	int outputs = camx_jpeg_num_planes(out);
	unsigned int i;
	int ret;

	if (inputs <= 0 || outputs <= 0 || inputs != camx_jpeg_format_planes(in) ||
	    FIELD_GET(JPEG_ENCODE_FE_PLANES, fe) != GENMASK(inputs - 1, 0) ||
	    !limit || limit > GENMASK(28, 0) ||
	    !stride || stride > U16_MAX || !is_power_of_2(height) ||
	    regs[JPEG_ENCODE_WE_STEP / 4] != stride ||
	    (u64)stride * height > limit)
		return -EINVAL;

	job->frame.num_inputs = inputs;
	job->frame.output_limit = limit;
	for (i = 0; i < inputs; i++) {
		const struct camx_io_plane *plane = &in->planes[i];
		u32 size = regs[camx_jpeg_read_size[i] / 4];
		u32 read_stride = regs[camx_jpeg_read_stride[i] / 4];
		u32 length;

		ret = camx_jpeg_layout(plane, &length);
		if (ret)
			return ret;
		if (read_stride != plane->stride ||
		    (size & U16_MAX) >= read_stride ||
		    (size >> 16) >= plane->slice_height)
			return -EINVAL;

		ret = camx_jpeg_map_plane(mem, in, i, length, &job->input[i]);
		if (ret)
			return ret;
	}

	for (i = 0; i < outputs; i++) {
		u32 length = limit;

		if (i) {
			ret = camx_jpeg_layout(&out->planes[i], &length);
			if (ret)
				return ret;
		}

		ret = camx_jpeg_map_plane(mem, out, i, length, &job->output[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static int camx_jpeg_parse_encoder(struct cam_crm_memory *mem,
				    const struct camx_jpeg_packet *pkt,
				    const struct camx_io_config *in,
				    const struct camx_io_config *out,
				    struct camx_jpeg_job *job)
{
	u32 *regs;
	unsigned int used = 0, i;
	int ret;

	regs = kcalloc(0x300 / sizeof(u32) + 1, sizeof(*regs), GFP_KERNEL_ACCOUNT);
	if (!regs)
		return -ENOMEM;

	ret = camx_jpeg_read_cdm(mem, &pkt->desc[0], &job->frame, regs);
	if (!ret)
		ret = camx_jpeg_encoder_planes(mem, in, out, job, regs);
	kfree(regs);
	if (ret)
		return ret;

	ret = camx_jpeg_apply_patches(pkt, in, out, job);
	if (ret)
		return ret;

	for (i = 0; i < job->frame.num_writes; i++)
		if (job->frame.writes[i].reg != JPEG_ENCODE_IRQ_MASK)
			job->frame.writes[used++] = job->frame.writes[i];
	job->frame.num_writes = used;

	return 0;
}

static int camx_jpeg_dma_plane(struct cam_crm_memory *mem, const struct camx_io_config *io,
			      unsigned int index, struct camx_jpeg_plane *map,
			      struct camss_jpeg_plane *plane)
{
	const struct camx_io_plane *layout = &io->planes[index];
	u32 length;
	int ret;

	ret = camx_jpeg_layout(layout, &length);
	if (ret)
		return ret;
	if (layout->h_init > layout->stride - layout->width ||
	    layout->v_init > layout->slice_height - layout->height ||
	    (index && ((layout->width | layout->h_init) & 1)))
		return -EINVAL;

	ret = camx_jpeg_map_plane(mem, io, index, length, map);
	if (ret)
		return ret;

	*plane = (struct camss_jpeg_plane) {
		.address = map->dma.iova,
		.width = layout->width,
		.height = layout->height,
		.stride = layout->stride,
		.x = layout->h_init,
		.y = layout->v_init,
	};

	return 0;
}

static int camx_jpeg_parse_dma(struct cam_crm_memory *mem, const struct camx_io_config *in,
			       const struct camx_io_config *out, struct camx_jpeg_job *job)
{
	int inputs = camx_jpeg_num_planes(in);
	unsigned int i;

	if (inputs <= 0 || inputs > 2 || inputs != camx_jpeg_num_planes(out) ||
	    inputs != camx_jpeg_format_planes(in) || in->format != out->format)
		return -EINVAL;

	job->frame.num_inputs = inputs;
	for (i = 0; i < inputs; i++) {
		struct camss_jpeg_plane *src = &job->frame.input[i];
		struct camss_jpeg_plane *dst = &job->frame.output[i];
		int ret;

		ret = camx_jpeg_dma_plane(mem, in, i, &job->input[i], src);
		if (ret)
			return ret;
		ret = camx_jpeg_dma_plane(mem, out, i, &job->output[i], dst);
		if (ret)
			return ret;

		if (dst->x || dst->y || src->width < dst->width || src->height < dst->height ||
		    src->width > dst->width * CAMSS_JPEG_MAX_SCALE ||
		    src->height > dst->height * CAMSS_JPEG_MAX_SCALE)
			return -EINVAL;
	}

	return 0;
}

static bool camx_jpeg_io_overlap(const struct camx_jpeg_job *job)
{
	unsigned int i, j;

	for (i = 0; i < CAMSS_JPEG_MAX_PLANES && job->input[i].buffer; i++) {
		const struct camx_jpeg_plane *a = &job->input[i];

		for (j = 0; j < CAMSS_JPEG_MAX_PLANES && job->output[j].buffer; j++) {
			const struct camx_jpeg_plane *b = &job->output[j];

			if (a->dma.dmabuf == b->dma.dmabuf &&
			    (u64)a->offset < (u64)b->offset + b->length &&
			    (u64)b->offset < (u64)a->offset + a->length)
				return true;
		}
	}
	return false;
}

int camx_jpeg_parse(struct cam_crm_memory *mem, const struct cam_config_dev_cmd *cmd,
		    enum camss_jpeg_engine kind, struct camx_jpeg_job *job)
{
	struct camx_jpeg_packet pkt;
	const struct camx_io_config *in, *out;
	const struct camx_cmd_buf *desc = &pkt.desc[1];
	struct camx_jpeg_params params;
	int ret;

	ret = camx_jpeg_read_packet(mem, cmd, kind, &pkt, &job->request_id);
	if (ret)
		return ret;

	in = &pkt.io[0];
	out = &pkt.io[1];
	if (in->direction != CAMX_JPEG_INPUT)
		swap(in, out);
	if (in->direction != CAMX_JPEG_INPUT || out->direction != CAMX_IO_OUTPUT ||
	    out->fence <= 0 || in->rotation || out->rotation)
		return -EINVAL;

	if (desc->length != sizeof(params) || desc->size < desc->length ||
	    !IS_ALIGNED(desc->offset, sizeof(u32)))
		return -EINVAL;
	ret = camss_camx_read(mem, desc->handle, desc->offset, sizeof(params),
			      sizeof(params), &params);
	if (ret)
		return ret;

	job->params = cam_crm_mem_get(mem, desc->handle);
	if (!job->params)
		return -ENOENT;
	job->result_offset = (size_t)desc->offset + offsetof(struct camx_jpeg_params, result_size);

	if (kind == CAMSS_JPEG_ENCODER)
		ret = camx_jpeg_parse_encoder(mem, &pkt, in, out, job);
	else
		ret = camx_jpeg_parse_dma(mem, in, out, job);
	if (ret)
		return ret;
	if (camx_jpeg_io_overlap(job))
		return -EINVAL;

	if (in->fence > 0) {
		job->input_fence = cam_sync_input_fence_get(in->fence);
		if (IS_ERR(job->input_fence))
			return PTR_ERR(job->input_fence);
	}
	job->output_fence = cam_sync_output_fence_get(out->fence);
	if (IS_ERR(job->output_fence))
		return PTR_ERR(job->output_fence);

	return job->input_fence == job->output_fence ? -EINVAL : 0;
}
