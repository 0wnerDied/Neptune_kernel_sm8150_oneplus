// SPDX-License-Identifier: GPL-2.0-only

#include <linux/overflow.h>
#include <linux/unaligned.h>
#include <uapi/linux/qcom-cam-isp.h>

#include "camss-camx-priv.h"
#include "camss-vfe-17x.h"

#define CAMX_IFE_PACKET_INIT		0x0f000000
#define CAMX_IFE_PACKET_UPDATE		0x0f000001
#define CAMX_IFE_CMD_DIRECT		5
#define CAMX_IFE_CMD_GENERIC		9
#define CAMX_IFE_META_COMMON		3
#define CAMX_IFE_META_GENERIC_COMMON	12
#define CAMX_IFE_MAX_BLOB_BYTES		512
#define CAMX_IFE_MAX_RDI		4
#define CAMX_IFE_MAX_IQ_BYTES		512
#define CAMX_CDM_REG_CONT		3
#define CAMX_IO_OUTPUT			2
#define CAMX_IO_MAX_PLANES		3

struct camx_ife_io_plane {
	u32 width;
	u32 height;
	u32 stride;
	u32 slice_height;
	u32 meta_stride;
	u32 meta_size;
	u32 meta_offset;
	u32 packer_config;
	u32 mode_config;
	u32 tile_config;
	u32 h_init;
	u32 v_init;
};

struct camx_ife_io {
	u32 handles[CAMX_IO_MAX_PLANES];
	u32 offsets[CAMX_IO_MAX_PLANES];
	struct camx_ife_io_plane planes[CAMX_IO_MAX_PLANES];
	u32 format;
	u32 color_space;
	u32 color_pattern;
	u32 bpp;
	u32 rotation;
	u32 resource_type;
	s32 fence;
	s32 early_fence;
	struct camx_cmd_buf aux;
	u32 direction;
	u32 batch_size;
	u32 subsample_pattern;
	u32 subsample_period;
	u32 framedrop_pattern;
	u32 framedrop_period;
	u32 flags;
	u32 padding;
};

static_assert(sizeof(struct camx_ife_io) == 256);

enum camx_ife_blob_type {
	CAMX_IFE_BLOB_HFR = 0,
	CAMX_IFE_BLOB_CLOCK = 1,
	CAMX_IFE_BLOB_BANDWIDTH = 2,
	CAMX_IFE_BLOB_CSID_CLOCK = 4,
	CAMX_IFE_BLOB_FPS = 6,
};

struct camx_ife_hfr {
	u32 ports;
	u32 reserved;
	u32 resource;
	u32 subsample_pattern;
	u32 subsample_period;
	u32 framedrop_pattern;
	u32 framedrop_period;
	u32 port_reserved;
};

struct camx_ife_blob_clock {
	u32 usage;
	u32 rdi_count;
	u64 left_hz;
	u64 right_hz;
	u64 rdi_hz[CAMX_IFE_MAX_RDI];
};

struct camx_ife_bw_path {
	u32 resource;
	u32 reserved;
	u64 camnoc_bps;
	u64 memory_bps;
};

struct camx_ife_bandwidth {
	u32 usage;
	u32 rdi_count;
	struct camx_ife_bw_path left;
	struct camx_ife_bw_path right;
	struct camx_ife_bw_path rdi[CAMX_IFE_MAX_RDI];
};

struct camx_ife_camif {
	u32 crop_width;
	u32 crop_height;
	bool flush_halt;
};

static int camx_ife_raw_register(struct camx_ife_camif *camif, u32 reg, u32 value)
{
	const u32 camif_cfg = VFE_CAMIF_CFG_RAW_CROP_EN | VFE_CAMIF_CFG_VFE_OUTPUT_EN |
			      VFE_CAMIF_CFG_BUS_OUTPUT_EN;

	switch (reg) {
	case VFE_CAMIF_CMD:
		return value == VFE_CAMIF_CLEAR_STATUS ? 0 : -EOPNOTSUPP;
	case VFE_CAMIF_CFG:
		return value == camif_cfg ? 0 : -EOPNOTSUPP;
	case VFE_CAMIF_IRQ_SUBSAMPLE_PATTERN:
		return value == 1 ? 0 : -EOPNOTSUPP;
	case VFE_CAMIF_RAW_CROP_WIDTH:
		camif->crop_width = value;
		return 0;
	case VFE_CAMIF_RAW_CROP_HEIGHT:
		camif->crop_height = value;
		return 0;
	case VFE_MODULE_ZOOM_EN:
		return value & VFE_ZOOM_PIXEL_RAW_DUMP_EN ? 0 : -EOPNOTSUPP;
	case VFE_RAW_DUMP_CFG:
		return value == VFE_RAW_DUMP_CAMIF ? 0 : -EOPNOTSUPP;
	case VFE_DSP_TO_SEL:
		return value ? -EOPNOTSUPP : 0;
	case VFE_ISP_FLUSH_HALT_CFG:
		if (value != VFE_ISP_FLUSH_HALT_CAMIF)
			return -EOPNOTSUPP;
		camif->flush_halt = true;
		return 0;
	case VFE_CAMIF_LINE_SKIP:
	case VFE_CAMIF_PIXEL_SKIP:
	case VFE_CAMIF_SKIP_PERIOD:
		/* CAMIF subsampling is disabled on this route. */
		return 0;
	case 0x040: /* Lens module enable. */
	case 0x044: /* Statistics module enable. */
	case 0x048: /* Color module enable. */
	case 0xaac: /* Statistics configuration. */
	case 0xd8c: /* DS4 luma crop, round and clamp. */
	case 0xdac: /* DS4 chroma crop, round and clamp. */
	case 0xdcc: /* DS16 luma crop, round and clamp. */
	case 0xdec: /* DS16 chroma crop, round and clamp. */
	case 0xe0c: /* Full luma crop, round and clamp. */
	case 0xe2c: /* Full chroma crop, round and clamp. */
	case 0xe4c: /* Face-detection luma crop, round and clamp. */
	case 0xe6c: /* Face-detection chroma crop, round and clamp. */
	case 0xfb0: /* Display module enable. */
	case 0x10cc: /* Display DS4 luma crop, round and clamp. */
	case 0x10e8: /* Display DS4 chroma crop, round and clamp. */
	case 0x1104: /* Display DS16 luma crop, round and clamp. */
	case 0x1120: /* Display DS16 chroma crop, round and clamp. */
	case 0x1134: /* Display full luma crop, round and clamp. */
	case 0x1148: /* Display full chroma crop, round and clamp. */
		/* The CAMIF tap bypasses these image-processing stages. */
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

static int camx_ife_parse_direct(struct cam_crm_memory *mem, const struct camx_cmd_buf *desc,
				 const struct v4l2_pix_format_mplane *pix, bool *flush_halt)
{
	struct camx_ife_camif camif = {
		.crop_width = pix->width - 1,
		.crop_height = pix->height - 1,
	};
	u32 data[CAMX_IFE_MAX_IQ_BYTES / sizeof(u32)];
	unsigned int words = desc->length / sizeof(u32);
	unsigned int idx = 0;
	int ret;

	if (desc->type != CAMX_IFE_CMD_DIRECT || desc->metadata != CAMX_IFE_META_COMMON)
		return -EOPNOTSUPP;
	if (desc->size < sizeof(u32) || desc->length > desc->size || desc->length > sizeof(data) ||
	    !IS_ALIGNED(desc->offset | desc->length, sizeof(u32)))
		return -EINVAL;
	ret = camss_camx_read(mem, desc->handle, desc->offset, desc->size,
			      max_t(size_t, desc->length, sizeof(u32)), data);
	if (ret)
		return ret;

	while (idx < words) {
		u32 header, reg, count;
		unsigned int i;

		if (words - idx < 2)
			return -EINVAL;
		header = data[idx++];
		reg = data[idx++];
		if (header >> 24 != CAMX_CDM_REG_CONT)
			return -EOPNOTSUPP;
		count = header & 0xffff;
		if (header & GENMASK(23, 16) || !count || count > words - idx ||
		    reg > GENMASK(23, 0) || !IS_ALIGNED(reg, sizeof(u32)))
			return -EINVAL;
		for (i = 0; i < count; i++) {
			ret = camx_ife_raw_register(&camif, reg + i * sizeof(u32), data[idx++]);
			if (ret)
				return ret;
		}
	}

	if (camif.crop_width != pix->width - 1 || camif.crop_height != pix->height - 1)
		return -EOPNOTSUPP;
	*flush_halt = camif.flush_halt;

	return 0;
}

static int camx_ife_read_section(struct cam_crm_memory *mem,
				 const struct cam_config_dev_cmd *cmd,
				 const struct camx_packet *pkt, u32 section,
				 size_t bytes, void *dst)
{
	size_t start, offset;

	if (!IS_ALIGNED(section, sizeof(u32)) ||
	    check_add_overflow(sizeof(*pkt), section, &start) ||
	    start > pkt->size || bytes > pkt->size - start ||
	    check_add_overflow((size_t)cmd->offset, start, &offset))
		return -EINVAL;

	return camss_camx_read(mem, cmd->packet_handle, offset, pkt->size - start,
			      bytes, dst);
}

static int camx_ife_parse_io(const struct camx_ife_io *io,
			     const struct v4l2_pix_format_mplane *pix,
			     struct camx_ife_output *out)
{
	const struct camx_ife_io_plane *plane = &io->planes[0];

	if (io->resource_type != CAM_ISP_IFE_OUT_RES_RAW_DUMP ||
	    io->format != CAM_FORMAT_PLAIN16_10 || io->direction != CAMX_IO_OUTPUT ||
	    io->handles[1] || io->handles[2] || io->rotation || io->aux.length ||
	    io->early_fence > 0 || io->batch_size > 1 ||
	    io->subsample_period || io->subsample_pattern > 1 ||
	    io->framedrop_period || io->framedrop_pattern > 1 ||
	    io->flags || plane->meta_size || plane->h_init || plane->v_init)
		return -EOPNOTSUPP;
	if (io->padding || !io->handles[0] || io->fence <= 0 ||
	    plane->width != pix->width || plane->height != pix->height ||
	    plane->stride != pix->plane_fmt[0].bytesperline ||
	    plane->slice_height < pix->height ||
	    check_mul_overflow(plane->stride, plane->slice_height, &out->length))
		return -EINVAL;

	out->handle = io->handles[0];
	out->offset = io->offsets[0];
	out->fence = io->fence;

	return 0;
}

static int camx_ife_parse_hfr(const void *data, size_t size)
{
	struct camx_ife_hfr hfr;

	if (size != sizeof(hfr))
		return -EINVAL;
	memcpy(&hfr, data, sizeof(hfr));
	if (hfr.reserved || hfr.port_reserved)
		return -EINVAL;
	if (hfr.ports != 1 || hfr.resource != CAM_ISP_IFE_OUT_RES_RAW_DUMP ||
	    hfr.subsample_pattern != 1 || hfr.framedrop_pattern != 1 ||
	    hfr.subsample_period || hfr.framedrop_period)
		return -EOPNOTSUPP;

	return 0;
}

static int camx_ife_parse_clock(const void *data, size_t size, u64 *hz)
{
	const size_t prefix = offsetof(struct camx_ife_blob_clock, rdi_hz);
	struct camx_ife_blob_clock clock = {};
	unsigned int i;

	if (size < prefix || size > sizeof(clock))
		return -EINVAL;
	memcpy(&clock, data, size);
	if (clock.rdi_count > CAMX_IFE_MAX_RDI ||
	    size != prefix + clock.rdi_count * sizeof(clock.rdi_hz[0]))
		return -EINVAL;
	if (clock.usage != CAM_ISP_RES_USAGE_SINGLE || clock.right_hz)
		return -EOPNOTSUPP;
	for (i = 0; i < clock.rdi_count; i++)
		if (clock.rdi_hz[i])
			return -EOPNOTSUPP;

	*hz = clock.left_hz;
	return 0;
}

static int camx_ife_parse_bandwidth(const void *data, size_t size,
				    struct camx_ife_votes *votes)
{
	const size_t prefix = offsetof(struct camx_ife_bandwidth, rdi);
	struct camx_ife_bandwidth bw = {};
	unsigned int i;

	if (size < prefix || size > sizeof(bw))
		return -EINVAL;
	memcpy(&bw, data, size);
	if (bw.rdi_count > CAMX_IFE_MAX_RDI || size != prefix + bw.rdi_count * sizeof(bw.rdi[0]))
		return -EINVAL;
	if (bw.usage != CAM_ISP_RES_USAGE_SINGLE || bw.right.camnoc_bps || bw.right.memory_bps)
		return -EOPNOTSUPP;
	for (i = 0; i < bw.rdi_count; i++)
		if (bw.rdi[i].camnoc_bps || bw.rdi[i].memory_bps)
			return -EOPNOTSUPP;

	votes->camnoc_bps = bw.left.camnoc_bps;
	votes->memory_bps = bw.left.memory_bps;
	return 0;
}

static int camx_ife_handle_blob(u32 type, const u8 *data, size_t size,
				struct camx_ife_votes *votes)
{
	switch (type) {
	case CAMX_IFE_BLOB_HFR:
		return camx_ife_parse_hfr(data, size);
	case CAMX_IFE_BLOB_CLOCK:
		return camx_ife_parse_clock(data, size, &votes->vfe_hz);
	case CAMX_IFE_BLOB_BANDWIDTH:
		return camx_ife_parse_bandwidth(data, size, votes);
	case CAMX_IFE_BLOB_CSID_CLOCK:
		if (size != sizeof(u64))
			return -EINVAL;
		votes->csid_hz = get_unaligned_le64(data);
		return 0;
	case CAMX_IFE_BLOB_FPS:
		if (size != sizeof(u32))
			return -EINVAL;
		votes->fps = get_unaligned_le32(data);
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

static int camx_ife_parse_generic(struct cam_crm_memory *mem, const struct camx_cmd_buf *desc,
				  struct camx_ife_votes *votes)
{
	u8 data[CAMX_IFE_MAX_BLOB_BYTES];
	size_t len = desc->length;
	u32 seen = 0;
	const u8 *ptr;
	int ret;

	if (desc->type != CAMX_IFE_CMD_GENERIC || desc->metadata != CAMX_IFE_META_GENERIC_COMMON)
		return -EOPNOTSUPP;
	if (!len || len > sizeof(data) || len > desc->size ||
	    !IS_ALIGNED(desc->offset, sizeof(u32)))
		return -EINVAL;
	ret = camss_camx_read(mem, desc->handle, desc->offset, desc->size, len, data);
	if (ret)
		return ret;
	for (ptr = data; len >= sizeof(u32);) {
		u32 word = get_unaligned_le32(ptr);
		u32 size = word >> 8;
		u32 type = word & 0xff;

		ptr += sizeof(u32);
		len -= sizeof(u32);
		if (!size || !IS_ALIGNED(size, sizeof(u32)) || size > len)
			return -EINVAL;
		if (type > CAMX_IFE_BLOB_FPS)
			return -EOPNOTSUPP;
		if (seen & BIT(type))
			return -EINVAL;
		ret = camx_ife_handle_blob(type, ptr, size, votes);
		if (ret)
			return ret;
		seen |= BIT(type);
		ptr += size;
		len -= size;
	}

	return len ? -EINVAL : 0;
}

int camss_camx_parse_ife_packet(struct cam_crm_memory *mem,
				const struct cam_config_dev_cmd *cmd,
				const struct v4l2_pix_format_mplane *pix,
				struct camx_ife_config *config)
{
	struct camx_packet pkt;
	struct camx_cmd_buf buffers[2];
	struct camx_ife_io io;
	size_t cmds_size;
	int ret;

	if (cmd->packet_handle > U32_MAX || cmd->offset > SIZE_MAX ||
	    !IS_ALIGNED(cmd->offset, sizeof(u64)))
		return -EINVAL;

	ret = camss_camx_read(mem, cmd->packet_handle, cmd->offset,
			      sizeof(pkt), sizeof(pkt), &pkt);
	if (ret)
		return ret;
	/* shortcut: one native RAW route until additional IFE outputs are supported. */
	if (pkt.flags || pkt.num_patches || !pkt.num_cmd_buf ||
	    pkt.num_cmd_buf > ARRAY_SIZE(buffers) || pkt.num_io_configs > 1)
		return -EOPNOTSUPP;
	if (pkt.padding)
		return -EINVAL;
	switch (pkt.op_code) {
	case CAMX_IFE_PACKET_INIT:
		config->type = CAMX_IFE_INIT;
		break;
	case CAMX_IFE_PACKET_UPDATE:
		if (!pkt.request_id || pkt.request_id > S64_MAX || pkt.num_io_configs != 1)
			return -EINVAL;
		config->type = CAMX_IFE_UPDATE;
		break;
	default:
		return -EOPNOTSUPP;
	}
	config->request_id = pkt.request_id;
	cmds_size = pkt.num_cmd_buf * sizeof(buffers[0]);
	ret = camx_ife_read_section(mem, cmd, &pkt, pkt.cmd_buf_offset,
				    cmds_size, buffers);
	if (ret)
		return ret;
	if (pkt.kmd_cmd_buf_index || pkt.kmd_cmd_buf_offset != buffers[0].length)
		return -EINVAL;
	ret = camx_ife_parse_direct(mem, &buffers[0], pix, &config->flush_halt);
	if (ret)
		return ret;
	if (pkt.num_cmd_buf == ARRAY_SIZE(buffers)) {
		ret = camx_ife_parse_generic(mem, &buffers[1], &config->votes);
		if (ret)
			return ret;
	}
	if (!pkt.num_io_configs)
		return 0;

	if (pkt.io_configs_offset < pkt.cmd_buf_offset + cmds_size)
		return -EINVAL;
	ret = camx_ife_read_section(mem, cmd, &pkt, pkt.io_configs_offset, sizeof(io), &io);
	if (ret)
		return ret;

	return camx_ife_parse_io(&io, pix, &config->output);
}
