// SPDX-License-Identifier: GPL-2.0-only

#include <linux/overflow.h>
#include <linux/unaligned.h>
#include <uapi/linux/qcom-cam-isp.h>

#include "camss-camx-priv.h"

#define CAMX_IFE_PACKET_INIT		0x0f000000
#define CAMX_IFE_PACKET_UPDATE		0x0f000001
#define CAMX_IFE_CMD_GENERIC		9
#define CAMX_IFE_META_GENERIC_COMMON	12
#define CAMX_IFE_MAX_BLOB_BYTES		512
#define CAMX_IFE_MAX_RDI		4
#define CAMX_IFE_MAX_PATCHES		32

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

static int camx_ife_parse_io(const struct camx_io_config *io,
			     const struct camss_camx_ife *ife,
			     struct camx_ife_output *out)
{
	const struct v4l2_pix_format_mplane *pix = &ife->video->active_fmt.fmt.pix_mp;
	unsigned int i;

	if (io->resource_type != ife->out.res_type || io->format != ife->out.format ||
	    io->direction != CAMX_IO_OUTPUT || io->rotation || io->aux.length ||
	    io->early_fence > 0 || io->batch_size > 1 ||
	    io->subsample_period || io->subsample_pattern > 1 ||
	    io->framedrop_period || io->framedrop_pattern > 1 ||
	    io->flags || io->handles[2] || (pix->num_planes == 1 && io->handles[1]))
		return -EOPNOTSUPP;
	if (io->padding || io->fence <= 0)
		return -EINVAL;
	for (i = 0; i < pix->num_planes; i++) {
		const struct camx_io_plane *plane = &io->planes[i];
		struct camx_ife_buffer_plane *buf = &out->planes[i];
		u32 width = pix->width;
		u32 height = i ? pix->height / 2 : pix->height;

		if (!io->handles[i] || plane->height != height || plane->slice_height < height ||
		    plane->meta_size || plane->h_init || plane->v_init)
			return -EINVAL;
		if (pix->num_planes == 1) {
			/* CamX encodes the CSI bit width in RAW I/O dimensions. */
			if (io->bpp == 10 || io->bpp == 16)
				width = DIV_ROUND_UP(io->bpp * width, 8);
			if ((plane->width != pix->width && plane->width != width) ||
			    plane->stride != pix->plane_fmt[0].bytesperline)
				return -EINVAL;
		} else if ((plane->width != width && (!i || plane->width != width / 2)) ||
			   plane->stride < width || plane->stride > U16_MAX ||
			   !IS_ALIGNED(plane->stride, 16) || plane->meta_stride ||
			   plane->meta_offset) {
			return -EINVAL;
		}
		if (check_mul_overflow(plane->stride, plane->slice_height, &buf->length))
			return -EINVAL;
		buf->handle = io->handles[i];
		buf->offset = io->offsets[i];
		buf->stride = plane->stride;
	}

	out->num_planes = pix->num_planes;
	out->fence = io->fence;

	return 0;
}

static int camx_ife_parse_hfr(const void *data, size_t size, u32 resource)
{
	struct camx_ife_hfr hfr;

	if (size != sizeof(hfr))
		return -EINVAL;
	memcpy(&hfr, data, sizeof(hfr));
	if (hfr.reserved || hfr.port_reserved)
		return -EINVAL;
	if (hfr.ports != 1 || hfr.resource != resource ||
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
				struct camx_ife_votes *votes, u32 resource)
{
	switch (type) {
	case CAMX_IFE_BLOB_HFR:
		return camx_ife_parse_hfr(data, size, resource);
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
				  struct camx_ife_votes *votes, u32 resource)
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
		ret = camx_ife_handle_blob(type, ptr, size, votes, resource);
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
				const struct camss_camx_ife *ife,
				struct camx_ife_config *config)
{
	struct camx_packet pkt;
	struct camx_cmd_buf buffers[2];
	struct camx_packet_patch patches[CAMX_IFE_MAX_PATCHES];
	struct camx_io_config io;
	size_t cmds_size, sections_end;
	int ret;

	if (cmd->packet_handle > U32_MAX || cmd->offset > SIZE_MAX ||
	    !IS_ALIGNED(cmd->offset, sizeof(u64)))
		return -EINVAL;

	ret = camss_camx_read(mem, cmd->packet_handle, cmd->offset,
			      sizeof(pkt), sizeof(pkt), &pkt);
	if (ret)
		return ret;
	/* shortcut: one native output per exclusive IFE lease. */
	if (pkt.flags || pkt.num_patches > ARRAY_SIZE(patches) || !pkt.num_cmd_buf ||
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
	ret = camss_camx_read_packet_section(mem, cmd, &pkt, pkt.cmd_buf_offset,
				    cmds_size, buffers);
	if (ret)
		return ret;
	sections_end = (size_t)pkt.cmd_buf_offset + cmds_size;
	if (pkt.num_io_configs) {
		if (pkt.io_configs_offset < sections_end)
			return -EINVAL;
		ret = camss_camx_read_packet_section(mem, cmd, &pkt, pkt.io_configs_offset,
					    sizeof(io), &io);
		if (ret)
			return ret;
		sections_end = (size_t)pkt.io_configs_offset + sizeof(io);
	}
	if (pkt.num_patches) {
		if (pkt.patch_offset < sections_end)
			return -EINVAL;
		ret = camss_camx_read_packet_section(mem, cmd, &pkt, pkt.patch_offset,
					    pkt.num_patches * sizeof(patches[0]), patches);
		if (ret)
			return ret;
	}
	if (pkt.kmd_cmd_buf_index || pkt.kmd_cmd_buf_offset != buffers[0].length)
		return -EINVAL;
	if (pkt.num_cmd_buf == ARRAY_SIZE(buffers)) {
		ret = camx_ife_parse_generic(mem, &buffers[1], &config->votes, ife->out.res_type);
		if (ret)
			return ret;
	}
	if (pkt.num_io_configs) {
		ret = camx_ife_parse_io(&io, ife, &config->output);
		if (ret)
			return ret;
	}

	return camss_camx_parse_ife_iq(mem, &buffers[0], ife, patches, pkt.num_patches, config);
}
