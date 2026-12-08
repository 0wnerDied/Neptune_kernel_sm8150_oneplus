// SPDX-License-Identifier: GPL-2.0-only

#include <linux/overflow.h>
#include <uapi/linux/qcom-cam-isp.h>

#include "camss-camx-priv.h"

#define CAMX_IFE_PACKET_INIT		0x0f000000
#define CAMX_IFE_CMD_DIRECT		5
#define CAMX_IFE_META_COMMON		3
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

int camss_camx_parse_ife_init(struct cam_crm_memory *mem,
			      const struct cam_config_dev_cmd *cmd,
			      const struct v4l2_pix_format_mplane *pix,
			      struct camx_ife_output *output)
{
	struct camx_packet pkt;
	struct camx_cmd_buf direct;
	struct camx_ife_io io;
	u32 reserve;
	int ret;

	if (cmd->packet_handle > U32_MAX || cmd->offset > SIZE_MAX ||
	    !IS_ALIGNED(cmd->offset, sizeof(u64)))
		return -EINVAL;

	ret = camss_camx_read(mem, cmd->packet_handle, cmd->offset,
			      sizeof(pkt), sizeof(pkt), &pkt);
	if (ret)
		return ret;
	/* shortcut: native RAW initialization until typed IQ support is available. */
	if (pkt.op_code != CAMX_IFE_PACKET_INIT || pkt.flags || pkt.num_patches ||
	    pkt.num_cmd_buf != 1 || pkt.num_io_configs > 1)
		return -EOPNOTSUPP;
	if (pkt.padding)
		return -EINVAL;
	ret = camx_ife_read_section(mem, cmd, &pkt, pkt.cmd_buf_offset,
				    sizeof(direct), &direct);
	if (ret)
		return ret;
	if (direct.type != CAMX_IFE_CMD_DIRECT || direct.metadata != CAMX_IFE_META_COMMON ||
	    direct.length || pkt.kmd_cmd_buf_index || pkt.kmd_cmd_buf_offset)
		return -EOPNOTSUPP;
	if (direct.size < sizeof(reserve) || !IS_ALIGNED(direct.offset, sizeof(u32)))
		return -EINVAL;
	ret = camss_camx_read(mem, direct.handle, direct.offset,
			      direct.size, sizeof(reserve), &reserve);
	if (ret || !pkt.num_io_configs)
		return ret;

	if (pkt.io_configs_offset < pkt.cmd_buf_offset + sizeof(direct))
		return -EINVAL;
	ret = camx_ife_read_section(mem, cmd, &pkt, pkt.io_configs_offset, sizeof(io), &io);
	if (ret)
		return ret;

	return camx_ife_parse_io(&io, pix, output);
}
