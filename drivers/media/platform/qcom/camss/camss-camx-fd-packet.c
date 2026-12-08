// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm Titan175 CamX face detection packets. */

#include <linux/dma-fence.h>
#include <linux/overflow.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include <uapi/linux/qcom-cam-isp.h>

#include "../cam-sync.h"
#include "camss-camx-fd.h"
#include "camss-camx-priv.h"

#define CAMX_FD_FRAME_UPDATE	0x08000000
#define CAMX_FD_CMD_GENERIC	0
#define CAMX_FD_CMD_CDM		1
#define CAMX_FD_BLOB_VOTE	0
#define CAMX_FD_BLOB_RAW		1
#define CAMX_FD_CDM_RANDOM	0x04000000
#define CAMX_FD_IO_INPUT	1
#define CAMX_FD_FORMAT_PLAIN8	12
#define CAMX_FD_FORMAT_BLOB	20
#define CAMX_FD_FORMAT_Y_ONLY	45
#define CAMX_FD_WORK_BYTES	218496
#define CAMX_FD_RAW_BYTES	(CAMSS_FD_RAW_WORDS * sizeof(__le32))

static int camx_fd_parse_settings(struct cam_crm_memory *mem,
				   const struct camx_cmd_buf *desc,
				   struct camss_fd_frame *frame)
{
	__le32 cdm[1 + 2 * CAMSS_FD_SETTINGS];
	unsigned int i;
	int ret;

	if (desc->length != sizeof(cdm))
		return -EINVAL;
	ret = camss_camx_read(mem, desc->handle, desc->offset, desc->size,
			     sizeof(cdm), cdm);
	if (ret)
		return ret;

	if (le32_to_cpu(cdm[0]) != (CAMX_FD_CDM_RANDOM | CAMSS_FD_SETTINGS))
		return -EINVAL;
	for (i = 0; i < CAMSS_FD_SETTINGS; i++) {
		if (le32_to_cpu(cdm[1 + 2 * i]) != camss_fd_settings[i])
			return -EINVAL;
		frame->settings[i] = le32_to_cpu(cdm[2 + 2 * i]);
	}

	if ((frame->settings[CAMSS_FD_CONDITION] & ~(BIT(8) | GENMASK(1, 0))) != BIT(5) ||
	    frame->settings[CAMSS_FD_REGION_X] || frame->settings[CAMSS_FD_REGION_Y] ||
	    frame->settings[CAMSS_FD_THRESHOLD] & GENMASK(31, 30))
		return -EINVAL;

	return 0;
}

static int camx_fd_parse_generic(struct cam_crm_memory *mem,
				  const struct camx_cmd_buf *desc,
				  const struct camx_fd_vote *acquire,
				  struct camx_fd_request *req)
{
	u8 bytes[2 * sizeof(u32) + sizeof(*acquire) + sizeof(u32)];
	u64 clock = acquire->clock, bandwidth = acquire->bandwidth;
	bool raw_seen = false, vote_seen = false;
	size_t pos = 0;
	int ret;

	if (desc->length > sizeof(bytes))
		return -EINVAL;
	if (desc->length) {
		ret = camss_camx_read(mem, desc->handle, desc->offset, desc->size,
				     desc->length, bytes);
		if (ret)
			return ret;
	}

	while (pos < desc->length) {
		u32 header, len;

		if (desc->length - pos < sizeof(header))
			return -EINVAL;
		header = get_unaligned_le32(bytes + pos);
		len = header >> 8;
		pos += sizeof(header);
		if (!IS_ALIGNED(len, sizeof(u32)) || len > desc->length - pos)
			return -EINVAL;

		switch (header & 0xff) {
		case CAMX_FD_BLOB_VOTE:
			if (vote_seen || len != sizeof(*acquire))
				return -EINVAL;
			vote_seen = true;
			clock = get_unaligned_le64(bytes + pos);
			bandwidth = get_unaligned_le64(bytes + pos + sizeof(u64));
			break;
		case CAMX_FD_BLOB_RAW:
			if (raw_seen || len != sizeof(u32) ||
			    get_unaligned_le32(bytes + pos) > 1)
				return -EINVAL;
			raw_seen = true;
			req->raw = get_unaligned_le32(bytes + pos);
			break;
		default:
			return -EINVAL;
		}
		pos += len;
	}

	if (clock > CAMSS_FD_MAX_CLOCK || bandwidth > CAMSS_FD_MAX_BANDWIDTH)
		return -ERANGE;

	req->frame.clock = clock;
	req->frame.bandwidth = bandwidth;

	return 0;
}

static size_t camx_fd_input_size(const struct camss_fd_frame *frame,
				  const struct camx_io_config *io)
{
	static const struct {
		u16 width;
		u16 height;
	} modes[] = { { 320, 240 }, { 640, 480 }, { 427, 240 }, { 854, 480 } };
	const struct camx_io_plane *plane = &io->planes[0];
	u32 mode = frame->settings[CAMSS_FD_IMAGE];

	switch (io->format) {
	case CAMX_FD_FORMAT_PLAIN8:
	case CAM_FORMAT_NV21:
	case CAM_FORMAT_NV12:
	case CAMX_FD_FORMAT_Y_ONLY:
		break;
	default:
		return 0;
	}

	if (mode >= ARRAY_SIZE(modes) ||
	    plane->width != frame->settings[CAMSS_FD_WIDTH] ||
	    plane->height != frame->settings[CAMSS_FD_HEIGHT] ||
	    plane->stride != frame->settings[CAMSS_FD_STRIDE] ||
	    !plane->width || plane->width > ALIGN(modes[mode].width, 16) ||
	    !plane->height || plane->height > modes[mode].height ||
	    plane->stride < max_t(u32, plane->width, modes[mode].width) ||
	    plane->stride > SZ_4K || plane->slice_height < modes[mode].height ||
	    plane->slice_height > SZ_1K || plane->meta_size)
		return 0;

	return plane->stride * plane->slice_height;
}

static int camx_fd_add_buffer(struct cam_crm_memory *mem, struct camx_fd_request *req,
			       const struct camx_io_config *io)
{
	struct camx_fd_buffer *buf;
	struct dma_fence *fence;
	enum dma_data_direction dir;
	enum camx_fd_port port;
	size_t len;
	u32 *address;
	int ret;

	if (io->direction == CAMX_FD_IO_INPUT) {
		if (io->resource_type)
			return -EINVAL;
		port = CAMX_FD_INPUT;
		dir = DMA_TO_DEVICE;
		address = &req->frame.input;
		len = camx_fd_input_size(&req->frame, io);
	} else if (io->direction == CAMX_IO_OUTPUT) {
		if (io->format != CAMX_FD_FORMAT_BLOB || io->handles[1] || io->handles[2])
			return -EINVAL;
		dir = DMA_FROM_DEVICE;
		switch (io->resource_type) {
		case 0:
			port = CAMX_FD_RESULTS;
			address = &req->frame.output;
			len = sizeof(struct camss_fd_results);
			break;
		case 1:
			port = CAMX_FD_RAW;
			address = NULL;
			len = CAMX_FD_RAW_BYTES;
			break;
		case 2:
			port = CAMX_FD_WORK;
			dir = DMA_BIDIRECTIONAL;
			address = &req->frame.work;
			len = CAMX_FD_WORK_BYTES;
			break;
		default:
			return -EINVAL;
		}
		if (io->planes[0].stride < len || io->planes[0].meta_size)
			return -EINVAL;
	} else {
		return -EINVAL;
	}

	buf = &req->buffers[port];
	if (buf->mem || !io->handles[0] || !len)
		return -EINVAL;

	buf->mem = cam_crm_mem_get(mem, io->handles[0]);
	if (!buf->mem)
		return -ENOENT;
	buf->offset = io->offsets[0];
	buf->length = len;
	ret = cam_crm_mem_dma_view(buf->mem, CAM_CRM_FD_DMA_TOKEN, dir, buf->offset,
				    len, &buf->dma);
	if (ret)
		return ret;
	if (upper_32_bits(buf->dma.iova) || len - 1 > U32_MAX - buf->dma.iova ||
	    !IS_ALIGNED(buf->dma.iova, sizeof(u32)))
		return -ERANGE;
	if (address)
		*address = buf->dma.iova;

	if (io->fence > 0) {
		fence = port == CAMX_FD_INPUT ? cam_sync_input_fence_get(io->fence) :
			cam_sync_output_fence_get(io->fence);
		if (IS_ERR(fence))
			return PTR_ERR(fence);
		buf->fence = fence;
	}

	return 0;
}

static bool camx_fd_buffers_disjoint(const struct camx_fd_request *req)
{
	const struct camx_fd_buffer *buffers = req->buffers;
	unsigned int i, j;

	for (i = 0; i < CAMX_FD_PORTS; i++) {
		if (!buffers[i].mem)
			continue;
		for (j = 0; j < i; j++) {
			if (buffers[i].dma.dmabuf == buffers[j].dma.dmabuf &&
			    (u64)buffers[i].offset < (u64)buffers[j].offset + buffers[j].length &&
			    (u64)buffers[j].offset < (u64)buffers[i].offset + buffers[i].length)
				return false;
			if (j == CAMX_FD_INPUT && buffers[i].fence &&
			    buffers[i].fence == buffers[j].fence)
				return false;
		}
	}

	return true;
}

int camx_fd_parse_request(struct cam_crm_memory *mem,
			   const struct cam_config_dev_cmd *cmd,
			   const struct camx_fd_vote *vote, struct camx_fd_request *req)
{
	struct camx_cmd_buf descs[2], *generic, *cdm;
	struct camx_io_config io;
	struct camx_packet pkt;
	unsigned int i;
	u32 offset;
	int ret;

	if (!cmd->packet_handle || cmd->packet_handle > U32_MAX ||
	    (size_t)cmd->offset != cmd->offset)
		return -EINVAL;
	ret = camss_camx_read(mem, cmd->packet_handle, cmd->offset, sizeof(pkt),
			     sizeof(pkt), &pkt);
	if (ret)
		return ret;
	if (pkt.op_code != CAMX_FD_FRAME_UPDATE || !pkt.request_id || pkt.num_patches ||
	    pkt.num_cmd_buf != ARRAY_SIZE(descs) || pkt.kmd_cmd_buf_index >= ARRAY_SIZE(descs) ||
	    pkt.num_io_configs < CAMX_FD_PORTS - 1 || pkt.num_io_configs > CAMX_FD_PORTS)
		return -EINVAL;

	ret = camss_camx_read_packet_section(mem, cmd, &pkt, pkt.cmd_buf_offset,
					     sizeof(descs), descs);
	if (ret)
		return ret;

	generic = &descs[pkt.kmd_cmd_buf_index];
	cdm = &descs[1 - pkt.kmd_cmd_buf_index];
	if (generic->metadata != CAMX_FD_CMD_GENERIC || cdm->metadata != CAMX_FD_CMD_CDM ||
	    generic->length > pkt.kmd_cmd_buf_offset || pkt.kmd_cmd_buf_offset > generic->size)
		return -EINVAL;

	ret = camx_fd_parse_settings(mem, cdm, &req->frame);
	if (ret)
		return ret;
	ret = camx_fd_parse_generic(mem, generic, vote, req);
	if (ret)
		return ret;

	for (i = 0; i < pkt.num_io_configs; i++) {
		if (check_add_overflow(pkt.io_configs_offset, (u32)(i * sizeof(io)), &offset))
			return -EINVAL;
		ret = camss_camx_read_packet_section(mem, cmd, &pkt, offset, sizeof(io), &io);
		if (ret)
			return ret;
		ret = camx_fd_add_buffer(mem, req, &io);
		if (ret)
			return ret;
	}

	if (!req->buffers[CAMX_FD_INPUT].mem || !req->buffers[CAMX_FD_WORK].mem ||
	    !req->buffers[CAMX_FD_RESULTS].fence ||
	    (req->raw && !req->buffers[CAMX_FD_RAW].mem) || !camx_fd_buffers_disjoint(req))
		return -EINVAL;

	req->id = pkt.request_id;

	return 0;
}
