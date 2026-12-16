// SPDX-License-Identifier: GPL-2.0-only

#include <linux/overflow.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/qcom/ubwc.h>
#include <linux/unaligned.h>
#include <uapi/linux/qcom-cam-isp.h>

#include "camss-camx-priv.h"

#define CAMX_IFE_PACKET_OP_MASK		GENMASK(3, 0)
#define CAMX_IFE_PACKET_INIT		0
#define CAMX_IFE_PACKET_UPDATE		1
#define CAMX_IFE_CMD_GENERIC		9
#define CAMX_IFE_META_LEFT		1
#define CAMX_IFE_META_RIGHT		2
#define CAMX_IFE_META_COMMON		3
#define CAMX_IFE_META_DUAL		9
#define CAMX_IFE_META_GENERIC_COMMON	12
#define CAMX_IFE_MAX_RDI		4
#define CAMX_IFE_BW_SLOTS		7
#define CAMX_IFE_META_ROWS		16
#define CAMX_IFE_MAX_HFR_PERIOD		31
#define CAMX_IFE_RDI_HFR_PERIOD		3

enum camx_ife_blob_type {
	CAMX_IFE_BLOB_HFR = 0,
	CAMX_IFE_BLOB_CLOCK = 1,
	CAMX_IFE_BLOB_BANDWIDTH = 2,
	CAMX_IFE_BLOB_UBWC = 3,
	CAMX_IFE_BLOB_CSID_CLOCK = 4,
	CAMX_IFE_BLOB_FPS = 6,
};

struct camx_ife_hfr_port {
	u32 resource;
	u32 subsample_pattern;
	u32 subsample_period;
	u32 framedrop_pattern;
	u32 framedrop_period;
	u32 port_reserved;
};

struct camx_ife_hfr {
	u32 ports;
	u32 reserved;
	struct camx_ife_hfr_port port[CAMX_IFE_MAX_OUTPUTS];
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
	/* The HAL reserves seven slots, but SM8150 uses at most four votes. */
	struct camx_ife_bw_path rdi[CAMX_IFE_BW_SLOTS];
};

struct camx_ife_ubwc_plane {
	u32 resource;
	u32 meta_stride;
	u32 meta_size;
	u32 meta_offset;
	u32 packer;
	u32 mode;
	u32 loss_config;
	u32 tile;
	u32 h_init;
	u32 v_init;
};

struct camx_ife_ubwc_blob {
	u32 version;
	u32 ports;
	struct camx_ife_ubwc_plane plane[2];
};

#define CAMX_IFE_MAX_BLOB_BYTES (7 * sizeof(u32) + sizeof(u64) + \
				sizeof(struct camx_ife_hfr) + \
				sizeof(struct camx_ife_blob_clock) + \
				sizeof(struct camx_ife_bandwidth) + \
				sizeof(struct camx_ife_ubwc_blob))

static int camx_ife_parse_ubwc(const void *data, size_t size, const struct camss_camx_ife *ife,
			     struct vfe_175_ubwc_config *ubwc)
{
	enum vfe_175_ubwc_format format = camss_camx_ubwc_format(ife->out.format);
	const struct qcom_ubwc_cfg_data *platform;
	struct camx_ife_ubwc_blob blob;
	u32 packer = 0xe, tile_width, tile_height, tile_bytes, line_bytes;
	u32 mode, stride, rem, tile;
	unsigned int i;

	if (!format || size != sizeof(blob))
		return -EINVAL;
	memcpy(&blob, data, sizeof(blob));
	if (blob.version != 1 || blob.ports != 1)
		return -EOPNOTSUPP;
	platform = qcom_ubwc_config_get_data();
	if (IS_ERR(platform))
		return PTR_ERR(platform);
	if (platform->ubwc_enc_version != UBWC_3_0 || platform->highest_bank_bit > 31 ||
	    platform->highest_bank_bit < 0)
		return -EOPNOTSUPP;
	/* UBWC 3.0 with bank spreading and the platform DDR bank selection. */
	mode = (platform->highest_bank_bit << 5) | BIT(3) | BIT(2) | 3;
	if (format == VFE_175_UBWC_TP10) {
		packer = 0xb;
		tile_width = 48;
		tile_height = 4;
		tile_bytes = 64;
		line_bytes = DIV_ROUND_UP(ife->out.width, 3) * 4;
		mode |= BIT(11);
	} else if (format == VFE_175_UBWC_NV12_4R) {
		tile_width = 64;
		tile_height = 4;
		tile_bytes = 64;
		line_bytes = ife->out.width;
		mode |= BIT(12);
	} else {
		tile_width = 32;
		tile_height = 8;
		tile_bytes = 32;
		line_bytes = ife->out.width;
	}
	rem = line_bytes & 0x3f;
	tile = rem ? (((tile_bytes - rem) & 0x3f) << 23) : 0;
	stride = ALIGN(DIV_ROUND_UP(ife->out.width, tile_width), 64);
	for (i = 0; i < ARRAY_SIZE(blob.plane); i++) {
		const struct camx_ife_ubwc_plane *plane = &blob.plane[i];
		u32 height = i ? ife->out.height / 2 : ife->out.height;
		u32 rows = ALIGN(DIV_ROUND_UP(height, tile_height), CAMX_IFE_META_ROWS);

		/* CamX carries either the single-row or 16-row metadata bus stride. */
		if (plane->meta_stride != stride &&
		    plane->meta_stride != stride * CAMX_IFE_META_ROWS)
			return -EINVAL;
		if (plane->resource != ife->out.res_type ||
		    plane->meta_size != ALIGN(stride * rows, SZ_4K) ||
		    plane->meta_offset || plane->packer != packer ||
		    (plane->tile && plane->tile != tile) ||
		    plane->h_init || plane->v_init || plane->mode != (mode | (i << 10)) ||
		    (plane->loss_config && plane->loss_config != 1 && plane->loss_config != 17))
			return -EINVAL;
		ubwc->plane[i] = (struct vfe_175_ubwc_plane) {
			.metadata_stride = plane->meta_stride,
			.metadata_size = plane->meta_size,
			.mode = plane->mode,
			.loss_config = plane->loss_config,
			.tile = plane->tile,
		};
	}
	ubwc->format = format;

	return 0;
}

static int camx_ife_find_output(const struct camss_camx_ife *ife, u32 resource)
{
	int rdi = camss_camx_ife_rdi(resource);
	unsigned int i;

	if (rdi >= 0)
		return ife->paths & BIT(rdi) ? CAMX_IFE_RDI_OUTPUT(rdi) : -EOPNOTSUPP;
	if (resource == ife->out.res_type)
		return 0;
	for (i = 0; i < ife->num_aux; i++)
		if (resource == ife->aux[i].res_type)
			return i + 1;

	return -EOPNOTSUPP;
}

static int camx_ife_parse_downscale(const struct camx_io_config *io,
				    const struct cam_isp_out_port_info *port,
				    struct camx_ife_output *out)
{
	const struct camx_io_plane *plane = &io->planes[0];
	struct camx_ife_buffer_plane *buf = &out->planes[0];
	u32 width = port->width * 4;
	u32 height = ALIGN(port->height / 2, 2);

	if (io->format != port->format || !io->handles[0] || io->handles[1] || io->handles[2] ||
	    plane->width != width || plane->height != height || plane->slice_height < height ||
	    plane->stride < ALIGN(width, 16) || plane->stride > U16_MAX ||
	    !IS_ALIGNED(plane->stride, 16) || plane->meta_size || plane->meta_stride ||
	    plane->meta_offset || plane->h_init || plane->v_init ||
	    check_mul_overflow(plane->stride, plane->slice_height, &buf->length))
		return -EINVAL;
	buf->handle = io->handles[0];
	buf->offset = io->offsets[0];
	buf->stride = plane->stride;
	out->num_planes = 1;
	out->fence = io->fence;

	return 0;
}

static int camx_ife_parse_stats(const struct camx_io_config *io,
				const struct camx_ife_stats_port *stats, struct camx_ife_output *out)
{
	const struct camx_io_plane *plane = &io->planes[0];

	if ((io->format != CAM_FORMAT_PLAIN128 && io->format != stats->format) ||
	    !io->handles[0] || io->handles[1] || io->handles[2] ||
	    plane->width != stats->bytes || plane->height != 1 || plane->slice_height != 1 ||
	    plane->stride != stats->bytes || plane->meta_size || plane->meta_stride ||
	    plane->meta_offset || plane->h_init || plane->v_init)
		return -EINVAL;
	out->planes[0] = (struct camx_ife_buffer_plane) {
		.handle = io->handles[0],
		.offset = io->offsets[0],
		.stride = plane->stride,
		.length = stats->bytes,
	};
	out->num_planes = 1;
	out->fence = io->fence;

	return 0;
}

/* The acquired port controls chroma order. Both tags use the same plane layout. */
static bool camx_ife_same_layout(u32 format, u32 port)
{
	if (port == CAM_FORMAT_NV12 || port == CAM_FORMAT_NV21)
		return format == CAM_FORMAT_NV12 || format == CAM_FORMAT_NV21;

	return format == port;
}

static int camx_ife_parse_fd(const struct camx_io_config *io,
			    const struct cam_isp_out_port_info *port,
			    struct camx_ife_output *out)
{
	unsigned int num_planes = port->format == CAM_FORMAT_Y_ONLY ? 1 : 2;
	unsigned int i;

	if (!camx_ife_same_layout(io->format, port->format) &&
	    (num_planes != 1 || io->format != CAM_FORMAT_PLAIN8))
		return -EINVAL;
	if (num_planes == 1 && io->handles[1])
		return -EINVAL;
	for (i = 0; i < num_planes; i++) {
		const struct camx_io_plane *plane = &io->planes[i];
		struct camx_ife_buffer_plane *buf = &out->planes[i];
		u32 height = i ? port->height / 2 : port->height;

		if (!io->handles[i] || (plane->width != port->width &&
		    (!i || plane->width != port->width / 2)) || plane->height != height ||
		    plane->slice_height < height || plane->stride < port->width ||
		    plane->stride > U16_MAX || !IS_ALIGNED(plane->stride, 16) ||
		    plane->meta_stride || plane->meta_size || plane->meta_offset ||
		    plane->h_init || plane->v_init ||
		    check_mul_overflow(plane->stride, plane->slice_height, &buf->length))
			return -EINVAL;
		buf->handle = io->handles[i];
		buf->offset = io->offsets[i];
		buf->stride = plane->stride;
	}
	out->num_planes = num_planes;
	out->fence = io->fence;

	return 0;
}

static int camx_ife_parse_rdi(const struct camx_io_config *io, const struct camss_camx_ife *ife,
			     unsigned int rdi, struct camx_ife_output *out)
{
	const struct vfe_line *line = &ife->camss->vfe[ife->hw_index].line[rdi];
	const struct v4l2_pix_format_mplane *pix = &line->video_out.active_fmt.fmt.pix_mp;
	const struct camx_io_plane *plane = &io->planes[0];
	struct camx_ife_buffer_plane *buf = &out->planes[0];

	if (io->format != ife->rdi[rdi].out.format || !io->handles[0] || io->handles[1] ||
	    !plane->height || !plane->width || plane->slice_height < plane->height ||
	    plane->stride < plane->width || plane->meta_size || plane->meta_stride ||
	    plane->meta_offset || plane->h_init || plane->v_init ||
	    check_mul_overflow(plane->stride, plane->slice_height, &buf->length))
		return -EINVAL;
	if (io->format == CAM_FORMAT_MIPI_RAW_10 &&
	    ((plane->width != pix->width && plane->width != DIV_ROUND_UP(pix->width * 10, 8)) ||
	     plane->height != pix->height || plane->stride < pix->plane_fmt[0].bytesperline ||
	     !IS_ALIGNED(plane->stride, 16)))
		return -EINVAL;
	if (io->format == CAM_FORMAT_PLAIN16_10 &&
	    (io->bpp != 10 || plane->width != DIV_ROUND_UP(pix->width * 10, 8) ||
	     plane->height != pix->height || plane->stride != pix->plane_fmt[0].bytesperline))
		return -EINVAL;
	buf->handle = io->handles[0];
	buf->offset = io->offsets[0];
	buf->stride = plane->stride;
	out->num_planes = 1;
	out->fence = io->fence;

	return 0;
}

static int camx_ife_io_frames(const struct camx_io_config *io,
			     const struct camx_ife_hfr_config *hfr, unsigned int slot)
{
	bool batch = hfr->batch_outputs & BIT(slot);
	u32 subsample = batch ? hfr->period : 0;
	u32 skip = batch ? 0 : hfr->period;

	if (!hfr->period) {
		if (io->subsample_period || io->subsample_pattern > 1 ||
		    io->framedrop_period || io->framedrop_pattern > 1)
			return -EOPNOTSUPP;
	} else if (io->subsample_period != subsample || io->subsample_pattern != BIT(subsample) ||
		   io->framedrop_period != skip || io->framedrop_pattern != 1) {
		return -EINVAL;
	}

	return subsample + 1;
}

static int camx_ife_parse_io(const struct camx_io_config *io, const struct camss_camx_ife *ife,
			     const struct vfe_175_ubwc_config *ubwc, struct camx_ife_config *config)
{
	const struct v4l2_pix_format_mplane *pix = &ife->video->active_fmt.fmt.pix_mp;
	struct camx_ife_output *out;
	unsigned int i;
	int slot, frames;

	if (io->direction != CAMX_IO_OUTPUT || io->aux.length ||
	    io->early_fence > 0 || io->batch_size > 1 || io->flags || io->handles[2])
		return -EOPNOTSUPP;
	if (io->fence <= 0)
		return -EINVAL;
	slot = camx_ife_find_output(ife, io->resource_type);
	if (slot < 0)
		return slot;
	/* The RAW10 RDI carries sensor-order pixels even with the HAL orientation tag. */
	if (io->rotation && (slot < CAMX_IFE_CAMIF_OUTPUTS || io->rotation != 1 ||
			     io->format != CAM_FORMAT_MIPI_RAW_10 || io->bpp != 10))
		return -EOPNOTSUPP;
	out = &config->outputs[slot];
	if (out->num_planes)
		return -EINVAL;
	frames = camx_ife_io_frames(io, &config->hfr, slot);
	if (frames < 0)
		return frames;
	out->frames = frames;
	if (slot >= CAMX_IFE_CAMIF_OUTPUTS)
		return camx_ife_parse_rdi(io, ife, slot - CAMX_IFE_CAMIF_OUTPUTS, out);
	if (slot) {
		const struct camx_ife_stats_port *stats = camss_camx_ife_stats_port(io->resource_type);

		if (stats) {
			config->stats_mask |= stats->enable;
			return camx_ife_parse_stats(io, stats, out);
		}
		if (io->resource_type == CAM_ISP_IFE_OUT_RES_FD)
			return camx_ife_parse_fd(io, &ife->aux[slot - 1], out);
		return camx_ife_parse_downscale(io, &ife->aux[slot - 1], out);
	}
	if (!camx_ife_same_layout(io->format, ife->out.format) ||
	    (pix->num_planes == 1 && io->handles[1]))
		return -EINVAL;
	for (i = 0; i < pix->num_planes; i++) {
		const struct camx_io_plane *plane = &io->planes[i];
		struct camx_ife_buffer_plane *buf = &out->planes[i];
		u32 width = pix->width;
		u32 height = i ? pix->height / 2 : pix->height;
		u32 bytes;

		if (!io->handles[i] || plane->height != height || plane->slice_height < height ||
		    plane->h_init || plane->v_init)
			return -EINVAL;
		if (ubwc->format) {
			const struct vfe_175_ubwc_plane *layout = &ubwc->plane[i];
			bool tp10 = ubwc->format == VFE_175_UBWC_TP10;
			u32 row_stride = layout->metadata_stride / CAMX_IFE_META_ROWS;
			u32 stride_align = ubwc->format == VFE_175_UBWC_NV12 ? 128 : 256;
			u32 slice_align = ubwc->format == VFE_175_UBWC_NV12 ? 32 : 16;

			width = tp10 ? DIV_ROUND_UP(width, 48) * 64 :
				ALIGN(width, ubwc->format == VFE_175_UBWC_NV12 ? 32 : 64);
			if (plane->width != width || plane->stride < width ||
			    plane->stride > U16_MAX ||
			    !IS_ALIGNED(plane->stride, stride_align) ||
			    !IS_ALIGNED(plane->slice_height, slice_align) ||
			    (plane->meta_stride != layout->metadata_stride &&
			     (!IS_ALIGNED(plane->meta_stride, 64) ||
			      plane->meta_stride != row_stride)) ||
			    plane->meta_size != layout->metadata_size || plane->meta_offset ||
			    plane->packer_config != (tp10 ? 0xb : 0xe) ||
			    plane->mode_config != layout->mode ||
			    plane->tile_config != layout->tile)
				return -EINVAL;
		} else if (plane->meta_size) {
			return -EINVAL;
		} else if (pix->num_planes == 1) {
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
		if (check_mul_overflow(plane->stride, plane->slice_height, &bytes))
			return -EINVAL;
		if (ubwc->format) {
			if (bytes > U32_MAX - (SZ_4K - 1) ||
			    check_add_overflow(ALIGN(bytes, SZ_4K), plane->meta_size, &bytes))
				return -EINVAL;
		}
		buf->handle = io->handles[i];
		buf->offset = io->offsets[i];
		buf->stride = plane->stride;
		buf->length = bytes;
	}

	out->num_planes = pix->num_planes;
	out->fence = io->fence;

	return 0;
}

/* Legacy blobs can reserve more whole entries than the active count. */
static bool camx_ife_array_fits(size_t bytes, size_t stride, u32 count)
{
	return !(bytes % stride) && count <= bytes / stride;
}

static int camx_ife_parse_hfr(const void *data, size_t size, const struct camss_camx_ife *ife,
			     struct camx_ife_hfr_config *config)
{
	const size_t prefix = offsetof(struct camx_ife_hfr, port);
	struct camx_ife_hfr hfr;
	unsigned int i;
	u32 seen = 0;

	if (size < prefix || size > sizeof(hfr))
		return -EINVAL;
	memcpy(&hfr, data, size);
	if (!hfr.ports || !camx_ife_array_fits(size - prefix, sizeof(hfr.port[0]), hfr.ports))
		return -EINVAL;
	*config = (struct camx_ife_hfr_config) {};
	for (i = 0; i < hfr.ports; i++) {
		const struct camx_ife_hfr_port *port = &hfr.port[i];
		u32 period = max(port->subsample_period, port->framedrop_period);
		int slot = camx_ife_find_output(ife, port->resource);

		if (slot < 0)
			return slot;
		if (seen & BIT(slot))
			return -EINVAL;
		seen |= BIT(slot);
		if (period > CAMX_IFE_MAX_HFR_PERIOD || port->framedrop_pattern != 1 ||
		    port->subsample_pattern != BIT(port->subsample_period) ||
		    (port->subsample_period && port->framedrop_period) ||
		    (slot >= CAMX_IFE_CAMIF_OUTPUTS && port->subsample_period > CAMX_IFE_RDI_HFR_PERIOD))
			return -EINVAL;
		if (i && period != config->period)
			return -EINVAL;
		config->period = period;
		if (port->subsample_period)
			config->batch_outputs |= BIT(slot);
	}

	return 0;
}

static int camx_ife_parse_clock(const void *data, size_t size, unsigned long paths, u32 usage,
				struct camx_ife_votes *votes)
{
	const size_t prefix = offsetof(struct camx_ife_blob_clock, rdi_hz);
	struct camx_ife_blob_clock clock = {};
	unsigned int i;

	if (size < prefix || size > sizeof(clock))
		return -EINVAL;
	memcpy(&clock, data, size);
	if (!camx_ife_array_fits(size - prefix, sizeof(clock.rdi_hz[0]), clock.rdi_count))
		return -EINVAL;
	if (clock.usage != usage)
		return -EOPNOTSUPP;
	if (paths & BIT(VFE_LINE_PIX))
		votes->vfe_hz = clock.left_hz;
	if (usage == CAM_ISP_RES_USAGE_DUAL)
		votes->peer_vfe_hz = clock.right_hz;

	/* CamX does not know which IFE hosts each RDI clock vote. */
	if (paths & GENMASK(VFE_LINE_PIX - 1, 0))
		for (i = 0; i < clock.rdi_count; i++)
			votes->vfe_hz = max(votes->vfe_hz, clock.rdi_hz[i]);

	return 0;
}

static int camx_ife_parse_bandwidth(const void *data, size_t size, unsigned long paths, u32 usage,
				    struct camx_ife_votes *votes)
{
	const size_t prefix = offsetof(struct camx_ife_bandwidth, rdi);
	struct camx_ife_bandwidth bw = {};
	unsigned int i;

	if (size < prefix || size > sizeof(bw))
		return -EINVAL;
	memcpy(&bw, data, size);
	if (bw.rdi_count > CAMX_IFE_MAX_RDI ||
	    !camx_ife_array_fits(size - prefix, sizeof(bw.rdi[0]), bw.rdi_count))
		return -EINVAL;
	if (bw.usage != usage)
		return -EOPNOTSUPP;
	if (paths & BIT(VFE_LINE_PIX)) {
		votes->camnoc_bps = bw.left.camnoc_bps;
		votes->memory_bps = bw.left.memory_bps;
	}
	if (usage == CAM_ISP_RES_USAGE_DUAL) {
		votes->peer_camnoc_bps = bw.right.camnoc_bps;
		votes->peer_memory_bps = bw.right.memory_bps;
	}
	for_each_set_bit(i, &paths, min_t(u32, bw.rdi_count, VFE_LINE_PIX)) {
		if (check_add_overflow(votes->camnoc_bps, bw.rdi[i].camnoc_bps, &votes->camnoc_bps) ||
		    check_add_overflow(votes->memory_bps, bw.rdi[i].memory_bps, &votes->memory_bps))
			return -ERANGE;
	}
	return 0;
}

static int camx_ife_handle_blob(u32 type, const u8 *data, size_t size,
				const struct camss_camx_ife *ife, struct camx_ife_config *config)
{
	struct camx_ife_votes *votes = &config->votes;
	u32 usage = ife->peer ? CAM_ISP_RES_USAGE_DUAL : CAM_ISP_RES_USAGE_SINGLE;

	switch (type) {
	case CAMX_IFE_BLOB_HFR:
		return camx_ife_parse_hfr(data, size, ife, &config->hfr);
	case CAMX_IFE_BLOB_CLOCK:
		return camx_ife_parse_clock(data, size, ife->paths, usage, votes);
	case CAMX_IFE_BLOB_BANDWIDTH:
		return camx_ife_parse_bandwidth(data, size, ife->paths, usage, votes);
	case CAMX_IFE_BLOB_UBWC:
		return camx_ife_parse_ubwc(data, size, ife, &config->ubwc);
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
				  const struct camss_camx_ife *ife, struct camx_ife_config *config)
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
		ret = camx_ife_handle_blob(type, ptr, size, ife, config);
		if (ret)
			return ret;
		seen |= BIT(type);
		ptr += size;
		len -= size;
	}

	return len ? -EINVAL : 0;
}

struct camx_ife_commands {
	const struct camx_cmd_buf *common;
	const struct camx_cmd_buf *generic;
	const struct camx_cmd_buf *left;
	const struct camx_cmd_buf *right;
	const struct camx_cmd_buf *dual;
};

static int camx_ife_collect_commands(const struct camx_packet *pkt,
				     const struct camx_cmd_buf *buffers, bool split,
				     struct camx_ife_commands *cmds)
{
	unsigned int i;

	if (pkt->kmd_cmd_buf_index >= pkt->num_cmd_buf)
		return -EINVAL;
	cmds->common = &buffers[pkt->kmd_cmd_buf_index];
	if (cmds->common->metadata != CAMX_IFE_META_COMMON ||
	    pkt->kmd_cmd_buf_offset != cmds->common->length)
		return -EINVAL;

	for (i = 0; i < pkt->num_cmd_buf; i++) {
		const struct camx_cmd_buf *desc = &buffers[i];
		const struct camx_cmd_buf **slot;

		if (desc == cmds->common)
			continue;
		switch (desc->metadata) {
		case CAMX_IFE_META_GENERIC_COMMON:
			if (!desc->length)
				continue;
			slot = &cmds->generic;
			break;
		case CAMX_IFE_META_LEFT:
			slot = &cmds->left;
			break;
		case CAMX_IFE_META_RIGHT:
			slot = &cmds->right;
			break;
		case CAMX_IFE_META_DUAL:
			if (desc->type != CAMX_IFE_CMD_GENERIC)
				return -EINVAL;
			slot = &cmds->dual;
			break;
		default:
			if (!desc->length)
				continue;
			return -EOPNOTSUPP;
		}
		if (*slot)
			return -EINVAL;
		*slot = desc;
	}

	if (!!cmds->left != split || !!cmds->right != split || !!cmds->dual != split)
		return -EINVAL;
	return 0;
}

int camss_camx_parse_ife_packet(struct cam_crm_memory *mem,
				const struct cam_config_dev_cmd *cmd,
				struct camss_camx_ife *ife,
				struct camx_ife_config *config)
{
	const struct vfe_175_ubwc_config *ubwc = &ife->ubwc;
	struct camx_ife_commands cmds = {};
	struct camx_packet_patch *patches __free(kvfree) = NULL;
	struct camx_packet pkt;
	struct camx_cmd_buf buffers[5];
	struct camx_io_config io;
	size_t cmds_size, io_size, sections_end;
	int io_error = 0;
	unsigned int i;
	int ret;

	if (cmd->packet_handle > U32_MAX || cmd->offset > SIZE_MAX ||
	    !IS_ALIGNED(cmd->offset, sizeof(u64)))
		return -EINVAL;

	ret = camss_camx_read(mem, cmd->packet_handle, cmd->offset,
			      sizeof(pkt), sizeof(pkt), &pkt);
	if (ret)
		return ret;
	if (pkt.flags || pkt.num_patches > CAMX_IFE_MAX_PATCHES ||
	    !pkt.num_cmd_buf || pkt.num_cmd_buf > ARRAY_SIZE(buffers) ||
	    pkt.num_io_configs > hweight_long(ife->paths) + ife->num_aux)
		return -EOPNOTSUPP;
	config->num_outputs = pkt.num_io_configs;
	switch (pkt.op_code & CAMX_IFE_PACKET_OP_MASK) {
	case CAMX_IFE_PACKET_INIT:
		if (ife->state == CAMX_IFE_STREAMING)
			return -EBUSY;
		if (ife->state == CAMX_IFE_CONFIGURED) {
			/* The second INIT supplies the first frame and its fences. */
			if (ife->init_frame || !pkt.num_io_configs)
				return -EINVAL;
			config->hfr = ife->hfr;
			config->ubwc = ife->ubwc;
			config->votes = ife->votes;
		}
		config->type = CAMX_IFE_INIT;
		break;
	case CAMX_IFE_PACKET_UPDATE:
		if (!pkt.request_id || pkt.request_id > S64_MAX || !pkt.num_io_configs)
			return -EINVAL;
		config->type = CAMX_IFE_UPDATE;
		config->hfr = ife->hfr;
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
		io_size = pkt.num_io_configs * sizeof(io);
		if (pkt.io_configs_offset < sections_end ||
		    pkt.io_configs_offset > U32_MAX - io_size)
			return -EINVAL;
		sections_end = (size_t)pkt.io_configs_offset + io_size;
	}
	if (pkt.num_patches) {
		if (pkt.patch_offset < sections_end)
			return -EINVAL;
		patches = kvcalloc(pkt.num_patches, sizeof(*patches), GFP_KERNEL_ACCOUNT);
		if (!patches)
			return -ENOMEM;
		ret = camss_camx_read_packet_section(mem, cmd, &pkt, pkt.patch_offset,
					    pkt.num_patches * sizeof(patches[0]), patches);
		if (ret)
			return ret;
	}
	ret = camx_ife_collect_commands(&pkt, buffers, !!ife->peer, &cmds);
	if (ret) {
		pr_warn_ratelimited("camss: IFE commands rejected: %d\n", ret);
		return ret;
	}
	if (cmds.generic) {
		ret = camx_ife_parse_generic(mem, cmds.generic, ife, config);
		if (ret) {
			pr_warn_ratelimited("camss: IFE generic blob rejected: %d (fmt=%u %ux%u)\n",
					    ret, ife->out.format, ife->out.width, ife->out.height);
			return ret;
		}
	}
	if (config->type == CAMX_IFE_INIT || config->ubwc.format)
		ubwc = &config->ubwc;
	if (camss_camx_ubwc_format(ife->out.format) != ubwc->format) {
		pr_warn_ratelimited("camss: IFE UBWC format mismatch: out=%u parsed=%u\n",
				    ife->out.format, ubwc->format);
		return -EINVAL;
	}
	for (i = 0; i < pkt.num_io_configs; i++) {
		u32 offset = pkt.io_configs_offset + i * sizeof(io);

		ret = camss_camx_read_packet_section(mem, cmd, &pkt, offset, sizeof(io), &io);
		if (ret)
			return ret;
		ret = camx_ife_parse_io(&io, ife, ubwc, config);
		if (ret) {
			pr_warn_ratelimited("camss: IFE output %#x format %u rejected: %d\n",
					    io.resource_type, io.format, ret);
			if (!io_error)
				io_error = ret;
		}
	}
	if (io_error)
		return io_error;

	if (cmds.dual) {
		ret = camss_camx_parse_ife_stripes(mem, cmds.dual, ife, config);
		if (ret) {
			pr_warn_ratelimited("camss: IFE stripes rejected: %d\n", ret);
			return ret;
		}
	}
	ret = camss_camx_parse_ife_iq(mem, cmds.common, cmds.left, cmds.right, ife,
				      patches, pkt.num_patches, config);
	if (ret) {
		pr_warn_ratelimited("camss: IFE IQ rejected: %d\n", ret);
		kfree(config->stripes);
		config->stripes = NULL;
	}

	return ret;
}
