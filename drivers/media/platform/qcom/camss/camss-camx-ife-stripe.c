// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitfield.h>
#include <linux/overflow.h>
#include <linux/slab.h>

#include "camss-camx-priv.h"

#define CAMX_IFE_DUAL_PORTS		24
#define CAMX_UBWC_STRIPE_FIRST		GENMASK(22, 16)
#define CAMX_UBWC_STRIPE_LAST		GENMASK(29, 23)

static int camx_ife_load_stripe(struct vfe_175_stripe *stripe,
			       const struct cam_isp_dual_stripe_config *entry, u32 port)
{
	if (entry->width > U16_MAX && port < CAM_ISP_IFE_OUT_RES_STATS_HDR_BE)
		return -ERANGE;
	if (!entry->width && !entry->tileconfig &&
	    (entry->port_id == port || (!entry->port_id && !entry->offset)))
		return 0;
	if (entry->port_id != port || !entry->width)
		return -EINVAL;
	*stripe = (struct vfe_175_stripe) {
		.width = entry->width,
		.offset = entry->offset,
		.tile = entry->tileconfig,
	};

	return 0;
}

static int camx_ife_check_ubwc_stripes(const struct cam_isp_out_port_info *port,
				     const struct camx_ife_buffer_plane *plane,
				     const struct vfe_175_stripe *left,
				     const struct vfe_175_stripe *right)
{
	enum vfe_175_ubwc_format format = camss_camx_ubwc_format(port->format);
	u32 tile_pixels, tile_bytes, right_start, right_end, split, end;
	u32 left_trim, first_trim, last_trim, width;
	bool tp10 = format == VFE_175_UBWC_TP10;

	tile_pixels = tp10 ? 48 : format == VFE_175_UBWC_NV12_4R ? 64 : 32;
	tile_bytes = tp10 ? 64 : tile_pixels;
	left_trim = FIELD_GET(CAMX_UBWC_STRIPE_LAST, left->tile);
	first_trim = FIELD_GET(CAMX_UBWC_STRIPE_FIRST, right->tile);
	last_trim = FIELD_GET(CAMX_UBWC_STRIPE_LAST, right->tile);
	if (left->offset || !left->width || !right->width || right->offset >= port->width ||
	    right->offset % tile_pixels || left->width % tile_bytes || right->width % tile_bytes ||
	    left->tile & ~CAMX_UBWC_STRIPE_LAST ||
	    right->tile & ~(CAMX_UBWC_STRIPE_FIRST | CAMX_UBWC_STRIPE_LAST) ||
	    left_trim >= tile_bytes || first_trim > tile_bytes || last_trim >= tile_bytes)
		return -EINVAL;
	right_start = right->offset / tile_pixels * tile_bytes;
	right_end = right_start + right->width;
	if (left->width > plane->stride || right_end > plane->stride)
		return -ERANGE;
	split = left->width - left_trim;
	end = right_end - last_trim;
	width = tp10 ? DIV_ROUND_UP(port->width, 3) * 4 : port->width;
	/* An aligned right stripe also encodes a full first tile in CamX. */
	if (first_trim == tile_bytes && right_start == split)
		first_trim = 0;
	if (right_start + first_trim != split || split >= end || end < width ||
	    end - width > (tp10 ? 4 : 0))
		return -EINVAL;

	return 0;
}

static int camx_ife_check_linear_stripes(const struct cam_isp_out_port_info *port,
				       const struct camx_ife_buffer_plane *plane,
				       const struct vfe_175_stripe *left,
				       const struct vfe_175_stripe *right)
{
	const struct camx_ife_stats_port *stats = camss_camx_ife_stats_port(port->res_type);
	u32 limit = stats ? plane->length : plane->stride;
	u32 left_end, right_end;

	if ((!left->width && !right->width) || left->tile || right->tile ||
	    check_add_overflow(left->offset, left->width, &left_end) ||
	    check_add_overflow(right->offset, right->width, &right_end) ||
	    left_end > limit || right_end > limit)
		return -ERANGE;
	if (stats) {
		u32 half = stats->bytes / 2;
		u32 offset = port->res_type == CAM_ISP_IFE_OUT_RES_STATS_RS ? left->width : half;

		if (left->offset || left->width > half || right->width > half ||
		    (right->width && right->offset != offset))
			return -ERANGE;
	} else if (left->width && right->width && left_end > right->offset) {
		if (port->format != CAM_FORMAT_PD10 || right->offset <= left->offset ||
		    left->width != ALIGN(right->offset - left->offset, 16))
			return -EINVAL;
	}

	return 0;
}

int camss_camx_parse_ife_stripes(struct cam_crm_memory *mem, const struct camx_cmd_buf *desc,
				const struct camss_camx_ife *ife, struct camx_ife_config *config)
{
	struct cam_isp_dual_config *dual __free(kvfree) = NULL;
	struct camx_ife_stripes *stripes __free(kfree) = NULL;
	const struct camx_ife_split_input *split = &ife->split;
	unsigned int i, first = 0;
	bool has_pixel = false;
	int ret;

	for (i = 0; i <= ife->num_aux; i++)
		has_pixel |= !!config->outputs[i].num_planes;
	if (!desc->length)
		return has_pixel ? -EINVAL : 0;
	if (desc->length < sizeof(*dual) || desc->length > desc->size ||
	    desc->length > struct_size(dual, stripes, 2 * CAMX_IO_MAX_PLANES * CAMX_IFE_DUAL_PORTS) ||
	    !IS_ALIGNED(desc->offset, sizeof(u32)))
		return -EINVAL;
	dual = kvmalloc(desc->length, GFP_KERNEL_ACCOUNT);
	if (!dual)
		return -ENOMEM;
	ret = camss_camx_read(mem, desc->handle, desc->offset, desc->size, desc->length, dual);
	if (ret)
		return ret;
	if (!dual->num_ports || dual->num_ports > CAMX_IFE_DUAL_PORTS ||
	    desc->length != struct_size(dual, stripes, 2 * CAMX_IO_MAX_PLANES * dual->num_ports) ||
	    dual->reserved || dual->split_reserved)
		return -EINVAL;
	if (dual->split_point || dual->left_padding || dual->right_padding) {
		u32 start, end;

		if (!dual->split_point ||
		    check_sub_overflow(dual->split_point, dual->left_padding, &start) ||
		    check_add_overflow(dual->split_point, dual->right_padding, &end) ||
		    start != split->right_start || end != split->left_end + 1)
			return -EINVAL;
	}
	if (!has_pixel)
		return 0;
	stripes = kzalloc_obj(*stripes, GFP_KERNEL_ACCOUNT);
	if (!stripes)
		return -ENOMEM;
	for (i = 0; i <= ife->num_aux; i++) {
		const struct cam_isp_out_port_info *port = i ? &ife->aux[i - 1] : &ife->out;
		const struct camx_ife_stats_port *stats = camss_camx_ife_stats_port(port->res_type);
		const struct camx_ife_output *out = &config->outputs[i];
		unsigned int planes = !i || (port->res_type == CAM_ISP_IFE_OUT_RES_FD &&
					     port->format != CAM_FORMAT_Y_ONLY) ? 2 : 1;
		u32 index = port->res_type - CAM_ISP_IFE_OUT_RES_FULL;
		bool ubwc = !i && camss_camx_ubwc_format(port->format);
		unsigned int n;

		if (out->num_planes && (index >= dual->num_ports || out->num_planes != planes))
			return -EINVAL;
		for (n = 0; n < out->num_planes; n++) {
			const struct cam_isp_dual_stripe_config *entry =
				&dual->stripes[index * CAMX_IO_MAX_PLANES + n];
			struct vfe_175_stripe *left = &stripes->path[0][first + n];
			struct vfe_175_stripe *right = &stripes->path[1][first + n];

			ret = camx_ife_load_stripe(left, entry, port->res_type);
			if (ret)
				return ret;
			entry += dual->num_ports * CAMX_IO_MAX_PLANES;
			ret = camx_ife_load_stripe(right, entry, port->res_type);
			if (ret)
				return ret;
			ret = ubwc ? camx_ife_check_ubwc_stripes(port, &out->planes[n], left, right) :
				     camx_ife_check_linear_stripes(port, &out->planes[n], left, right);
			if (ret)
				return ret;
			if (stats) {
				if (left->width)
					stripes->stats_mask[0] |= stats->enable;
				if (right->width)
					stripes->stats_mask[1] |= stats->enable;
			}
		}
		first += planes;
	}
	config->stripes = no_free_ptr(stripes);

	return 0;
}
