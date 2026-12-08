// SPDX-License-Identifier: GPL-2.0-only

#include <linux/overflow.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include "../cam-req-mgr-mem.h"
#include "camss-camx-priv.h"
#include "camss-vfe-17x.h"

#define CAMX_IFE_MAX_IQ_BYTES		SZ_16K
#define CAMX_IFE_CMD_DIRECT		5
#define CAMX_IFE_META_COMMON		3
#define CAMX_CDM_DMI			1
#define CAMX_CDM_REG_CONT		3
#define CAMX_CDM_DMI_32			0x0a
#define CAMX_CDM_DMI_64			0x0b
#define CAMX_CDM_INLINE_DMI_32		0x4c
#define CAMX_CDM_INLINE_DMI_64		0x4d
#define CAMX_DMI_CONFIG			0xc24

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
	case 0x4b0 ... 0x55c: /* Pedestal and linearization. */
	case 0x560 ... 0x5c0: /* Demux and HDR. */
	case 0x5c4 ... 0x5e0: /* Bad pixel and column correction. */
	case 0x5e8:
	case 0x5f4 ... 0x648: /* Adaptive bilateral filtering. */
	case 0x6b0 ... 0x6e4: /* Black level and lens shading. */
	case 0x6f8 ... 0x708: /* Demosaic and white balance. */
	case 0x71c ... 0x720: /* Demosaic classifier. */
	case 0x760 ... 0x798: /* Color correction, tone mapping and gamma. */
	case 0x9ac ... 0xa00: /* Full luma and chroma scaler. */
	case 0xa3c ... 0xa90: /* Face-detection luma and chroma scaler. */
	case 0xaac ... 0xc1c: /* Image statistics. */
	case 0xc84:
	case 0xc8c ... 0xc90: /* Additional HDR controls. */
	case 0xc9c ... 0xca8: /* Autofocus statistics. */
	case 0xcb4 ... 0xcdc: /* Phase-detection pixel correction. */
	case 0xd60 ... 0xd7c: /* DS4 and DS16 downsampling. */
	case 0xd84 ... 0xd94: /* DS4 luma crop, round and clamp. */
	case 0xda4 ... 0xdb4: /* DS4 chroma crop, round and clamp. */
	case 0xdc4 ... 0xdd4: /* DS16 luma crop, round and clamp. */
	case 0xde4 ... 0xdf4: /* DS16 chroma crop, round and clamp. */
	case 0xe0c ... 0xe14: /* Full luma crop, round and clamp. */
	case 0xe2c ... 0xe34: /* Full chroma crop, round and clamp. */
	case 0xe4c ... 0xe54: /* Face-detection luma crop, round and clamp. */
	case 0xe6c ... 0xe74: /* Face-detection chroma crop, round and clamp. */
	case 0xf30 ... 0xf5c: /* Color space transform. */
	case 0xfb0: /* Display module enable. */
	case 0xfb4: /* Dual phase-detection path configuration. */
	case 0xfc0 ... 0xfd0: /* CAMIF lite, unused by the full-size RAW tap. */
	case 0xfe0 ... 0x1028: /* Dual phase-detection tuning. */
	case 0x1040 ... 0x1094: /* Display luma and chroma scaler. */
	case 0x10a4 ... 0x10c0: /* Display DS4 and DS16 downsampling. */
	case 0x10c4 ... 0x10d4: /* Display DS4 luma crop, round and clamp. */
	case 0x10e0 ... 0x10f0: /* Display DS4 chroma crop, round and clamp. */
	case 0x10fc ... 0x110c: /* Display DS16 luma crop, round and clamp. */
	case 0x1118 ... 0x1128: /* Display DS16 chroma crop, round and clamp. */
	case 0x1134 ... 0x113c: /* Display full luma crop, round and clamp. */
	case 0x1148 ... 0x1150: /* Display full chroma crop, round and clamp. */
		/* The CAMIF tap bypasses these image-processing stages. */
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

/* Match only the Titan 175 lookup tables downstream of the CAMIF tap. */
static bool camx_ife_bypasses_dmi(u32 select, u32 bytes)
{
	switch (select) {
	case 0x01 ... 0x08: /* Pedestal. */
		return bytes == 130 * sizeof(u32);
	case 0x09 ... 0x0a: /* Linearization. */
		return bytes == 36 * sizeof(u64);
	case 0x0b: /* Phase-detection pixels. */
	case 0x0c ... 0x0d: /* Adaptive bilateral filtering. */
	case 0x1a ... 0x1f: /* RGB gamma. */
		return bytes == 64 * sizeof(u32);
	case 0x0e ... 0x15: /* Lens shading. */
	case 0x44 ... 0x45: /* Dual phase-detection gain map. */
		return bytes == 221 * sizeof(u32);
	case 0x18 ... 0x19: /* Global tone map. */
		return bytes == 64 * sizeof(u64);
	case 0x40 ... 0x41: /* Autofocus statistics regions and terminators. */
		return IS_ALIGNED(bytes, sizeof(u64)) && bytes <= 182 * sizeof(u64);
	case 0x42 ... 0x43: /* Autofocus statistics gamma. */
		return bytes == 32 * sizeof(u32);
	default:
		return false;
	}
}

static int camx_ife_validate_patch(struct cam_crm_memory *mem,
				   const struct camx_packet_patch *patch, u32 bytes)
{
	struct cam_crm_buffer *buffer;
	bool valid;

	if (!IS_ALIGNED(patch->src_offset, sizeof(u32)))
		return -EINVAL;
	buffer = cam_crm_mem_get(mem, patch->src_handle);
	if (!buffer)
		return -ENOENT;
	valid = cam_crm_mem_in_range(buffer, patch->src_offset, bytes);
	cam_crm_mem_put(buffer);

	return valid ? 0 : -EINVAL;
}

int camss_camx_parse_ife_iq(struct cam_crm_memory *mem, const struct camx_cmd_buf *desc,
			    const struct v4l2_pix_format_mplane *pix,
			    const struct camx_packet_patch *patches, unsigned int num_patches,
			    bool *flush_halt)
{
	struct camx_ife_camif camif = {
		.crop_width = pix->width - 1,
		.crop_height = pix->height - 1,
	};
	unsigned int words = desc->length / sizeof(u32);
	size_t length = max_t(size_t, desc->length, sizeof(u32));
	unsigned int idx = 0, next_patch = 0;

	u32 *data __free(kvfree) = NULL;
	int ret;

	if (desc->type != CAMX_IFE_CMD_DIRECT || desc->metadata != CAMX_IFE_META_COMMON)
		return -EOPNOTSUPP;
	if (length > desc->size || length > CAMX_IFE_MAX_IQ_BYTES ||
	    !IS_ALIGNED(desc->offset | desc->length, sizeof(u32)))
		return -EINVAL;
	data = kvmalloc(length, GFP_KERNEL_ACCOUNT);
	if (!data)
		return -ENOMEM;
	ret = camss_camx_read(mem, desc->handle, desc->offset, desc->size, length, data);
	if (ret)
		return ret;

	while (idx < words) {
		u32 header = data[idx++];
		u32 opcode = header >> 24;
		u32 count = header & U16_MAX;
		u32 offset, select;
		bool inline_dmi;

		if (opcode == CAMX_CDM_REG_CONT) {
			u32 reg;
			unsigned int i;

			if (idx == words || !count || count > words - idx - 1)
				return -EINVAL;
			reg = data[idx++];
			if (header & GENMASK(23, 16) || reg > GENMASK(23, 0) ||
			    !IS_ALIGNED(reg, sizeof(u32)))
				return -EINVAL;
			for (i = 0; i < count; i++) {
				ret = camx_ife_raw_register(&camif, reg + i * sizeof(u32),
							    data[idx++]);
				if (ret)
					return ret;
			}
			continue;
		}

		inline_dmi = opcode == CAMX_CDM_INLINE_DMI_32 || opcode == CAMX_CDM_INLINE_DMI_64;
		if (!inline_dmi && opcode != CAMX_CDM_DMI && opcode != CAMX_CDM_DMI_32 &&
		    opcode != CAMX_CDM_DMI_64)
			return -EOPNOTSUPP;
		if (words - idx < 2 ||
		    check_add_overflow(desc->offset, (u32)(idx * sizeof(u32)), &offset))
			return -EINVAL;
		select = data[idx + 1];
		idx += 2;
		count++;
		if ((select & GENMASK(23, 0)) != CAMX_DMI_CONFIG ||
		    !camx_ife_bypasses_dmi(select >> 24, count))
			return -EOPNOTSUPP;
		if (next_patch < num_patches && patches[next_patch].dst_handle == desc->handle &&
		    patches[next_patch].dst_offset == offset) {
			ret = camx_ife_validate_patch(mem, &patches[next_patch++], count);
			if (ret)
				return ret;
		} else if (!inline_dmi) {
			return -EINVAL;
		}
		if (inline_dmi) {
			if (count / sizeof(u32) > words - idx)
				return -EINVAL;
			idx += count / sizeof(u32);
		}
	}

	if (next_patch != num_patches)
		return -EINVAL;
	if (camif.crop_width != pix->width - 1 || camif.crop_height != pix->height - 1)
		return -EOPNOTSUPP;
	*flush_halt = camif.flush_halt;

	return 0;
}
