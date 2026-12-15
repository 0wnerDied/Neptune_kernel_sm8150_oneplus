// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitmap.h>
#include <linux/io.h>
#include <linux/overflow.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/ratelimit.h>

#include "../cam-req-mgr-mem.h"
#include "camss-camx-priv.h"
#include "camss-vfe-17x.h"

#define CAMX_IFE_MAX_IQ_BYTES		SZ_16K
#define CAMX_IFE_MAX_IQ_OPS		512
#define CAMX_IFE_CMD_DIRECT		5
#define CAMX_CDM_DMI			1
#define CAMX_CDM_REG_CONT		3
#define CAMX_CDM_REG_RANDOM		4
#define CAMX_CDM_DMI_32			0x0a
#define CAMX_CDM_DMI_64			0x0b
#define CAMX_CDM_INLINE_DMI_32		0x4c
#define CAMX_CDM_INLINE_DMI_64		0x4d
#define CAMX_CDM_SWD_DMI_32		0x70
#define CAMX_CDM_SWD_DMI_64		0x71
#define CAMX_BF_CFG			0xae4
#define CAMX_BF_ACTIVE_START		0xca4
#define CAMX_BF_ACTIVE_END		0xca8
#define CAMX_DMI_CONFIG			0xc24
#define CAMX_DMI_AUTO_INC		BIT(8)
#define CAMX_DMI_ADDR			0xc28
#define CAMX_DMI_DATA_HI			0xc2c
#define CAMX_DMI_DATA_LO			0xc30
#define CAMX_LENS_EN			0x040
#define CAMX_LENS_DEMOSAIC_EN		BIT(10)
#define CAMX_LENS_MODULES		(GENMASK(8, 0) | GENMASK(11, 10) | BIT(14))
#define CAMX_COLOR_EN			0x048
#define CAMX_COLOR_MODULES		GENMASK(3, 1)
#define CAMX_ZOOM_CST_EN		BIT(0)
#define CAMX_ZOOM_FD			GENMASK(2, 1)
#define CAMX_ZOOM_FULL			GENMASK(4, 3)
#define CAMX_ZOOM_DS4			(GENMASK(8, 7) | BIT(10) | BIT(12) | BIT(14))
#define CAMX_ZOOM_DS16			(GENMASK(6, 5) | BIT(11) | BIT(13) | BIT(15))
#define CAMX_ZOOM_R2PD4_EN		BIT(14)
#define CAMX_ZOOM_R2PD16_EN		BIT(15)
#define CAMX_IFE_175_INIT		0xfac
#define CAMX_DISPLAY_EN			0xfb0
#define CAMX_HDR_BE_COUNT		0xabc
#define CAMX_TINTLESS_COUNT		0xbb0
#define CAMX_AWB_COUNT			0xbcc
#define CAMX_CS_COUNT			0xbfc
#define CAMX_STATS_H_COUNT		GENMASK(7, 0)
#define CAMX_STATS_V_COUNT		GENMASK(22, 16)

struct camx_ife_iq_op {
	u16 reg;
	u16 count;
	u16 offset;
	u8 dmi_select;
	u8 dmi_words;
};

struct camx_ife_iq {
	struct camss_camx_ife *pool_owner;
	u8 pool_slot;
	u32 lens_modules;
	u32 zoom_modules;
	u32 scale_modules;
	u32 stats_modules;
	bool stats_programmed;
	u32 count;
	u32 words;
	struct camx_ife_iq_op ops[CAMX_IFE_MAX_IQ_OPS];
	u32 data[CAMX_IFE_MAX_IQ_BYTES / sizeof(u32)];
};

static struct camx_ife_iq *camx_ife_iq_alloc(struct camss_camx_ife *ife)
{
	struct camx_ife_iq *iq = NULL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ife->iq_pool); i++) {
		if (!test_and_set_bit(i, &ife->iq_pool_in_use)) {
			iq = ife->iq_pool[i];
			if (!iq) {
				iq = kvmalloc(sizeof(*iq), GFP_KERNEL_ACCOUNT);
				if (!iq) {
					clear_bit_unlock(i, &ife->iq_pool_in_use);
					return NULL;
				}
				iq->pool_owner = ife;
				iq->pool_slot = i;
				ife->iq_pool[i] = iq;
			}
			break;
		}
	}

	if (!iq) {
		iq = kvmalloc(sizeof(*iq), GFP_KERNEL_ACCOUNT);
		if (!iq)
			return NULL;
		iq->pool_owner = NULL;
	}

	iq->lens_modules = 0;
	iq->zoom_modules = 0;
	iq->scale_modules = 0;
	iq->stats_modules = 0;
	iq->stats_programmed = false;
	iq->count = 0;
	iq->words = 0;
	return iq;
}

static struct camx_ife_iq *camx_ife_iq_dup(struct camss_camx_ife *ife,
					   const struct camx_ife_iq *src)
{
	struct camx_ife_iq *dst = camx_ife_iq_alloc(ife);

	if (!dst)
		return NULL;

	dst->lens_modules = src->lens_modules;
	dst->zoom_modules = src->zoom_modules;
	dst->scale_modules = src->scale_modules;
	dst->stats_modules = src->stats_modules;
	dst->stats_programmed = src->stats_programmed;
	dst->count = src->count;
	dst->words = src->words;
	memcpy(dst->ops, src->ops, src->count * sizeof(src->ops[0]));
	memcpy(dst->data, src->data, src->words * sizeof(src->data[0]));
	return dst;
}

void camss_camx_free_ife_iq(struct camx_ife_iq *iq)
{
	if (!iq)
		return;
	if (iq->pool_owner) {
		clear_bit_unlock(iq->pool_slot, &iq->pool_owner->iq_pool_in_use);
		return;
	}
	kvfree(iq);
}

void camss_camx_release_ife_iq_pool(struct camss_camx_ife *ife)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ife->iq_pool); i++) {
		kvfree(ife->iq_pool[i]);
		ife->iq_pool[i] = NULL;
	}
	ife->iq_pool_in_use = 0;
}

DEFINE_FREE(camx_ife_iq, struct camx_ife_iq *, camss_camx_free_ife_iq(_T))

struct camx_ife_camif {
	u32 crop_width;
	u32 crop_height;
	bool flush_halt;
};

static int camx_ife_check_reg(struct camx_ife_camif *camif, bool processed, u32 reg, u32 value)
{
	const u32 camif_cfg = VFE_CAMIF_CFG_RAW_CROP_EN | VFE_CAMIF_CFG_VFE_OUTPUT_EN |
			      VFE_CAMIF_CFG_BUS_OUTPUT_EN;

	switch (reg) {
	case VFE_CGC_OVERRIDE_LENS:
	case VFE_CGC_OVERRIDE_STATS:
	case VFE_CGC_OVERRIDE_COLOR:
	case VFE_CGC_OVERRIDE_ZOOM:
	case VFE_CGC_OVERRIDE_BUS:
		return processed && (!value || value == U32_MAX) ? 0 : -EOPNOTSUPP;
	case CAMX_IFE_175_INIT:
		/* GM1910 sends this single bit after the five clock overrides. */
		return processed && value == BIT(0) ? 0 : -EOPNOTSUPP;
	case VFE_CAMIF_CMD:
		return value == VFE_CAMIF_CLEAR_STATUS ? 0 : -EOPNOTSUPP;
	case VFE_CAMIF_CFG:
		if (processed)
			value &= ~VFE_CAMIF_CFG_BUS_SUBSAMPLE_EN;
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
		return processed || (value & VFE_ZOOM_PIXEL_RAW_DUMP_EN) ? 0 : -EOPNOTSUPP;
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
	case 0xd98: /* DS4, DS16 and full 10-bit clamps. */
	case 0xdb8:
	case 0xdd8:
	case 0xdf8:
	case 0xe18:
	case 0xe38:
		return value == GENMASK(29, 20) ? 0 : -EOPNOTSUPP;
	case 0xe58: /* Face-detection 8-bit clamps. */
	case 0xe78:
		return value == GENMASK(27, 20) ? 0 : -EOPNOTSUPP;
	case 0xd9c: /* 10-bit luma and chroma rounding. */
	case 0xdbc:
	case 0xddc:
	case 0xdfc:
	case 0xe1c:
	case 0xe3c:
		return value == (reg & BIT(5) ? 0x7 : 0x6) ? 0 : -EOPNOTSUPP;
	case 0xe5c: /* 8-bit luma and chroma rounding. */
	case 0xe7c:
		return value == (reg & BIT(5) ? 0x17 : 0x16) ? 0 : -EOPNOTSUPP;
	case CAMX_LENS_EN:
	case VFE_MODULE_STATS_EN:
	case CAMX_COLOR_EN:
	case 0x4b0 ... 0x55c: /* Pedestal and linearization. */
	case 0x560 ... 0x5c0: /* Demux and HDR. */
	case 0x5c4 ... 0x5e0: /* Bad pixel and column correction. */
	case 0x5e8:
	case 0x5f4 ... 0x648: /* Adaptive bilateral filtering. */
	case 0x6b0 ... 0x6e4: /* Black level and lens shading. */
	case 0x6f8 ... 0x708: /* Demosaic and white balance. */
	case 0x71c ... 0x720: /* Demosaic classifier. */
	case 0x760 ... 0x798: /* Color correction, tone mapping and gamma. */
	case 0x9ac ... 0xa00: /* Face-detection luma and chroma scaler. */
	case 0xa3c ... 0xa90: /* Full luma and chroma scaler. */
	case 0xaac ... 0xc1c: /* Image statistics. */
	case 0xc84:
	case 0xc8c ... 0xc90: /* Additional HDR controls. */
	case 0xc98 ... 0xcb0: /* Bayer-grid and focus statistics. */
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
	case CAMX_DISPLAY_EN:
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

static u32 camx_ife_stats_register(u32 reg)
{
	switch (reg) {
	case 0xaac ... 0xab4:
		return GENMASK(8, 0);
	case 0xab8 ... 0xad0:
	case 0xc0c:
	case 0xc98:
		return BIT(0);
	case 0xad4 ... 0xad8:
		return BIT(1);
	case 0xae4 ... 0xba8:
	case 0xc9c ... 0xca8:
		return BIT(2);
	case 0xbc8 ... 0xbe0:
	case 0xc14:
	case 0xcb0:
		return BIT(3);
	case 0xbe4 ... 0xbe8:
		return BIT(4);
	case 0xbec ... 0xbf4:
		return BIT(5);
	case 0xbf8 ... 0xc00:
		return BIT(6);
	case 0xc04 ... 0xc08:
		return BIT(7);
	case 0xbac ... 0xbc4:
	case 0xc10:
	case 0xcac:
		return BIT(8);
	default:
		return 0;
	}
}

static bool camx_ife_stats_count_valid(u32 reg, u32 value)
{
	u32 horizontal = FIELD_GET(CAMX_STATS_H_COUNT, value) + 1;
	u32 vertical = FIELD_GET(CAMX_STATS_V_COUNT, value) + 1;

	switch (reg) {
	case CAMX_HDR_BE_COUNT:
	case CAMX_TINTLESS_COUNT:
		return horizontal <= 64 && vertical <= 48;
	case CAMX_AWB_COUNT:
		return horizontal <= 160 && vertical <= 90;
	case CAMX_CS_COUNT:
		return FIELD_GET(GENMASK(10, 0), value) < 1560;
	default:
		return true;
	}
}

static int camx_ife_iq_add_register(struct camx_ife_iq *iq, const struct camss_camx_ife *ife,
				    u32 reg, u32 value)
{
	struct camx_ife_iq_op *op;
	bool display = ife->out.res_type == CAM_ISP_IFE_OUT_RES_FULL_DISP;
	u32 scale_mask = CAMX_ZOOM_FULL;
	u32 zoom_mask = CAMX_ZOOM_CST_EN;

	if (ife->downscale_mask)
		scale_mask |= CAMX_ZOOM_DS4;
	if (ife->downscale_mask & BIT(1))
		scale_mask |= CAMX_ZOOM_DS16;
	if (ife->face_detection)
		zoom_mask |= CAMX_ZOOM_FD;

	switch (reg) {
	case VFE_CGC_OVERRIDE_LENS:
	case VFE_CGC_OVERRIDE_STATS:
	case VFE_CGC_OVERRIDE_COLOR:
	case VFE_CGC_OVERRIDE_ZOOM:
	case VFE_CGC_OVERRIDE_BUS:
	case CAMX_IFE_175_INIT:
		break;
	case CAMX_LENS_EN:
		value &= CAMX_LENS_MODULES;
		iq->lens_modules = value;
		break;
	case CAMX_COLOR_EN:
		value &= CAMX_COLOR_MODULES;
		break;
	case VFE_MODULE_STATS_EN:
		value &= ife->stats_mask;
		iq->stats_modules = value;
		iq->stats_programmed = true;
		/* VFE selects the active statistics modules with the buffer's writers. */
		return 0;
	case VFE_MODULE_ZOOM_EN:
		value &= display ? zoom_mask : zoom_mask | scale_mask;
		iq->zoom_modules = value;
		if (!display)
			iq->scale_modules = value;
		break;
	case CAMX_DISPLAY_EN:
		value = display ? value & scale_mask : 0;
		if (display)
			iq->scale_modules = value;
		break;
	case 0x4b0 ... 0x648: /* Qualified lens and defect correction ranges. */
	case 0x6b0 ... 0x720: /* Black level, lens shading, demosaic and white balance. */
	case 0x760 ... 0x798: /* Color correction, tone mapping and gamma. */
	case 0xc84 ... 0xc90: /* Additional HDR controls. */
	case 0xcb4 ... 0xcdc: /* Phase-detection pixel correction. */
	case 0xf30 ... 0xf5c: /* Color space transform. */
		break;
	case 0xa3c ... 0xa90: /* Video scaler. */
	case 0xe0c ... 0xe1c: /* Full luma crop, round and clamp. */
	case 0xe2c ... 0xe3c: /* Full chroma crop, round and clamp. */
		if (display)
			return 0;
		break;
	case 0xd60 ... 0xdfc: /* Video downsampling, crop, round and clamp. */
		if (display || !ife->downscale_mask)
			return 0;
		break;
	case 0x9ac ... 0xa00: /* Face-detection scaler. */
	case 0xe4c ... 0xe5c: /* Face-detection luma crop, round and clamp. */
	case 0xe6c ... 0xe7c: /* Face-detection chroma crop, round and clamp. */
		if (!ife->face_detection)
			return 0;
		break;
	case 0x1040 ... 0x1094: /* Display scaler. */
	case 0x1134 ... 0x113c: /* Display full luma crop, round and clamp. */
	case 0x1148 ... 0x1150: /* Display full chroma crop, round and clamp. */
		if (!display)
			return 0;
		break;
	case 0x10a4 ... 0x1128: /* Display downsampling and crop. */
		if (!display || !ife->downscale_mask)
			return 0;
		break;
	default:
		if (!(camx_ife_stats_register(reg) & ife->stats_mask))
			return 0;
		if (!camx_ife_stats_count_valid(reg, value))
			return -ERANGE;
		break;
	}

	if (iq->count == ARRAY_SIZE(iq->ops) || iq->words == ARRAY_SIZE(iq->data))
		return -E2BIG;
	op = &iq->ops[iq->count++];
	*op = (struct camx_ife_iq_op) {
		.reg = reg,
		.offset = iq->words,
		.count = 1,
	};
	iq->data[iq->words++] = value;

	return 0;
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

DEFINE_FREE(camx_ife_source, struct cam_crm_buffer *, cam_crm_mem_put(_T))

static int camx_ife_iq_add_dmi(struct camx_ife_iq *iq, u32 select, u32 bytes,
			       const u32 *inline_data, const struct cam_crm_buffer *source,
			       u32 offset, u16 stats_mask)
{
	struct camx_ife_iq_op *op;
	u32 words = bytes / sizeof(u32);
	int ret;

	if (select == 0x0b || select >= 0x44 || (select >= 0x40 && !(stats_mask & BIT(2))))
		return 0;
	if (iq->count == ARRAY_SIZE(iq->ops) || words > ARRAY_SIZE(iq->data) - iq->words)
		return -E2BIG;
	if (inline_data) {
		memcpy(iq->data + iq->words, inline_data, bytes);
	} else {
		ret = cam_crm_mem_read_cdm(source, CAM_CRM_DMA_TOKEN, offset, bytes,
					   iq->data + iq->words);
		if (ret)
			return ret;

		/*
		 * CamX pre-swaps the two halves of each BF region for the
		 * Titan 17x hardware CDM. Restore native u64 layout in
		 * the private copy before issuing register writes.
		 */
		if (select == 0x40 || select == 0x41) {
			u32 *regions = iq->data + iq->words;
			unsigned int i;

			if (words % 2)
				return -EINVAL;
			for (i = 0; i < words; i += 2)
				swap(regions[i], regions[i + 1]);
		}
	}
	op = &iq->ops[iq->count++];
	*op = (struct camx_ife_iq_op) {
		.offset = iq->words,
		.count = words,
		.dmi_select = select,
		.dmi_words = (select == 0x09 || select == 0x0a || select == 0x18 ||
			      select == 0x19 || select == 0x40 || select == 0x41) ? 2 : 1,
	};
	iq->words += words;

	return 0;
}

static int camx_ife_append_iq(struct cam_crm_memory *mem, const struct camx_cmd_buf *desc,
			     const struct camss_camx_ife *ife, struct camx_ife_iq *iq,
			     struct camx_ife_camif *camif, const struct camx_packet_patch *patches,
			     unsigned int num_patches, unsigned long *matched)
{
	bool raw = ife->out.res_type == CAM_ISP_IFE_OUT_RES_RAW_DUMP;
	unsigned int words = desc->length / sizeof(u32);
	u32 *data __free(kvfree) = NULL;
	bool unsupported = false;
	unsigned int idx = 0;
	int ret;

	if (desc->type != CAMX_IFE_CMD_DIRECT)
		return -EOPNOTSUPP;
	if (desc->length > desc->size || desc->length > CAMX_IFE_MAX_IQ_BYTES ||
	    !IS_ALIGNED(desc->offset | desc->length, sizeof(u32)))
		return -EINVAL;
	if (!words)
		return 0;
	data = kvmalloc(desc->length, GFP_KERNEL_ACCOUNT);
	if (!data)
		return -ENOMEM;
	ret = camss_camx_read(mem, desc->handle, desc->offset, desc->size, desc->length, data);
	if (ret)
		return ret;

	while (idx < words) {
		struct cam_crm_buffer *source __free(camx_ife_source) = NULL;
		const struct camx_packet_patch *patch = NULL;
		u32 header = data[idx++];
		u32 opcode = header >> 24;
		u32 count = header & U16_MAX;
		unsigned int i;
		u32 offset, select;
		bool inline_dmi;

		if (opcode == CAMX_CDM_REG_CONT || opcode == CAMX_CDM_REG_RANDOM) {
			bool pairs = opcode == CAMX_CDM_REG_RANDOM;
			u32 reg = 0;

			if (!count || header & GENMASK(23, 16))
				return -EINVAL;
			if (pairs) {
				if (count > (words - idx) / 2)
					return -EINVAL;
			} else {
				if (count >= words - idx)
					return -EINVAL;
				reg = data[idx++];
				if (reg > GENMASK(23, 0) - (count - 1) * sizeof(u32))
					return -EINVAL;
			}
			for (i = 0; i < count; i++) {
				u32 address = pairs ? data[idx++] : reg + i * sizeof(u32);
				u32 value = data[idx++];

				if (address > GENMASK(23, 0) || !IS_ALIGNED(address, sizeof(u32)))
					return -EINVAL;
				ret = camx_ife_check_reg(camif, !raw, address, value);
				if (ret) {
					pr_warn_ratelimited("camss: unsupported IFE register %#x\n",
							    address);
					unsupported = true;
					continue;
				}
				if (iq && !unsupported) {
					ret = camx_ife_iq_add_register(iq, ife,
								       address, value);
					if (ret)
						return ret;
				}
			}
			continue;
		}

		inline_dmi = opcode == CAMX_CDM_INLINE_DMI_32 || opcode == CAMX_CDM_INLINE_DMI_64 ||
			     opcode == CAMX_CDM_SWD_DMI_32 || opcode == CAMX_CDM_SWD_DMI_64;
		if (!inline_dmi && opcode != CAMX_CDM_DMI && opcode != CAMX_CDM_DMI_32 &&
		    opcode != CAMX_CDM_DMI_64) {
			pr_warn_ratelimited("camss: unsupported IFE command %#x at word %u\n",
					    opcode, idx - 1);
			return -EOPNOTSUPP;
		}
		if (words - idx < 2 ||
		    check_add_overflow(desc->offset, (u32)(idx * sizeof(u32)), &offset))
			return -EINVAL;
		select = data[idx + 1];
		idx += 2;
		count++;
		if (inline_dmi && (!IS_ALIGNED(count, sizeof(u32)) ||
				   count / sizeof(u32) > words - idx))
			return -EINVAL;
		if ((select & GENMASK(23, 0)) != CAMX_DMI_CONFIG ||
		    !camx_ife_bypasses_dmi(select >> 24, count)) {
			pr_warn_ratelimited("camss: unsupported IFE DMI bank %u length %u\n",
					    select >> 24, count);
			unsupported = true;
		}
		/* Diagnose the remaining commands without staging a partial list. */
		if (unsupported) {
			if (inline_dmi)
				idx += count / sizeof(u32);
			continue;
		}
		for (i = 0; i < num_patches; i++) {
			if (patches[i].dst_handle != desc->handle || patches[i].dst_offset != offset)
				continue;
			if (patch)
				return -EINVAL;
			patch = &patches[i];
			__set_bit(i, matched);
		}
		if (patch) {
			if (!IS_ALIGNED(patch->src_offset, sizeof(u32)))
				return -EINVAL;
			source = cam_crm_mem_get(mem, patch->src_handle);
			if (!source)
				return -ENOENT;
			if (!cam_crm_mem_in_range(source, patch->src_offset, count))
				return -EINVAL;
		} else if (!inline_dmi) {
			return -EINVAL;
		}
		if (iq) {
			ret = camx_ife_iq_add_dmi(iq, select >> 24, count,
						  inline_dmi ? data + idx : NULL, source,
						  patch ? patch->src_offset : 0, ife->stats_mask);
			if (ret)
				return ret;
		}
		if (inline_dmi)
			idx += count / sizeof(u32);
	}

	return unsupported ? -EOPNOTSUPP : 0;
}

static int camx_ife_check_iq(const struct camss_camx_ife *ife, const struct camx_ife_config *config,
			    const struct camx_ife_iq *iq, unsigned int stripe)
{
	u16 stats = config->stripes ? config->stripes->stats_mask[stripe] : config->stats_mask;

	if (config->type == CAMX_IFE_INIT &&
	    (!(iq->lens_modules & CAMX_LENS_DEMOSAIC_EN) || !(iq->zoom_modules & CAMX_ZOOM_CST_EN)))
		return -EOPNOTSUPP;
	if (!ife->peer && config->type == CAMX_IFE_INIT && iq->stats_modules != ife->stats_mask)
		return -EOPNOTSUPP;
	if (iq->stats_programmed && (iq->stats_modules & stats) != stats)
		return -EOPNOTSUPP;
	if (config->type == CAMX_IFE_INIT && ife->face_detection &&
	    (iq->zoom_modules & CAMX_ZOOM_FD) != CAMX_ZOOM_FD)
		return -EOPNOTSUPP;
	if (config->type == CAMX_IFE_INIT &&
	    (((ife->downscale_mask & BIT(0)) && !(iq->scale_modules & CAMX_ZOOM_R2PD4_EN)) ||
	     ((ife->downscale_mask & BIT(1)) && !(iq->scale_modules & CAMX_ZOOM_R2PD16_EN))))
		return -EOPNOTSUPP;

	return 0;
}

int camss_camx_parse_ife_iq(struct cam_crm_memory *mem, const struct camx_cmd_buf *common,
			   const struct camx_cmd_buf *left, const struct camx_cmd_buf *right,
			   struct camss_camx_ife *ife,
			   const struct camx_packet_patch *patches, unsigned int num_patches,
			   struct camx_ife_config *config)
{
	bool raw = ife->out.res_type == CAM_ISP_IFE_OUT_RES_RAW_DUMP;
	bool processed = !raw && (ife->paths & BIT(VFE_LINE_PIX));
	struct camx_ife_camif camif = {
		.crop_width = ife->out.width - 1,
		.crop_height = ife->out.height - 1,
	};
	DECLARE_BITMAP(matched, CAMX_IFE_MAX_PATCHES) = {};
	struct camx_ife_iq *iq __free(camx_ife_iq) = NULL;
	struct camx_ife_iq *peer __free(camx_ife_iq) = NULL;
	int ret;

	if (processed) {
		iq = camx_ife_iq_alloc(ife);
		if (!iq)
			return -ENOMEM;
	}
	ret = camx_ife_append_iq(mem, common, ife, iq, &camif, patches, num_patches, matched);
	if (ret)
		return ret;
	if (left) {
		struct camx_ife_camif peer_camif = camif;

		if (!iq)
			return -EINVAL;
		peer = camx_ife_iq_dup(ife, iq);
		if (!peer)
			return -ENOMEM;
		ret = camx_ife_append_iq(mem, left, ife, iq, &camif, patches, num_patches, matched);
		if (ret)
			return ret;
		ret = camx_ife_append_iq(mem, right, ife, peer, &peer_camif, patches,
					num_patches, matched);
		if (ret)
			return ret;
		ret = camx_ife_check_iq(ife, config, peer, 1);
		if (ret)
			return ret;
		if (config->type == CAMX_IFE_INIT &&
		    (iq->stats_modules | peer->stats_modules) != ife->stats_mask)
			return -EOPNOTSUPP;
		camif.flush_halt |= peer_camif.flush_halt;
	}
	if (bitmap_weight(matched, num_patches) != num_patches)
		return -EINVAL;
	if (raw && (camif.crop_width != ife->out.width - 1 ||
		    camif.crop_height != ife->out.height - 1))
		return -EOPNOTSUPP;
	if (iq) {
		ret = camx_ife_check_iq(ife, config, iq, 0);
		if (ret)
			return ret;
	}
	config->flush_halt = camif.flush_halt && (raw || processed);
	config->iq = no_free_ptr(iq);
	config->peer_iq = no_free_ptr(peer);

	return 0;
}

static void camx_ife_log_bf_regions(struct vfe_device *vfe, const struct camx_ife_iq_op *op)
{
	static DEFINE_RATELIMIT_STATE(limit, 5 * HZ, 2);
	void __iomem *base = vfe->base;
	u64 region[3] = {};
	unsigned int i;

	if (!__ratelimit(&limit))
		return;

	/* Read back the programmed bank using the VFE bus dump sequence. */
	writel(op->dmi_select | CAMX_DMI_AUTO_INC, base + CAMX_DMI_CONFIG);
	writel(0, base + CAMX_DMI_ADDR);
	for (i = 0; i < ARRAY_SIZE(region) && i < op->count / 2; i++) {
		region[i] = readl(base + CAMX_DMI_DATA_LO);
		region[i] |= (u64)readl(base + CAMX_DMI_DATA_HI) << 32;
	}
	writel(0, base + CAMX_DMI_CONFIG);
	writel(0, base + CAMX_DMI_ADDR);

	dev_info(vfe->camss->dev,
		 "VFE%u BF DMI bank=%u bytes=%zu readback=%016llx/%016llx/%016llx cfg=%#x active=%#x/%#x\n",
		 vfe->id, op->dmi_select, op->count * sizeof(u32),
		 region[0], region[1], region[2], readl(base + CAMX_BF_CFG),
		 readl(base + CAMX_BF_ACTIVE_START), readl(base + CAMX_BF_ACTIVE_END));
}

void camss_camx_apply_ife_iq(struct vfe_line *line, const struct camx_ife_iq *iq)
{
	struct vfe_device *vfe = to_vfe(line);
	unsigned int i;

	if (!iq)
		return;
	for (i = 0; i < iq->count; i++) {
		const struct camx_ife_iq_op *op = &iq->ops[i];
		const u32 *data = iq->data + op->offset;
		bool bf = op->dmi_select == 0x40 || op->dmi_select == 0x41;
		unsigned int j;

		if (!op->dmi_select) {
			writel_relaxed(*data, vfe->base + op->reg);
			continue;
		}
		writel_relaxed(op->dmi_select | CAMX_DMI_AUTO_INC, vfe->base + CAMX_DMI_CONFIG);
		writel_relaxed(0, vfe->base + CAMX_DMI_ADDR);
		for (j = 0; j < op->count; j += op->dmi_words) {
			/* Stage the BF high word before the low write advances the ROI. */
			if (bf) {
				writel(data[j + 1], vfe->base + CAMX_DMI_DATA_HI);
				writel(data[j], vfe->base + CAMX_DMI_DATA_LO);
				continue;
			}
			writel_relaxed(data[j], vfe->base + CAMX_DMI_DATA_LO);
			if (op->dmi_words == 2)
				writel_relaxed(data[j + 1], vfe->base + CAMX_DMI_DATA_HI);
		}
		writel_relaxed(0, vfe->base + CAMX_DMI_CONFIG);
		if (bf)
			camx_ife_log_bf_regions(vfe, op);
	}
}
