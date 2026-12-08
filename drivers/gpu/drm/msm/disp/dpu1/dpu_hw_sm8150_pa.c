// SPDX-License-Identifier: GPL-2.0-only
/* SM8150 DSPP picture adjustment 1.7 */

#include <linux/bitfield.h>

#include "dpu_hw_util.h"
#include "dpu_hw_dspp.h"
#include "dpu_hw_sm8150_pa.h"

#define PA_OP_MODE		0x800
#define PA_ENABLE		BIT(20)
#define PA_HSIC			GENMASK(28, 25)
#define PA_SIXZONE		GENMASK(31, 29)
#define PA_HIST			BIT(16)
#define PA_SKIN			BIT(5)
#define PA_SKY			BIT(7)
#define PA_FOLIAGE		BIT(6)
#define PA_PROT_HSV		GENMASK(24, 22)
#define PA_PROT_CONTRAST	BIT(18)
#define PA_PROT_SIXZONE		BIT(17)
#define PA_PROT_BLEND		BIT(3)
#define PA_PROT			(PA_PROT_HSV | PA_PROT_CONTRAST | PA_PROT_SIXZONE | PA_PROT_BLEND)
#define PA_FEATURES		(PA_HSIC | PA_SIXZONE | PA_HIST | PA_SKIN | PA_SKY | PA_FOLIAGE)

#define PA_HUE			0x81c
#define PA_SATURATION		0x820
#define PA_VALUE		0x824
#define PA_CONTRAST		0x828
#define PA_PWL_HOLD		0x840
#define PA_MEMCOL_P0(n)		(0x880 + (n) * 0x14)
#define PA_MEMCOL_P2(n)		(0x8bc + (n) * 0x08)
#define PA_CURVE_P0		0x900
#define PA_CURVE_P1		0x904
#define PA_CURVE_INDEX_RESET	BIT(26)
#define PA_THRESHOLD		0x908
#define PA_ADJUST_P0		0x90c
#define PA_ADJUST_P1		0x910

static_assert(sizeof(struct dpu_sde_hsic) == 24);
static_assert(sizeof(struct dpu_sde_memcol) == 48);
static_assert(sizeof(struct dpu_sde_sixzone) == 3104);

int dpu_sm8150_pa_validate(enum dpu_sde_pa_feature feature, const void *payload)
{
	u64 flags, allowed;

	if ((unsigned int)feature >= DPU_SDE_PA_COUNT)
		return -EINVAL;
	if (!payload)
		return 0;

	switch (feature) {
	case DPU_SDE_PA_HSIC:
		flags = ((const struct dpu_sde_hsic *)payload)->flags;
		allowed = GENMASK_ULL(3, 0);
		break;
	case DPU_SDE_PA_PROT:
		flags = ((const struct dpu_sde_memcol *)payload)->prot_flags;
		allowed = GENMASK_ULL(5, 0);
		break;
	case DPU_SDE_PA_SIXZONE:
		flags = ((const struct dpu_sde_sixzone *)payload)->flags;
		allowed = GENMASK_ULL(2, 0);
		break;
	default:
		/* Region blobs share the layout but do not use prot_flags. */
		return 0;
	}

	if (flags & ~allowed)
		return -EOPNOTSUPP;

	return flags ? 0 : -EINVAL;
}

static u32 dpu_pa_hsic(struct dpu_hw_blk_reg_map *hw, const struct dpu_sde_hsic *hsic)
{
	/* As on the SDE register DMA path, zero is a valid enabled value. */
	if (hsic->flags & BIT(0))
		DPU_REG_WRITE(hw, PA_HUE, hsic->hue & GENMASK(11, 0));
	if (hsic->flags & BIT(1))
		DPU_REG_WRITE(hw, PA_SATURATION, hsic->saturation & GENMASK(15, 0));
	if (hsic->flags & BIT(2))
		DPU_REG_WRITE(hw, PA_VALUE, hsic->value & GENMASK(7, 0));
	if (hsic->flags & BIT(3))
		DPU_REG_WRITE(hw, PA_CONTRAST, hsic->contrast & GENMASK(7, 0));

	return FIELD_PREP(PA_HSIC, hsic->flags);
}

static void dpu_pa_hold(struct dpu_hw_blk_reg_map *hw, unsigned int index, u32 sat, u32 val)
{
	unsigned int shift = index * 4;
	u32 hold = DPU_REG_READ(hw, PA_PWL_HOLD);

	hold &= ~(GENMASK(3, 0) << shift);
	hold |= ((sat & 3) | ((val & 3) << 2)) << shift;
	DPU_REG_WRITE(hw, PA_PWL_HOLD, hold);
}

static void dpu_pa_memcol(struct dpu_hw_blk_reg_map *hw, unsigned int index,
			  const struct dpu_sde_memcol *mc)
{
	u32 base = PA_MEMCOL_P0(index);

	DPU_REG_WRITE(hw, base, mc->color_adjust_p0);
	DPU_REG_WRITE(hw, base + 4, mc->color_adjust_p1);
	DPU_REG_WRITE(hw, base + 8, mc->hue_region);
	DPU_REG_WRITE(hw, base + 12, mc->sat_region);
	DPU_REG_WRITE(hw, base + 16, mc->val_region);
	DPU_REG_WRITE(hw, PA_MEMCOL_P2(index), mc->color_adjust_p2);
	DPU_REG_WRITE(hw, PA_MEMCOL_P2(index) + 4, mc->blend_gain);
	dpu_pa_hold(hw, index, mc->sat_hold, mc->val_hold);
}

static u32 dpu_pa_protection(const struct dpu_sde_memcol *mc)
{
	u32 mode = FIELD_PREP(PA_PROT_HSV, mc->prot_flags & GENMASK(2, 0));

	if (mc->prot_flags & BIT(3))
		mode |= PA_PROT_CONTRAST;
	if (mc->prot_flags & BIT(4))
		mode |= PA_PROT_SIXZONE;
	if (mc->prot_flags & BIT(5))
		mode |= PA_PROT_BLEND;

	return mode;
}

static u32 dpu_pa_sixzone(struct dpu_hw_blk_reg_map *hw, const struct dpu_sde_sixzone *zone)
{
	unsigned int i;

	DPU_REG_WRITE(hw, PA_CURVE_P0, PA_CURVE_INDEX_RESET);
	for (i = 0; i < ARRAY_SIZE(zone->curve); i++) {
		DPU_REG_WRITE(hw, PA_CURVE_P1, zone->curve[i].p1);
		DPU_REG_WRITE(hw, PA_CURVE_P0, zone->curve[i].p0);
	}
	DPU_REG_WRITE(hw, PA_THRESHOLD, zone->threshold);
	DPU_REG_WRITE(hw, PA_ADJUST_P0, zone->adjust_p0);
	DPU_REG_WRITE(hw, PA_ADJUST_P1, zone->adjust_p1);
	dpu_pa_hold(hw, 3, zone->sat_hold, zone->val_hold);

	return FIELD_PREP(PA_SIXZONE, zone->flags);
}

void dpu_sm8150_setup_pa(struct dpu_hw_dspp *dspp, enum dpu_sde_pa_feature feature,
			 const void *payload)
{
	static const u32 masks[DPU_SDE_PA_COUNT] = {
		[DPU_SDE_PA_HSIC] = PA_HSIC,
		[DPU_SDE_PA_SKIN] = PA_SKIN,
		[DPU_SDE_PA_SKY] = PA_SKY,
		[DPU_SDE_PA_FOLIAGE] = PA_FOLIAGE,
		[DPU_SDE_PA_PROT] = PA_PROT,
		[DPU_SDE_PA_SIXZONE] = PA_SIXZONE,
	};
	struct dpu_hw_blk_reg_map *hw = &dspp->hw;
	u32 mode;

	if (dpu_sm8150_pa_validate(feature, payload))
		return;

	mode = DPU_REG_READ(hw, PA_OP_MODE) & ~masks[feature];
	if (!payload) {
		/* Protection modifies other features and is not a processing stage. */
		if (!(mode & PA_FEATURES))
			mode &= ~PA_ENABLE;
	} else {
		switch (feature) {
		case DPU_SDE_PA_HSIC:
			mode |= dpu_pa_hsic(hw, payload);
			break;
		case DPU_SDE_PA_SKIN:
		case DPU_SDE_PA_SKY:
		case DPU_SDE_PA_FOLIAGE:
			dpu_pa_memcol(hw, feature - DPU_SDE_PA_SKIN, payload);
			mode |= masks[feature];
			break;
		case DPU_SDE_PA_PROT:
			mode |= dpu_pa_protection(payload);
			break;
		case DPU_SDE_PA_SIXZONE:
			mode |= dpu_pa_sixzone(hw, payload);
			break;
		default:
			return;
		}
		mode |= PA_ENABLE;
	}
	DPU_REG_WRITE(hw, PA_OP_MODE, mode);
}
