// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2015-2018, The Linux Foundation. All rights reserved.
 */

#include <linux/bitfield.h>

#include <drm/drm_managed.h>

#include "dpu_hwio.h"
#include "dpu_hw_catalog.h"
#include "dpu_hw_lm.h"
#include "dpu_hw_dspp.h"
#include "dpu_kms.h"


/* DSPP_PCC */
#define PCC_EN BIT(0)
#define PCC_DIS 0
#define PCC_C_OFF 0x04
#define PCC_RG_OFF 0x34
#define PCC_RED_R_OFF 0x10
#define PCC_RED_G_OFF 0x1C
#define PCC_RED_B_OFF 0x28
#define PCC_GREEN_R_OFF 0x14
#define PCC_GREEN_G_OFF 0x20
#define PCC_GREEN_B_OFF 0x2C
#define PCC_BLUE_R_OFF 0x18
#define PCC_BLUE_G_OFF 0x24
#define PCC_BLUE_B_OFF 0x30

/* DSPP_GC */
#define GC_EN BIT(0)
#define GC_DIS 0
#define GC_8B_ROUND_EN BIT(1)
#define GC_LUT_SWAP_OFF 0x1c
#define GC_C0_OFF 0x4
#define GC_C1_OFF 0xc
#define GC_C2_OFF 0x14
#define GC_C0_INDEX_OFF 0x8
#define GC_C1_INDEX_OFF 0x10
#define GC_C2_INDEX_OFF 0x18

static void dpu_setup_dspp_pcc(struct dpu_hw_dspp *ctx,
		struct dpu_hw_pcc_cfg *cfg)
{

	u32 base;

	if (!ctx) {
		DRM_ERROR("invalid ctx %p\n", ctx);
		return;
	}

	base = ctx->cap->sblk->pcc.base;

	if (!base) {
		DRM_ERROR("invalid ctx %p pcc base 0x%x\n", ctx, base);
		return;
	}

	if (!cfg) {
		DRM_DEBUG_DRIVER("disable pcc feature\n");
		DPU_REG_WRITE(&ctx->hw, base, PCC_DIS);
		return;
	}

	DPU_REG_WRITE(&ctx->hw, base + PCC_RED_R_OFF, cfg->r.r);
	DPU_REG_WRITE(&ctx->hw, base + PCC_RED_G_OFF, cfg->r.g);
	DPU_REG_WRITE(&ctx->hw, base + PCC_RED_B_OFF, cfg->r.b);

	DPU_REG_WRITE(&ctx->hw, base + PCC_GREEN_R_OFF, cfg->g.r);
	DPU_REG_WRITE(&ctx->hw, base + PCC_GREEN_G_OFF, cfg->g.g);
	DPU_REG_WRITE(&ctx->hw, base + PCC_GREEN_B_OFF, cfg->g.b);

	DPU_REG_WRITE(&ctx->hw, base + PCC_BLUE_R_OFF, cfg->b.r);
	DPU_REG_WRITE(&ctx->hw, base + PCC_BLUE_G_OFF, cfg->b.g);
	DPU_REG_WRITE(&ctx->hw, base + PCC_BLUE_B_OFF, cfg->b.b);

	if (cfg->extended) {
		unsigned int i, j;

		/* Clear stale terms too when switching back to a linear CTM. */
		for (i = 0; i < ARRAY_SIZE(cfg->extra); i++) {
			u32 offset = i ? PCC_RG_OFF + (i - 1) * sizeof(cfg->extra[0]) : PCC_C_OFF;

			for (j = 0; j < ARRAY_SIZE(cfg->extra[i]); j++)
				DPU_REG_WRITE(&ctx->hw, base + offset + j * sizeof(u32),
					      cfg->extra[i][j]);
		}
	}

	DPU_REG_WRITE(&ctx->hw, base, PCC_EN);
}

static void dpu_setup_dspp_gc(struct dpu_hw_dspp *ctx,
		struct dpu_hw_gc_lut *gc_lut)
{
	int i = 0;
	u32 base, reg;

	if (!ctx) {
		DRM_ERROR("invalid ctx\n");
		return;
	}

	base = ctx->cap->sblk->gc.base;

	if (!base) {
		DRM_ERROR("invalid ctx %p gc base\n", ctx);
		return;
	}

	if (!gc_lut) {
		DRM_DEBUG_DRIVER("disable gc feature\n");
		DPU_REG_WRITE(&ctx->hw, base, GC_DIS);
		return;
	}

	DPU_REG_WRITE(&ctx->hw, base + GC_C0_INDEX_OFF, 0);
	DPU_REG_WRITE(&ctx->hw, base + GC_C1_INDEX_OFF, 0);
	DPU_REG_WRITE(&ctx->hw, base + GC_C2_INDEX_OFF, 0);

	for (i = 0; i < PGC_TBL_LEN; i++) {
		DPU_REG_WRITE(&ctx->hw, base + GC_C0_OFF, gc_lut->c0[i]);
		DPU_REG_WRITE(&ctx->hw, base + GC_C1_OFF, gc_lut->c1[i]);
		DPU_REG_WRITE(&ctx->hw, base + GC_C2_OFF, gc_lut->c2[i]);
	}

	DPU_REG_WRITE(&ctx->hw, base + GC_LUT_SWAP_OFF, BIT(0));

	reg = GC_EN | ((gc_lut->flags & PGC_8B_ROUND) ? GC_8B_ROUND_EN : 0);
	DPU_REG_WRITE(&ctx->hw, base, reg);
}

/* SM8150 DSPP IGC 3.1 */
#define IGC_OPMODE		0x000
#define IGC_ENABLE		BIT(0)
#define IGC_DITHER		0x7e0
#define IGC_DITHER_STRENGTH	GENMASK(3, 0)
#define IGC_DSPP_MASK		GENMASK(31, 28)
#define IGC_INDEX_UPDATE	BIT(25)
#define IGC_DATA		GENMASK(11, 0)

static_assert(sizeof(struct dpu_sde_igc) == 3096);

void dpu_sm8150_setup_igc(struct dpu_hw_dspp *dspp, void __iomem *mdp,
			  const struct dpu_sde_igc *lut)
{
	static const u32 ports[] = {
		DSPP_IGC_COLOR0_RAM_LUTN,
		DSPP_IGC_COLOR1_RAM_LUTN,
		DSPP_IGC_COLOR2_RAM_LUTN,
	};
	struct dpu_hw_blk_reg_map top = { .blk_addr = mdp, .log_mask = dspp->hw.log_mask };
	unsigned int i, j;
	u32 select;

	if (!lut) {
		DPU_REG_WRITE(&dspp->hw, IGC_OPMODE, 0);
		return;
	}
	if (WARN_ON(!mdp || dspp->idx < DSPP_0 || dspp->idx > DSPP_3))
		return;

	/* The shared MDP ports select the target DSPP with an active-low mask. */
	select = IGC_DSPP_MASK & ~BIT(28 + dspp->idx - DSPP_0);
	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		const u32 *channel = i == 0 ? lut->c0 : i == 1 ? lut->c1 : lut->c2;

		for (j = 0; j < ARRAY_SIZE(lut->c0); j++) {
			u32 value = select | (channel[j] & IGC_DATA);

			if (!j)
				value |= IGC_INDEX_UPDATE;
			DPU_REG_WRITE(&top, ports[i], value);
		}
	}

	if (lut->flags & DPU_SDE_IGC_DITHER_ENABLE)
		DPU_REG_WRITE(&dspp->hw, IGC_DITHER, lut->strength & IGC_DITHER_STRENGTH);
	DPU_REG_WRITE(&dspp->hw, IGC_OPMODE, IGC_ENABLE);
}

/* SM8150 DSPP gamut 4.1 */
#define SM8150_GAMUT_OPMODE	0x1000
#define SM8150_GAMUT_ENABLE	BIT(0)
#define SM8150_GAMUT_MAP	BIT(1)
#define SM8150_GAMUT_MODE	GENMASK(3, 2)
#define SM8150_GAMUT_SELECT	0x1004
#define SM8150_GAMUT_TABLE(n)	BIT(12 + (n))
#define SM8150_GAMUT_UPPER	0x1008
#define SM8150_GAMUT_LOWER	0x100c
#define SM8150_GAMUT_SCALE_A	0x1010
#define SM8150_GAMUT_SCALE_B	0x10e0

enum sm8150_gamut_bank {
	SM8150_GAMUT_17,
	SM8150_GAMUT_5,
	SM8150_GAMUT_13A,
	SM8150_GAMUT_13B,
};

static_assert(sizeof(struct dpu_sde_gamut) == 39536);

int dpu_sde_gamut_validate(const struct dpu_sde_gamut *lut)
{
	if (!lut)
		return 0;
	if (lut->flags & ~DPU_SDE_GAMUT_MAP_ENABLE)
		return -EOPNOTSUPP;
	if (lut->mode < DPU_SDE_GAMUT_MODE_17 || lut->mode > DPU_SDE_GAMUT_MODE_13)
		return -EINVAL;

	return 0;
}

void dpu_sm8150_setup_gamut(struct dpu_hw_dspp *dspp, const struct dpu_sde_gamut *lut)
{
	struct dpu_hw_blk_reg_map *hw = &dspp->hw;
	enum sm8150_gamut_bank bank;
	unsigned int i, j, count;
	u32 start = 0, mode, scale;

	if (!lut) {
		DPU_REG_WRITE(hw, SM8150_GAMUT_OPMODE, 0);
		return;
	}

	switch (lut->mode) {
	case DPU_SDE_GAMUT_MODE_17:
		bank = SM8150_GAMUT_17;
		count = ARRAY_SIZE(lut->col[0]);
		break;
	case DPU_SDE_GAMUT_MODE_5:
		bank = SM8150_GAMUT_5;
		start = 1248;
		count = 32;
		break;
	case DPU_SDE_GAMUT_MODE_13:
		/* Write the inactive bank before switching the output LUT. */
		mode = DPU_REG_READ(hw, SM8150_GAMUT_OPMODE);
		bank = FIELD_GET(SM8150_GAMUT_MODE, mode) == SM8150_GAMUT_13A ?
		       SM8150_GAMUT_13B : SM8150_GAMUT_13A;
		if (bank == SM8150_GAMUT_13B)
			start = 640;
		count = 550;
		break;
	default:
		return;
	}

	for (i = 0; i < ARRAY_SIZE(lut->col); i++) {
		DPU_REG_WRITE(hw, SM8150_GAMUT_SELECT, SM8150_GAMUT_TABLE(i) | start);
		for (j = 0; j < count; j++) {
			DPU_REG_WRITE(hw, SM8150_GAMUT_LOWER, lut->col[i][j].c2_c1);
			DPU_REG_WRITE(hw, SM8150_GAMUT_UPPER, lut->col[i][j].c0);
		}
	}

	mode = FIELD_PREP(SM8150_GAMUT_MODE, bank) | SM8150_GAMUT_ENABLE;
	if (lut->flags & DPU_SDE_GAMUT_MAP_ENABLE) {
		mode |= SM8150_GAMUT_MAP;
		scale = bank == SM8150_GAMUT_5 || bank == SM8150_GAMUT_13B ?
			SM8150_GAMUT_SCALE_B : SM8150_GAMUT_SCALE_A;
		/* Both scale banks have 16 words per channel on v4.1. */
		for (i = 0; i < ARRAY_SIZE(lut->scale_off); i++) {
			for (j = 0; j < ARRAY_SIZE(lut->scale_off[i]); j++) {
				DPU_REG_WRITE(hw, scale, lut->scale_off[i][j]);
				scale += sizeof(u32);
			}
		}
	}
	DPU_REG_WRITE(hw, SM8150_GAMUT_OPMODE, mode);
}

/**
 * dpu_hw_dspp_init() - Initializes the DSPP hw driver object.
 * should be called once before accessing every DSPP.
 * @dev:  Corresponding device for devres management
 * @cfg:  DSPP catalog entry for which driver object is required
 * @addr: Mapped register io address of MDP
 * Return: pointer to structure or ERR_PTR
 */
struct dpu_hw_dspp *dpu_hw_dspp_init(struct drm_device *dev,
				     const struct dpu_dspp_cfg *cfg,
				     void __iomem *addr)
{
	struct dpu_hw_dspp *c;

	if (!addr)
		return ERR_PTR(-EINVAL);

	c = drmm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return ERR_PTR(-ENOMEM);

	c->hw.blk_addr = addr + cfg->base;
	c->hw.log_mask = DPU_DBG_MASK_DSPP;

	/* Assign ops */
	c->idx = cfg->id;
	c->cap = cfg;
	if (c->cap->sblk->pcc.base)
		c->ops.setup_pcc = dpu_setup_dspp_pcc;
	if (c->cap->sblk->gc.base)
		c->ops.setup_gc = dpu_setup_dspp_gc;

	return c;
}

/* SM8150 DSPP picture adjustment dither 1.7 */
#define SM8150_PA_DITHER_CTRL		0x82c
#define SM8150_PA_DITHER_ENABLE		BIT(0)
#define SM8150_PA_DITHER_OFFSET		BIT(1)
#define SM8150_PA_DITHER_STRENGTH	GENMASK(7, 4)
#define SM8150_PA_DITHER_MATRIX		0x830

static_assert(sizeof(struct dpu_sde_pa_dither) == 80);

void dpu_sm8150_setup_pa_dither(struct dpu_hw_dspp *dspp,
				const struct dpu_sde_pa_dither *cfg)
{
	unsigned int i;
	u32 ctrl;

	if (!cfg) {
		DPU_REG_WRITE(&dspp->hw, SM8150_PA_DITHER_CTRL, 0);
		return;
	}

	for (i = 0; i < ARRAY_SIZE(cfg->matrix); i += 4) {
		u32 value = (cfg->matrix[i] & 0xf) |
			    ((cfg->matrix[i + 1] & 0xf) << 4) |
			    ((cfg->matrix[i + 2] & 0xf) << 8) |
			    ((cfg->matrix[i + 3] & 0xf) << 12);

		DPU_REG_WRITE(&dspp->hw, SM8150_PA_DITHER_MATRIX + i, value);
	}

	ctrl = SM8150_PA_DITHER_ENABLE | FIELD_PREP(SM8150_PA_DITHER_STRENGTH, cfg->strength);
	if (cfg->offset_en)
		ctrl |= SM8150_PA_DITHER_OFFSET;
	DPU_REG_WRITE(&dspp->hw, SM8150_PA_DITHER_CTRL, ctrl);
}

/* SM8150 VLUT 1.8 has its own control and swap registers. */
#define SM8150_VLUT_SWAP		0x818
#define SM8150_VLUT_CTRL		0x84c
#define SM8150_VLUT_DATA		0xa00
#define SM8150_VLUT_MASK		GENMASK(9, 0)

static_assert(sizeof(struct dpu_sde_vlut) == 1032);

void dpu_sm8150_setup_vlut(struct dpu_hw_dspp *dspp, struct dpu_hw_ctl *ctl,
			   const struct dpu_sde_vlut *lut)
{
	static const u32 flush[] = {
		[DSPP_0] = BIT(3),
		[DSPP_1] = BIT(4),
		[DSPP_2] = BIT(5),
		[DSPP_3] = BIT(19),
	};
	unsigned int i;

	if (WARN_ON(!ctl || dspp->idx < DSPP_0 || dspp->idx > DSPP_3))
		return;

	if (lut) {
		for (i = 0; i < ARRAY_SIZE(lut->val); i += 2) {
			u32 value = (lut->val[i] & SM8150_VLUT_MASK) |
				    ((lut->val[i + 1] & SM8150_VLUT_MASK) << 16);

			DPU_REG_WRITE(&dspp->hw, SM8150_VLUT_DATA + i / 2 * sizeof(u32), value);
		}
	}

	DPU_REG_WRITE(&dspp->hw, SM8150_VLUT_CTRL, !!lut);
	if (lut)
		DPU_REG_WRITE(&dspp->hw, SM8150_VLUT_SWAP, 1);

	/* Both enabling and disabling VLUT need the dedicated CTL flush bit. */
	ctl->ops.update_pending_flush(ctl, flush[dspp->idx]);
}
