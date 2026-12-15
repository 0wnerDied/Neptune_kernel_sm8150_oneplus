// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2015-2018, The Linux Foundation. All rights reserved.
 */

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
