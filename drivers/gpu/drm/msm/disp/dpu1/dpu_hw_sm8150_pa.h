/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _DPU_HW_SM8150_PA_H
#define _DPU_HW_SM8150_PA_H

#include <linux/types.h>

struct dpu_hw_dspp;

enum dpu_sde_pa_feature {
	DPU_SDE_PA_HSIC,
	DPU_SDE_PA_SKIN,
	DPU_SDE_PA_SKY,
	DPU_SDE_PA_FOLIAGE,
	DPU_SDE_PA_PROT,
	DPU_SDE_PA_SIXZONE,
	DPU_SDE_PA_COUNT,
};

/* SDE picture adjustment v1 blobs, including the arm64 tail padding. */
struct dpu_sde_hsic {
	u64 flags;
	u32 hue;
	u32 saturation;
	u32 value;
	u32 contrast;
};

struct dpu_sde_memcol {
	u64 prot_flags;
	u32 color_adjust_p0;
	u32 color_adjust_p1;
	u32 color_adjust_p2;
	u32 blend_gain;
	u32 sat_hold;
	u32 val_hold;
	u32 hue_region;
	u32 sat_region;
	u32 val_region;
	u32 padding;
};

struct dpu_sde_sixzone {
	u64 flags;
	u32 threshold;
	u32 adjust_p0;
	u32 adjust_p1;
	u32 sat_hold;
	u32 val_hold;
	struct {
		u32 p1;
		u32 p0;
	} curve[384];
	u32 padding;
};

int dpu_sm8150_pa_validate(enum dpu_sde_pa_feature feature, const void *payload);
void dpu_sm8150_setup_pa(struct dpu_hw_dspp *dspp, enum dpu_sde_pa_feature feature,
			 const void *payload);

#endif /* _DPU_HW_SM8150_PA_H */
