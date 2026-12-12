/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2015-2018, The Linux Foundation. All rights reserved.
 * Copyright (C) 2013 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#ifndef _DPU_PLANE_H_
#define _DPU_PLANE_H_

#include <drm/drm_crtc.h>

#include "dpu_kms.h"
#include "dpu_hw_mdss.h"
#include "dpu_hw_sspp.h"

enum dpu_plane_custom_role {
	DPU_PLANE_CUSTOM_NONE,
	DPU_PLANE_CUSTOM_FINGERPRINT_ICON,
	DPU_PLANE_CUSTOM_FINGERPRINT_PRESSED,
	DPU_PLANE_CUSTOM_AOD,
};

#define DPU_FOD_DIM_ZPOS		0x41000005U
#define DPU_FOD_PRESSED_ZPOS		0x41000033U
#define DPU_FOD_PRESSED_ZORDER_MASK	0x20000000U

/**
 * struct dpu_plane_state: Define dpu extension of drm plane state object
 * @base:	base drm plane state object
 * @pipe:	software pipe description array
 * @pipe_cfg:	software pipe configuration array
 * @stage:	assigned by crtc blender
 * @custom_role: OnePlus layer role supplied by the compositor
 * @needs_qos_remap: qos remap settings need to be updated
 * @multirect_index: index of the rectangle of SSPP
 * @multirect_mode: parallel or time multiplex multirect mode
 * @pending:	whether the current update is still pending
 * @legacy_input_fence: SDE acquire fence for this framebuffer
 * @needs_dirtyfb: whether attached CRTC needs pixel data explicitly flushed
 * @layout:     framebuffer memory layout
 */
struct dpu_plane_state {
	struct drm_plane_state base;
	struct dpu_sw_pipe pipe[PIPES_PER_PLANE];
	struct dpu_sw_pipe_cfg pipe_cfg[PIPES_PER_PLANE];
	enum dpu_stage stage;
	enum dpu_plane_custom_role custom_role;
	bool protected_scanout;
	bool needs_qos_remap;
	bool pending;

	bool needs_dirtyfb;

	struct dma_fence *legacy_input_fence;
	struct dpu_hw_fmt_layout layout;
};

#define to_dpu_plane_state(x) \
	container_of(x, struct dpu_plane_state, base)

static inline enum dpu_plane_custom_role
dpu_plane_effective_custom_role(const struct dpu_plane_state *pstate)
{
	u32 zpos;

	if (pstate->custom_role != DPU_PLANE_CUSTOM_NONE)
		return pstate->custom_role;

	zpos = pstate->base.zpos;
	if ((zpos & DPU_FOD_PRESSED_ZORDER_MASK) || zpos == DPU_FOD_PRESSED_ZPOS)
		return DPU_PLANE_CUSTOM_FINGERPRINT_PRESSED;
	if (zpos == DPU_FOD_DIM_ZPOS)
		return DPU_PLANE_CUSTOM_FINGERPRINT_ICON;

	return DPU_PLANE_CUSTOM_NONE;
}

void dpu_plane_flush(struct drm_plane *plane);

void dpu_plane_calc_perf(const struct drm_plane_state *state,
			 const struct drm_display_mode *mode,
			 struct dpu_core_perf_params *perf);

void dpu_plane_set_error(struct drm_plane *plane, bool error);

int dpu_plane_create_legacy_properties(struct dpu_kms *kms);

struct drm_plane *dpu_plane_init(struct drm_device *dev,
		uint32_t pipe, enum drm_plane_type type,
		unsigned long possible_crtcs);

struct drm_plane *dpu_plane_init_virtual(struct drm_device *dev,
					 enum drm_plane_type type,
					 unsigned long possible_crtcs);

int dpu_plane_color_fill(struct drm_plane *plane,
		uint32_t color, uint32_t alpha);

#ifdef CONFIG_DEBUG_FS
void dpu_plane_danger_signal_ctrl(struct drm_plane *plane, bool enable);
#else
static inline void dpu_plane_danger_signal_ctrl(struct drm_plane *plane, bool enable) {}
#endif

int dpu_assign_plane_resources(struct dpu_global_state *global_state,
			       struct drm_atomic_commit *state,
			       struct drm_crtc *crtc,
			       struct drm_plane_state **states,
			       unsigned int num_planes);

#endif /* _DPU_PLANE_H_ */
