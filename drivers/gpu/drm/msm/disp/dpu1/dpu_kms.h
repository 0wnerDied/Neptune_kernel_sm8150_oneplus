/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2015-2018, The Linux Foundation. All rights reserved.
 * Copyright (C) 2013 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#ifndef __DPU_KMS_H__
#define __DPU_KMS_H__

#include <linux/interconnect.h>
#include <linux/slab.h>

#include <drm/drm_drv.h>

#include "msm_drv.h"
#include "msm_kms.h"
#include "msm_mmu.h"
#include "msm_gem.h"
#include "dpu_hw_catalog.h"
#include "dpu_hw_sm8150_pa.h"
#include "dpu_hw_ctl.h"
#include "dpu_hw_lm.h"
#include "dpu_hw_interrupts.h"
#include "dpu_hw_top.h"
#include "dpu_rm.h"
#include "dpu_core_perf.h"

#define DRMID(x) ((x) ? (x)->base.id : -1)
#define MAX_PLANES 20

/**
 * DPU_DEBUG - macro for kms/plane/crtc/encoder/connector logs
 * @fmt: Pointer to format string
 */
#define DPU_DEBUG(fmt, ...)                                                \
	DRM_DEBUG_DRIVER(fmt, ##__VA_ARGS__)

/**
 * DPU_DEBUG_DRIVER - macro for hardware driver logging
 * @fmt: Pointer to format string
 */
#define DPU_DEBUG_DRIVER(fmt, ...)                                         \
	DRM_DEBUG_DRIVER(fmt, ##__VA_ARGS__)

#define DPU_ERROR(fmt, ...) pr_err("[dpu error]" fmt, ##__VA_ARGS__)
#define DPU_ERROR_RATELIMITED(fmt, ...) pr_err_ratelimited("[dpu error]" fmt, ##__VA_ARGS__)

/**
 * ktime_compare_safe - compare two ktime structures
 *	This macro is similar to the standard ktime_compare() function, but
 *	attempts to also handle ktime overflows.
 * @A: First ktime value
 * @B: Second ktime value
 * Returns: -1 if A < B, 0 if A == B, 1 if A > B
 */
#define ktime_compare_safe(A, B) \
	ktime_compare(ktime_sub((A), (B)), ktime_set(0, 0))

extern bool dpu_use_virtual_planes;

struct msm_dpu_fingerprint_panel_ops;
struct msm_dpu_dc_dimming_ops;
struct msm_dpu_panel_ops;

enum dpu_sde_color {
	DPU_SDE_PCC,
	DPU_SDE_GC,
	DPU_SDE_IGC,
	DPU_SDE_GAMUT,
	DPU_SDE_PA_BASE,
	DPU_SDE_DITHER = DPU_SDE_PA_BASE + DPU_SDE_PA_COUNT,
	DPU_SDE_VLUT,
	DPU_SDE_COLOR_COUNT
};

struct dpu_kms {
	struct msm_kms base;
	struct drm_device *dev;
	const struct dpu_mdss_cfg *catalog;
	const struct qcom_ubwc_cfg_data *mdss;
	struct drm_property *plane_cust;
	struct drm_property *legacy_capabilities;
	struct drm_property *legacy_alpha;
	struct drm_property *legacy_blend_op;
	struct drm_property *legacy_input_fence;
	struct drm_property *legacy_perf[DPU_SDE_PERF_COUNT];
	struct drm_property *legacy_color[DPU_SDE_COLOR_COUNT];
	struct drm_property *fb_translation_mode;

	struct mutex fingerprint_lock; /* Serialize operations on the attached panel. */
	struct drm_connector *fingerprint_connector;
	struct drm_crtc *fingerprint_owner;
	bool fingerprint_ready;
	bool fingerprint_dim_active;
	bool fingerprint_doze_active;
	bool fingerprint_press_active;
	const struct msm_dpu_fingerprint_panel_ops *fingerprint_ops;
	void *fingerprint_data;

	struct drm_connector *dc_connector;
	const struct msm_dpu_dc_dimming_ops *dc_ops;
	void *dc_data;
	atomic64_t last_sf_commit_ns;

	struct drm_connector *panel_connector;
	const struct msm_dpu_panel_ops *panel_ops;
	void *panel_data;
	bool dither_enabled;

	/* io/register spaces: */
	void __iomem *mmio, *vbif;

	struct regulator *vdd;
	struct regulator *mmagic;
	struct regulator *venus;

	struct dpu_hw_intr *hw_intr;

	struct dpu_core_perf perf;

	/*
	 * Global private object state, Do not access directly, use
	 * dpu_kms_global_get_state()
	 */
	struct drm_private_obj global_state;

	struct dpu_rm rm;

	struct dpu_hw_vbif *hw_vbif;
	struct dpu_hw_mdp *hw_mdp;

	bool has_danger_ctrl;

	struct platform_device *pdev;
	bool rpm_enabled;

	struct clk_bulk_data *clocks;
	size_t num_clocks;

	/* reference count bandwidth requests, so we know when we can
	 * release bandwidth.  Each atomic update increments, and frame-
	 * done event decrements.  Additionally, for video mode, the
	 * reference is incremented when crtc is enabled, and decremented
	 * when disabled.
	 */
	atomic_t bandwidth_ref;
	struct icc_path *path[2];
	u32 num_paths;
};

struct vsync_info {
	u32 frame_count;
	u32 line_count;
};

#define DPU_ENC_WR_PTR_START_TIMEOUT_US 20000

#define DPU_ENC_MAX_POLL_TIMEOUT_US	2000

#define to_dpu_kms(x) container_of(x, struct dpu_kms, base)

#define to_dpu_global_state(x) container_of(x, struct dpu_global_state, base)

/* Global private object state for tracking resources that are shared across
 * multiple kms objects (planes/crtcs/etc).
 */
struct dpu_global_state {
	struct drm_private_state base;

	struct dpu_rm *rm;

	uint32_t pingpong_to_crtc_id[PINGPONG_MAX - PINGPONG_0];
	uint32_t mixer_to_crtc_id[LM_MAX - LM_0];
	uint32_t ctl_to_crtc_id[CTL_MAX - CTL_0];
	uint32_t dspp_to_crtc_id[DSPP_MAX - DSPP_0];
	uint32_t dsc_to_crtc_id[DSC_MAX - DSC_0];
	uint32_t cdm_to_crtc_id;

	uint32_t sspp_to_crtc_id[SSPP_MAX - SSPP_NONE];
	uint32_t cwb_to_crtc_id[CWB_MAX - CWB_0];
};

struct dpu_global_state
	*dpu_kms_get_existing_global_state(struct dpu_kms *dpu_kms);
struct dpu_global_state
	*__must_check dpu_kms_get_global_state(struct drm_atomic_commit *s);

/**
 * Debugfs functions - extra helper functions for debugfs support
 *
 * Main debugfs documentation is located at,
 *
 * Documentation/filesystems/debugfs.rst
 *
 * @dpu_debugfs_create_regset32: Create 32-bit register dump file
 */

void dpu_debugfs_create_regset32(const char *name, umode_t mode,
		void *parent,
		uint32_t offset, uint32_t length, struct dpu_kms *dpu_kms);

/**
 * DPU info management functions
 * These functions/definitions allow for building up a 'dpu_info' structure
 * containing one or more "key=value\n" entries.
 */
#define DPU_KMS_INFO_MAX_SIZE	4096

/**
 * Vblank enable/disable functions
 */
int dpu_enable_vblank(struct msm_kms *kms, struct drm_crtc *crtc);
void dpu_disable_vblank(struct msm_kms *kms, struct drm_crtc *crtc);

unsigned long dpu_kms_get_clk_rate(struct dpu_kms *dpu_kms, char *clock_name);

struct dpu_kms *dpu_kms_guacamole_connector(struct drm_connector *connector);

extern struct kmem_cache *dpu_plane_state_cache;
extern struct kmem_cache *dpu_crtc_state_cache;

#endif /* __dpu_kms_H__ */
