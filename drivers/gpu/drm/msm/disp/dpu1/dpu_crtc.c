// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * Copyright (c) 2014-2021 The Linux Foundation. All rights reserved.
 * Copyright (C) 2013 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#define pr_fmt(fmt)	"[drm:%s:%d] " fmt, __func__, __LINE__
#include <linux/device.h>
#include <linux/kernfs.h>
#include <linux/sort.h>
#include <linux/sysfs.h>
#include <linux/debugfs.h>
#include <linux/dma-fence.h>
#include <linux/ktime.h>
#include <linux/bits.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/frame_rtg.h>
#include <linux/oneplus/sm8150.h>
#include <linux/pstore_ram.h>
#include <linux/uaccess.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_uapi.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_flip_work.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_managed.h>
#include <drm/drm_mode.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_property.h>
#include <drm/drm_rect.h>
#include <drm/drm_vblank.h>
#include <drm/drm_self_refresh_helper.h>
#include <drm/msm_dpu.h>

#include "dpu_kms.h"
#include "dpu_hw_lm.h"
#include "dpu_hw_ctl.h"
#include "dpu_hw_dspp.h"
#include "dpu_crtc.h"
#include "dpu_plane.h"
#include "dpu_encoder.h"
#include "dpu_vbif.h"
#include "dpu_core_perf.h"
#include "dpu_trace.h"

/* layer mixer index on dpu_crtc */
#define LEFT_MIXER 0
#define RIGHT_MIXER 1

/* timeout in ms waiting for frame done */
#define DPU_CRTC_FRAME_DONE_TIMEOUT_MS	60
#define DPU_SDE_INPUT_FENCE_TIMEOUT	(10 * HZ)
#define DPU_BOOT_REPORT_SECONDS		60

static struct dpu_kms *_dpu_crtc_get_kms(struct drm_crtc *crtc)
{
	struct msm_drm_private *priv = crtc->dev->dev_private;

	return to_dpu_kms(priv->kms);
}

static struct drm_encoder *get_encoder_from_crtc(struct drm_crtc *crtc)
{
	struct drm_device *dev = crtc->dev;
	struct drm_encoder *encoder;

	drm_for_each_encoder(encoder, dev)
		if (encoder->crtc == crtc)
			return encoder;

	return NULL;
}

static enum dpu_crtc_crc_source dpu_crtc_parse_crc_source(const char *src_name)
{
	if (!src_name ||
	    !strcmp(src_name, "none"))
		return DPU_CRTC_CRC_SOURCE_NONE;
	if (!strcmp(src_name, "auto") ||
	    !strcmp(src_name, "lm"))
		return DPU_CRTC_CRC_SOURCE_LAYER_MIXER;
	if (!strcmp(src_name, "encoder"))
		return DPU_CRTC_CRC_SOURCE_ENCODER;

	return DPU_CRTC_CRC_SOURCE_INVALID;
}

static int dpu_crtc_verify_crc_source(struct drm_crtc *crtc,
		const char *src_name, size_t *values_cnt)
{
	enum dpu_crtc_crc_source source = dpu_crtc_parse_crc_source(src_name);
	struct dpu_crtc_state *crtc_state = to_dpu_crtc_state(crtc->state);

	if (source < 0) {
		DRM_DEBUG_DRIVER("Invalid source %s for CRTC%d\n", src_name, crtc->index);
		return -EINVAL;
	}

	if (source == DPU_CRTC_CRC_SOURCE_LAYER_MIXER) {
		*values_cnt = crtc_state->num_mixers;
	} else if (source == DPU_CRTC_CRC_SOURCE_ENCODER) {
		struct drm_encoder *drm_enc;

		*values_cnt = 0;

		drm_for_each_encoder_mask(drm_enc, crtc->dev, crtc->state->encoder_mask)
			*values_cnt += dpu_encoder_get_crc_values_cnt(drm_enc);
	}

	return 0;
}

static void dpu_crtc_setup_lm_misr(struct dpu_crtc_state *crtc_state)
{
	struct dpu_crtc_mixer *m;
	int i;

	for (i = 0; i < crtc_state->num_mixers; ++i) {
		m = &crtc_state->mixers[i];

		if (!m->hw_lm || !m->hw_lm->ops.setup_misr)
			continue;

		/* Calculate MISR over 1 frame */
		m->hw_lm->ops.setup_misr(m->hw_lm);
	}
}

static void dpu_crtc_setup_encoder_misr(struct drm_crtc *crtc)
{
	struct drm_encoder *drm_enc;

	drm_for_each_encoder_mask(drm_enc, crtc->dev, crtc->state->encoder_mask)
		dpu_encoder_setup_misr(drm_enc);
}

static int dpu_crtc_set_crc_source(struct drm_crtc *crtc, const char *src_name)
{
	enum dpu_crtc_crc_source source = dpu_crtc_parse_crc_source(src_name);
	enum dpu_crtc_crc_source current_source;
	struct dpu_crtc_state *crtc_state;
	struct drm_device *drm_dev = crtc->dev;

	bool was_enabled;
	bool enable = false;
	int ret = 0;

	if (source < 0) {
		DRM_DEBUG_DRIVER("Invalid CRC source %s for CRTC%d\n", src_name, crtc->index);
		return -EINVAL;
	}

	ret = drm_modeset_lock(&crtc->mutex, NULL);

	if (ret)
		return ret;

	enable = (source != DPU_CRTC_CRC_SOURCE_NONE);
	crtc_state = to_dpu_crtc_state(crtc->state);

	spin_lock_irq(&drm_dev->event_lock);
	current_source = crtc_state->crc_source;
	spin_unlock_irq(&drm_dev->event_lock);

	was_enabled = (current_source != DPU_CRTC_CRC_SOURCE_NONE);

	if (!was_enabled && enable) {
		ret = drm_crtc_vblank_get(crtc);

		if (ret)
			goto cleanup;

	} else if (was_enabled && !enable) {
		drm_crtc_vblank_put(crtc);
	}

	spin_lock_irq(&drm_dev->event_lock);
	crtc_state->crc_source = source;
	spin_unlock_irq(&drm_dev->event_lock);

	crtc_state->crc_frame_skip_count = 0;

	if (source == DPU_CRTC_CRC_SOURCE_LAYER_MIXER)
		dpu_crtc_setup_lm_misr(crtc_state);
	else if (source == DPU_CRTC_CRC_SOURCE_ENCODER)
		dpu_crtc_setup_encoder_misr(crtc);
	else
		ret = -EINVAL;

cleanup:
	drm_modeset_unlock(&crtc->mutex);

	return ret;
}

static u32 dpu_crtc_get_vblank_counter(struct drm_crtc *crtc)
{
	struct drm_encoder *encoder = get_encoder_from_crtc(crtc);
	if (!encoder) {
		DRM_ERROR("no encoder found for crtc %d\n", crtc->index);
		return 0;
	}

	return dpu_encoder_get_vsync_count(encoder);
}

static int dpu_crtc_get_lm_crc(struct drm_crtc *crtc,
		struct dpu_crtc_state *crtc_state)
{
	struct dpu_crtc_mixer *m;
	u32 crcs[CRTC_DUAL_MIXERS];

	int rc = 0;
	int i;

	BUILD_BUG_ON(ARRAY_SIZE(crcs) != ARRAY_SIZE(crtc_state->mixers));

	for (i = 0; i < crtc_state->num_mixers; ++i) {

		m = &crtc_state->mixers[i];

		if (!m->hw_lm || !m->hw_lm->ops.collect_misr)
			continue;

		rc = m->hw_lm->ops.collect_misr(m->hw_lm, &crcs[i]);

		if (rc) {
			if (rc != -ENODATA)
				DRM_DEBUG_DRIVER("MISR read failed\n");
			return rc;
		}
	}

	return drm_crtc_add_crc_entry(crtc, true,
			drm_crtc_accurate_vblank_count(crtc), crcs);
}

static int dpu_crtc_get_encoder_crc(struct drm_crtc *crtc)
{
	struct drm_encoder *drm_enc;
	int rc, pos = 0;
	u32 crcs[INTF_MAX];

	drm_for_each_encoder_mask(drm_enc, crtc->dev, crtc->state->encoder_mask) {
		rc = dpu_encoder_get_crc(drm_enc, crcs, pos);
		if (rc < 0) {
			if (rc != -ENODATA)
				DRM_DEBUG_DRIVER("MISR read failed\n");

			return rc;
		}

		pos += rc;
	}

	return drm_crtc_add_crc_entry(crtc, true,
			drm_crtc_accurate_vblank_count(crtc), crcs);
}

static int dpu_crtc_get_crc(struct drm_crtc *crtc)
{
	struct dpu_crtc_state *crtc_state = to_dpu_crtc_state(crtc->state);

	/* Skip first 2 frames in case of "uncooked" CRCs */
	if (crtc_state->crc_frame_skip_count < 2) {
		crtc_state->crc_frame_skip_count++;
		return 0;
	}

	if (crtc_state->crc_source == DPU_CRTC_CRC_SOURCE_LAYER_MIXER)
		return dpu_crtc_get_lm_crc(crtc, crtc_state);
	else if (crtc_state->crc_source == DPU_CRTC_CRC_SOURCE_ENCODER)
		return dpu_crtc_get_encoder_crc(crtc);

	return -EINVAL;
}

static bool dpu_crtc_get_scanout_position(struct drm_crtc *crtc,
					   bool in_vblank_irq,
					   int *vpos, int *hpos,
					   ktime_t *stime, ktime_t *etime,
					   const struct drm_display_mode *mode)
{
	unsigned int pipe = crtc->index;
	struct drm_encoder *encoder;
	int line, vsw, vbp, vactive_start, vactive_end, vfp_end;

	encoder = get_encoder_from_crtc(crtc);
	if (!encoder) {
		DRM_ERROR("no encoder found for crtc %d\n", pipe);
		return false;
	}

	vsw = mode->crtc_vsync_end - mode->crtc_vsync_start;
	vbp = mode->crtc_vtotal - mode->crtc_vsync_end;

	/*
	 * the line counter is 1 at the start of the VSYNC pulse and VTOTAL at
	 * the end of VFP. Translate the porch values relative to the line
	 * counter positions.
	 */

	vactive_start = vsw + vbp + 1;
	vactive_end = vactive_start + mode->crtc_vdisplay;

	/* last scan line before VSYNC */
	vfp_end = mode->crtc_vtotal;

	if (stime)
		*stime = ktime_get();

	line = dpu_encoder_get_linecount(encoder);

	if (line < vactive_start)
		line -= vactive_start;
	else if (line > vactive_end)
		line = line - vfp_end - vactive_start;
	else
		line -= vactive_start;

	*vpos = line;
	*hpos = 0;

	if (etime)
		*etime = ktime_get();

	return true;
}

static void _dpu_crtc_setup_blend_cfg(struct dpu_crtc_mixer *mixer,
				      struct dpu_plane_state *pstate,
				      const struct msm_format *format,
				      enum dpu_stage stage, u16 alpha)
{
	struct dpu_hw_mixer *lm = mixer->hw_lm;
	u32 blend_op;
	u32 fg_alpha, bg_alpha;

	fg_alpha = alpha;

	/* default to opaque blending */
	if (!fg_alpha || pstate->base.pixel_blend_mode == DRM_MODE_BLEND_PIXEL_NONE ||
	    !format->alpha_enable) {
		blend_op = DPU_BLEND_FG_ALPHA_FG_CONST |
			DPU_BLEND_BG_ALPHA_BG_CONST;
		bg_alpha = DRM_BLEND_ALPHA_OPAQUE - fg_alpha;
	} else if (pstate->base.pixel_blend_mode == DRM_MODE_BLEND_PREMULTI) {
		blend_op = DPU_BLEND_FG_ALPHA_FG_CONST |
			DPU_BLEND_BG_ALPHA_FG_PIXEL;
		if (fg_alpha != DRM_BLEND_ALPHA_OPAQUE) {
			bg_alpha = fg_alpha;
			blend_op |= DPU_BLEND_BG_MOD_ALPHA |
				    DPU_BLEND_BG_INV_MOD_ALPHA;
		} else {
			bg_alpha = 0;
			blend_op |= DPU_BLEND_BG_INV_ALPHA;
		}
	} else {
		/* coverage blending */
		blend_op = DPU_BLEND_FG_ALPHA_FG_PIXEL |
			DPU_BLEND_BG_ALPHA_FG_PIXEL;
		if (fg_alpha != DRM_BLEND_ALPHA_OPAQUE) {
			bg_alpha = fg_alpha;
			blend_op |= DPU_BLEND_FG_MOD_ALPHA |
				    DPU_BLEND_FG_INV_MOD_ALPHA |
				    DPU_BLEND_BG_MOD_ALPHA |
				    DPU_BLEND_BG_INV_MOD_ALPHA;
		} else {
			bg_alpha = 0;
			blend_op |= DPU_BLEND_BG_INV_ALPHA;
		}
	}

	lm->ops.setup_blend_config(lm, stage,
				fg_alpha, bg_alpha, blend_op);

	DRM_DEBUG_ATOMIC("format:%p4cc, alpha_en:%u blend_op:0x%x\n",
		  &format->pixel_format, format->alpha_enable, blend_op);
}

static void _dpu_crtc_program_lm_output_roi(struct drm_crtc *crtc)
{
	struct dpu_crtc_state *crtc_state;
	int lm_idx;

	crtc_state = to_dpu_crtc_state(crtc->state);

	for (lm_idx = 0; lm_idx < crtc_state->num_mixers; lm_idx++) {
		const struct drm_rect *lm_roi = &crtc_state->lm_bounds[lm_idx];
		struct dpu_hw_mixer *hw_lm = crtc_state->mixers[lm_idx].hw_lm;
		struct dpu_hw_mixer_cfg cfg;

		if (!lm_roi || !drm_rect_visible(lm_roi))
			continue;

		cfg.out_width = drm_rect_width(lm_roi);
		cfg.out_height = drm_rect_height(lm_roi);
		cfg.right_mixer = lm_idx & 0x1;
		cfg.flags = 0;
		hw_lm->ops.setup_mixer_out(hw_lm, &cfg);
	}
}

static void _dpu_crtc_blend_setup_pipe(struct drm_crtc *crtc,
				       struct drm_plane *plane,
				       struct dpu_crtc_mixer *mixer,
				       u32 lms_in_pair,
				       enum dpu_stage stage,
				       const struct msm_format *format,
				       uint64_t modifier,
				       struct dpu_sw_pipe *pipe,
				       unsigned int stage_idx,
				       struct dpu_hw_stage_cfg *stage_cfg
				      )
{
	u32 lm_idx;
	enum dpu_sspp sspp_idx;
	struct drm_plane_state *state;

	sspp_idx = pipe->sspp->idx;

	state = plane->state;

	trace_dpu_crtc_setup_mixer(DRMID(crtc), DRMID(plane),
				   state, to_dpu_plane_state(state), stage_idx,
				   format->pixel_format, pipe,
				   modifier);

	DRM_DEBUG_ATOMIC("crtc %d stage:%d - plane %d sspp %d fb %d multirect_idx %d\n",
			 crtc->base.id,
			 stage,
			 plane->base.id,
			 sspp_idx - SSPP_NONE,
			 state->fb ? state->fb->base.id : -1,
			 pipe->multirect_index);

	stage_cfg->stage[stage][stage_idx] = sspp_idx;
	stage_cfg->multirect_index[stage][stage_idx] = pipe->multirect_index;

	/* blend config update */
	for (lm_idx = 0; lm_idx < lms_in_pair; lm_idx++)
		mixer[lm_idx].lm_ctl->ops.update_pending_flush_sspp(mixer[lm_idx].lm_ctl, sspp_idx);
}

static void _dpu_crtc_blend_setup_mixer(struct drm_crtc *crtc,
	struct dpu_crtc *dpu_crtc, struct dpu_crtc_mixer *mixer,
	struct dpu_hw_stage_cfg *stage_cfg, enum dpu_stage dim_stage, bool optical)
{
	struct drm_plane *plane;
	struct drm_framebuffer *fb;
	struct drm_plane_state *state;
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(crtc->state);
	struct dpu_plane_state *pstate = NULL;
	const struct msm_format *format;
	struct dpu_hw_ctl *ctl = mixer->lm_ctl;
	u32 lm_idx, stage, i, pipe_idx, head_pipe_in_stage, lms_in_pair;
	bool bg_alpha_enable = false;
	DECLARE_BITMAP(active_fetch, SSPP_MAX);
	DECLARE_BITMAP(active_pipes, SSPP_MAX);

	memset(active_fetch, 0, sizeof(active_fetch));
	memset(active_pipes, 0, sizeof(active_pipes));
	drm_atomic_crtc_for_each_plane(plane, crtc) {
		enum dpu_stage plane_stage;
		u16 plane_alpha;

		state = plane->state;
		if (!state)
			continue;

		if (!state->visible)
			continue;

		pstate = to_dpu_plane_state(state);
		fb = state->fb;
		plane_stage = pstate->stage;
		plane_alpha = state->alpha;
		/* HWC can keep both halves of the old spot until its next frame. */
		if (cstate->fingerprint_request == DPU_FINGERPRINT_AUTH_DONE &&
		    pstate->custom_role == DPU_PLANE_CUSTOM_FINGERPRINT_PRESSED)
			plane_alpha = 0;
		if (dim_stage != DPU_STAGE_BASE) {
			if (plane_stage >= dim_stage)
				plane_stage++;
			if (optical &&
			    dpu_plane_effective_custom_role(pstate) ==
			    DPU_PLANE_CUSTOM_FINGERPRINT_ICON)
				plane_alpha = 0;
		}

		format = msm_framebuffer_format(pstate->base.fb);

		if (plane_stage == DPU_STAGE_BASE && format->alpha_enable)
			bg_alpha_enable = true;

		/* loop pipe per mixer pair with config in stage structure */
		for (stage = 0; stage < STAGES_PER_PLANE; stage++) {
			head_pipe_in_stage = stage * PIPES_PER_STAGE;
			for (i = 0; i < PIPES_PER_STAGE; i++) {
				pipe_idx = i + head_pipe_in_stage;
				if (!pstate->pipe[pipe_idx].sspp)
					continue;
				lms_in_pair = min(cstate->num_mixers - (stage * PIPES_PER_STAGE),
						  PIPES_PER_STAGE);
				set_bit(pstate->pipe[pipe_idx].sspp->idx, active_fetch);
				set_bit(pstate->pipe[pipe_idx].sspp->idx, active_pipes);
				_dpu_crtc_blend_setup_pipe(crtc, plane,
							   &mixer[head_pipe_in_stage],
							   lms_in_pair,
							   plane_stage,
							   format, fb ? fb->modifier : 0,
							   &pstate->pipe[pipe_idx], i,
							   &stage_cfg[stage]);
			}
		}

		/* blend config update */
		for (lm_idx = 0; lm_idx < cstate->num_mixers; lm_idx++) {
			_dpu_crtc_setup_blend_cfg(mixer + lm_idx, pstate, format,
						  plane_stage, plane_alpha);

			if (bg_alpha_enable && !format->alpha_enable)
				mixer[lm_idx].mixer_op_mode = 0;
			else
				mixer[lm_idx].mixer_op_mode |=
						BIT(plane_stage);
		}
	}

	if (ctl->ops.set_active_fetch_pipes)
		ctl->ops.set_active_fetch_pipes(ctl, active_fetch);

	if (ctl->ops.set_active_pipes)
		ctl->ops.set_active_pipes(ctl, active_pipes);

	_dpu_crtc_program_lm_output_roi(crtc);
}

/**
 * _dpu_crtc_blend_setup - configure crtc mixers
 * @crtc: Pointer to drm crtc structure
 * @dim_stage: Validated stage for the dim layer
 * @dim_alpha: Constant alpha of the dim layer
 * @optical: Hide the fingerprint icon in the optical composition
 */
static void _dpu_crtc_blend_setup(struct drm_crtc *crtc, enum dpu_stage dim_stage,
				  u8 dim_alpha, bool optical)
{
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(crtc->state);
	struct dpu_crtc_mixer *mixer = cstate->mixers;
	struct dpu_hw_ctl *ctl;
	struct dpu_hw_mixer *lm;
	struct dpu_hw_stage_cfg stage_cfg[STAGES_PER_PLANE];
	DECLARE_BITMAP(active_lms, LM_MAX);
	int i;

	DRM_DEBUG_ATOMIC("%s\n", dpu_crtc->name);

	for (i = 0; i < cstate->num_mixers; i++) {
		mixer[i].mixer_op_mode = 0;
		if (mixer[i].lm_ctl->ops.clear_all_blendstages)
			mixer[i].lm_ctl->ops.clear_all_blendstages(
					mixer[i].lm_ctl);
		if (mixer[i].lm_ctl->ops.set_active_fetch_pipes)
			mixer[i].lm_ctl->ops.set_active_fetch_pipes(mixer[i].lm_ctl, NULL);
		if (mixer[i].lm_ctl->ops.set_active_pipes)
			mixer[i].lm_ctl->ops.set_active_pipes(mixer[i].lm_ctl, NULL);

		if (mixer[i].hw_lm->ops.clear_all_blendstages)
			mixer[i].hw_lm->ops.clear_all_blendstages(mixer[i].hw_lm);
		if (mixer[i].hw_lm->ops.clear_dim_layer)
			mixer[i].hw_lm->ops.clear_dim_layer(mixer[i].hw_lm);
	}

	/* initialize stage cfg */
	memset(&stage_cfg, 0, sizeof(stage_cfg));
	memset(active_lms, 0, sizeof(active_lms));

	_dpu_crtc_blend_setup_mixer(crtc, dpu_crtc, mixer, stage_cfg, dim_stage, optical);

	for (i = 0; i < cstate->num_mixers; i++) {
		ctl = mixer[i].lm_ctl;
		lm = mixer[i].hw_lm;

		if (dim_stage != DPU_STAGE_BASE) {
			const struct drm_rect *bounds = &cstate->lm_bounds[i];

			lm->ops.setup_dim_layer(lm, dim_stage, drm_rect_width(bounds),
						drm_rect_height(bounds),
						dim_alpha);
			mixer[i].mixer_op_mode |= BIT(dim_stage);
		}

		lm->ops.setup_alpha_out(lm, mixer[i].mixer_op_mode);

		/* stage config flush mask */
		ctl->ops.update_pending_flush_mixer(ctl,
			mixer[i].hw_lm->idx);

		set_bit(lm->idx, active_lms);
		if (ctl->ops.set_active_lms)
			ctl->ops.set_active_lms(ctl, active_lms);

		DRM_DEBUG_ATOMIC("lm %d, op_mode 0x%X, ctl %d\n",
			mixer[i].hw_lm->idx - LM_0,
			mixer[i].mixer_op_mode,
			ctl->idx - CTL_0);

		/*
		 * call dpu_hw_ctl_setup_blendstage() to blend layers per stage cfg.
		 * stage data is shared between PIPES_PER_STAGE pipes.
		 */
		if (ctl->ops.setup_blendstage)
			ctl->ops.setup_blendstage(ctl, mixer[i].hw_lm->idx,
				&stage_cfg[i / PIPES_PER_STAGE]);

		if (lm->ops.setup_blendstage)
			lm->ops.setup_blendstage(lm, mixer[i].hw_lm->idx,
				&stage_cfg[i / PIPES_PER_STAGE]);
	}
}

/**
 *  _dpu_crtc_complete_flip - signal pending page_flip events
 * Any pending vblank events are added to the vblank_event_list
 * so that the next vblank interrupt shall signal them.
 * However PAGE_FLIP events are not handled through the vblank_event_list.
 * This API signals any pending PAGE_FLIP events requested through
 * DRM_IOCTL_MODE_PAGE_FLIP and are cached in the dpu_crtc->event.
 * @crtc: Pointer to drm crtc structure
 * @error: Completion status for the pending out-fence
 */
static void _dpu_crtc_complete_flip(struct drm_crtc *crtc, int error)
{
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct drm_device *dev = crtc->dev;
	unsigned long flags;

	spin_lock_irqsave(&dev->event_lock, flags);
	if (dpu_crtc->event) {
		if (error && dpu_crtc->event->base.fence)
			dma_fence_set_error(dpu_crtc->event->base.fence, error);
		DRM_DEBUG_VBL("%s: send event: %p\n", dpu_crtc->name,
			      dpu_crtc->event);
		trace_dpu_crtc_complete_flip(DRMID(crtc));
		drm_crtc_send_vblank_event(crtc, dpu_crtc->event);
		dpu_crtc->event = NULL;
	}
	spin_unlock_irqrestore(&dev->event_lock, flags);
}

/**
 * dpu_crtc_get_intf_mode - get interface mode of the given crtc
 * @crtc: Pointert to crtc
 */
enum dpu_intf_mode dpu_crtc_get_intf_mode(struct drm_crtc *crtc)
{
	struct drm_encoder *encoder;

	/*
	 * TODO: This function is called from dpu debugfs and as part of atomic
	 * check. When called from debugfs, the crtc->mutex must be held to
	 * read crtc->state. However reading crtc->state from atomic check isn't
	 * allowed (unless you have a good reason, a big comment, and a deep
	 * understanding of how the atomic/modeset locks work (<- and this is
	 * probably not possible)). So we'll keep the WARN_ON here for now, but
	 * really we need to figure out a better way to track our operating mode
	 */
	WARN_ON(!drm_modeset_is_locked(&crtc->mutex));

	/* TODO: Returns the first INTF_MODE, could there be multiple values? */
	drm_for_each_encoder_mask(encoder, crtc->dev, crtc->state->encoder_mask)
		return dpu_encoder_get_intf_mode(encoder);

	return INTF_MODE_NONE;
}

/**
 * dpu_crtc_vblank_callback - called on vblank irq, issues completion events
 * @crtc: Pointer to drm crtc object
 */
void dpu_crtc_vblank_callback(struct drm_crtc *crtc)
{
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	ktime_t now = ktime_get();
	unsigned long flags;

	WRITE_ONCE(dpu_crtc->vblank_last_cb_time, now);

	/* keep statistics on vblank callback - with auto reset via debugfs */
	if (ktime_compare(dpu_crtc->vblank_cb_time, ktime_set(0, 0)) == 0)
		dpu_crtc->vblank_cb_time = now;
	else
		dpu_crtc->vblank_cb_count++;

	spin_lock_irqsave(&dpu_crtc->event_lock, flags);
	if (dpu_crtc->vsync_event_sf)
		sysfs_notify_dirent(dpu_crtc->vsync_event_sf);
	spin_unlock_irqrestore(&dpu_crtc->event_lock, flags);

	dpu_crtc_get_crc(crtc);

	frame_rtg_on_vblank(drm_mode_vrefresh(&crtc->mode));
	drm_crtc_handle_vblank(crtc);
	trace_dpu_crtc_vblank_cb(DRMID(crtc));
}

static void dpu_crtc_frame_event_work(struct kthread_work *work)
{
	struct dpu_crtc_frame_event *fevent = container_of(work,
			struct dpu_crtc_frame_event, work);
	struct drm_crtc *crtc = fevent->crtc;
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	unsigned long flags;
	bool frame_done = false;

	DPU_ATRACE_BEGIN("crtc_frame_event");

	DRM_DEBUG_ATOMIC("crtc%d event:%u ts:%lld\n", crtc->base.id, fevent->event,
			ktime_to_ns(fevent->ts));

	if (fevent->event & (DPU_ENCODER_FRAME_EVENT_DONE
				| DPU_ENCODER_FRAME_EVENT_ERROR
				| DPU_ENCODER_FRAME_EVENT_PANEL_DEAD)) {
		int pending = atomic_dec_if_positive(&dpu_crtc->frame_pending);

		/* Writeback and external displays cannot retire the panel splash. */
		if (pending >= 0 && fevent->event == (DPU_ENCODER_FRAME_EVENT_DONE |
						    DPU_ENCODER_FRAME_EVENT_PANEL_TX) &&
		    READ_ONCE(dpu_crtc->handoff_ready))
			msm_mdss_release_boot_handoff(crtc->dev->dev);

		if (!pending) {
			/* release bandwidth and other resources */
			trace_dpu_crtc_frame_event_done(DRMID(crtc),
							fevent->event);
			dpu_core_perf_crtc_release_bw(crtc);
		} else if (pending > 0) {
			trace_dpu_crtc_frame_event_more_pending(DRMID(crtc),
								fevent->event);
		}

		if (fevent->event & (DPU_ENCODER_FRAME_EVENT_DONE
					| DPU_ENCODER_FRAME_EVENT_ERROR))
			frame_done = true;
	}

	if (fevent->event & DPU_ENCODER_FRAME_EVENT_PANEL_DEAD)
		DPU_ERROR("crtc%d ts:%lld received panel dead event\n",
				crtc->base.id, ktime_to_ns(fevent->ts));

	if (frame_done)
		complete_all(&dpu_crtc->frame_done_comp);

	spin_lock_irqsave(&dpu_crtc->spin_lock, flags);
	list_add_tail(&fevent->list, &dpu_crtc->frame_event_list);
	spin_unlock_irqrestore(&dpu_crtc->spin_lock, flags);
	DPU_ATRACE_END("crtc_frame_event");
}

/**
 * dpu_crtc_frame_event_cb - crtc frame event callback API
 * @crtc: Pointer to crtc
 * @event: Event to process
 *
 * Encoder may call this for different events from different context - IRQ,
 * user thread, commit_thread, etc. Each event should be carefully reviewed and
 * should be processed in proper task context to avoid schedulin delay or
 * properly manage the irq context's bottom half processing.
 */
void dpu_crtc_frame_event_cb(struct drm_crtc *crtc, u32 event)
{
	struct dpu_crtc *dpu_crtc;
	struct msm_drm_private *priv;
	struct dpu_crtc_frame_event *fevent;
	unsigned long flags;
	u32 crtc_id;

	/* Nothing to do on idle event */
	if (event & DPU_ENCODER_FRAME_EVENT_IDLE)
		return;

	dpu_crtc = to_dpu_crtc(crtc);
	priv = crtc->dev->dev_private;
	crtc_id = drm_crtc_index(crtc);

	trace_dpu_crtc_frame_event_cb(DRMID(crtc), event);

	spin_lock_irqsave(&dpu_crtc->spin_lock, flags);
	fevent = list_first_entry_or_null(&dpu_crtc->frame_event_list,
			struct dpu_crtc_frame_event, list);
	if (fevent)
		list_del_init(&fevent->list);
	spin_unlock_irqrestore(&dpu_crtc->spin_lock, flags);

	if (!fevent) {
		DRM_ERROR_RATELIMITED("crtc%d event %d overflow\n", crtc->base.id, event);
		return;
	}

	fevent->event = event;
	fevent->crtc = crtc;
	fevent->ts = ktime_get();
	kthread_queue_work(priv->kms->event_thread[crtc_id].worker, &fevent->work);
}

/**
 * dpu_crtc_complete_commit - callback signalling completion of current commit
 * @crtc: Pointer to drm crtc object
 */
void dpu_crtc_complete_commit(struct drm_crtc *crtc)
{
	trace_dpu_crtc_complete_commit(DRMID(crtc));
	dpu_core_perf_crtc_update(crtc, 0);
	_dpu_crtc_complete_flip(crtc, 0);
}

static int _dpu_crtc_check_and_setup_lm_bounds(struct drm_crtc *crtc,
		struct drm_crtc_state *state)
{
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(state);
	struct drm_display_mode *adj_mode = &state->adjusted_mode;
	u32 crtc_split_width = adj_mode->hdisplay / cstate->num_mixers;
	struct dpu_kms *dpu_kms = _dpu_crtc_get_kms(crtc);
	int i;

	/* if we cannot merge 2 LMs (no 3d mux) better to fail earlier
	 * before even checking the width after the split
	 */
	if (!dpu_kms->catalog->caps->has_3d_merge &&
	    adj_mode->hdisplay > dpu_kms->catalog->caps->max_mixer_width)
		return -E2BIG;

	for (i = 0; i < cstate->num_mixers; i++) {
		struct drm_rect *r = &cstate->lm_bounds[i];
		r->x1 = crtc_split_width * i;
		r->y1 = 0;
		r->x2 = r->x1 + crtc_split_width;
		r->y2 = adj_mode->vdisplay;

		trace_dpu_crtc_setup_lm_bounds(DRMID(crtc), i, r);

		if (drm_rect_width(r) > dpu_kms->catalog->caps->max_mixer_width)
			return -E2BIG;
	}

	return 0;
}

/* SDE_DSPP_PCC_V4 uses the arm64 drm_msm_pcc layout, including tail padding. */
struct dpu_sde_pcc {
	u64 flags;
	struct {
		u32 c, r, g, b, rg, gb, rb, rgb;
	} channel[3];
	struct {
		u32 rr, gg, bb;
	} square[3];
	u32 padding;
};

static_assert(sizeof(struct dpu_sde_pcc) == 144);

static_assert(sizeof(struct dpu_hw_gc_lut) == 6152);

static const struct {
	const char *name;
	size_t size;
} dpu_sde_colors[DPU_SDE_COLOR_COUNT] = {
	[DPU_SDE_PCC] = { "SDE_DSPP_PCC_V4", sizeof(struct dpu_sde_pcc) },
	[DPU_SDE_GC] = { "SDE_DSPP_GC_V1", sizeof(struct dpu_hw_gc_lut) },
	[DPU_SDE_IGC] = { "SDE_DSPP_IGC_V3", sizeof(struct dpu_sde_igc) },
	[DPU_SDE_GAMUT] = { "SDE_DSPP_GAMUT_V4", sizeof(struct dpu_sde_gamut) },
	[DPU_SDE_PA_BASE + DPU_SDE_PA_HSIC] = {
		"SDE_DSPP_PA_HSIC_V1", sizeof(struct dpu_sde_hsic)
	},
	[DPU_SDE_PA_BASE + DPU_SDE_PA_SKIN] = {
		"SDE_DSPP_PA_MEMCOL_SKIN_V1", sizeof(struct dpu_sde_memcol)
	},
	[DPU_SDE_PA_BASE + DPU_SDE_PA_SKY] = {
		"SDE_DSPP_PA_MEMCOL_SKY_V1", sizeof(struct dpu_sde_memcol)
	},
	[DPU_SDE_PA_BASE + DPU_SDE_PA_FOLIAGE] = {
		"SDE_DSPP_PA_MEMCOL_FOLIAGE_V1", sizeof(struct dpu_sde_memcol)
	},
	[DPU_SDE_PA_BASE + DPU_SDE_PA_PROT] = {
		"SDE_DSPP_PA_MEMCOL_PROT_V1", sizeof(struct dpu_sde_memcol)
	},
	[DPU_SDE_PA_BASE + DPU_SDE_PA_SIXZONE] = {
		"SDE_DSPP_PA_SIXZONE_V1", sizeof(struct dpu_sde_sixzone)
	},
	[DPU_SDE_DITHER] = { "SDE_DSPP_PA_DITHER_V1", sizeof(struct dpu_sde_pa_dither) },
	[DPU_SDE_VLUT] = { "SDE_DSPP_VLUT_V1", sizeof(struct dpu_sde_vlut) },
};

static void *dpu_crtc_sde_data(const struct dpu_crtc_state *cstate,
			       enum dpu_sde_color index)
{
	const struct drm_property_blob *blob = cstate->legacy_color[index];

	return blob ? blob->data : NULL;
}

static bool dpu_crtc_has_sde_color(const struct dpu_crtc_state *cstate)
{
	for (unsigned int i = 0; i < DPU_SDE_COLOR_COUNT; i++)
		if (cstate->legacy_color[i])
			return true;

	return false;
}

static int dpu_crtc_check_sde_color(const struct dpu_crtc_state *cstate)
{
	const struct dpu_sde_pcc *pcc = dpu_crtc_sde_data(cstate, DPU_SDE_PCC);
	const struct dpu_hw_gc_lut *gc = dpu_crtc_sde_data(cstate, DPU_SDE_GC);
	const struct dpu_sde_igc *igc = dpu_crtc_sde_data(cstate, DPU_SDE_IGC);

	if ((pcc && cstate->base.ctm) || (gc && cstate->base.gamma_lut))
		return -EINVAL;
	if ((pcc && pcc->flags) || (gc && gc->flags & ~(u64)PGC_8B_ROUND) ||
	    (igc && igc->flags & ~DPU_SDE_IGC_DITHER_ENABLE))
		return -EOPNOTSUPP;

	for (unsigned int i = 0; i < DPU_SDE_PA_COUNT; i++) {
		const void *data = dpu_crtc_sde_data(cstate, DPU_SDE_PA_BASE + i);
		int ret;

		if (!data)
			continue;
		ret = dpu_sm8150_pa_validate(i, data);
		if (ret)
			return ret;
	}

	return dpu_sde_gamut_validate(dpu_crtc_sde_data(cstate, DPU_SDE_GAMUT));
}

static u32 dpu_crtc_scale_sde_pcc(u32 value, u16 gain)
{
	s64 coefficient = sign_extend32(value, 17);

	return div_s64(coefficient * gain, MSM_DPU_PCC_IDENTITY) & GENMASK(17, 0);
}

static void dpu_crtc_load_sde_pcc(const struct dpu_sde_pcc *pcc,
				  struct msm_dpu_dc_dimming dc, struct dpu_hw_pcc_cfg *cfg)
{
	struct dpu_hw_pcc_coeff *linear[] = { &cfg->r, &cfg->g, &cfg->b };
	const u16 gains[] = { dc.r_pcc, dc.g_pcc, dc.b_pcc };
	unsigned int i;

	/* Scale all terms of each output polynomial by the same DC gain. */
	for (i = 0; i < ARRAY_SIZE(linear); i++) {
		u16 gain = dc.enable ? gains[i] : MSM_DPU_PCC_IDENTITY;

		linear[i]->r = dpu_crtc_scale_sde_pcc(pcc->channel[i].r, gain);
		linear[i]->g = dpu_crtc_scale_sde_pcc(pcc->channel[i].g, gain);
		linear[i]->b = dpu_crtc_scale_sde_pcc(pcc->channel[i].b, gain);
		cfg->extra[0][i] = dpu_crtc_scale_sde_pcc(pcc->channel[i].c, gain);
		cfg->extra[1][i] = dpu_crtc_scale_sde_pcc(pcc->channel[i].rg, gain);
		cfg->extra[2][i] = dpu_crtc_scale_sde_pcc(pcc->channel[i].rb, gain);
		cfg->extra[3][i] = dpu_crtc_scale_sde_pcc(pcc->channel[i].gb, gain);
		cfg->extra[4][i] = dpu_crtc_scale_sde_pcc(pcc->channel[i].rgb, gain);
		cfg->extra[5][i] = dpu_crtc_scale_sde_pcc(pcc->square[i].rr, gain);
		cfg->extra[6][i] = dpu_crtc_scale_sde_pcc(pcc->square[i].gg, gain);
		cfg->extra[7][i] = dpu_crtc_scale_sde_pcc(pcc->square[i].bb, gain);
	}
}

static u32 _dpu_crtc_scale_ctm_pcc(u64 ctm_val, u16 gain)
{
	u64 sign = ctm_val & BIT_ULL(63);
	u64 mag = ctm_val & ~BIT_ULL(63);

	/* Apply DC gain before saturating to the signed 18-bit PCC field. */
	mag = mul_u64_u32_shr(mag, gain, 15);

	return drm_color_ctm_s31_32_to_qm_n(sign | mag, 3, 15) & GENMASK(17, 0);
}

static void _dpu_crtc_get_pcc_coeff(struct drm_crtc_state *state,
				    struct msm_dpu_dc_dimming dc,
				    struct dpu_hw_pcc_cfg *cfg)
{
	const struct dpu_crtc_state *cstate = to_dpu_crtc_state(state);
	const struct dpu_sde_pcc *pcc = dpu_crtc_sde_data(cstate, DPU_SDE_PCC);
	struct drm_color_ctm *ctm;
	u16 r_gain = dc.enable ? dc.r_pcc : MSM_DPU_PCC_IDENTITY;
	u16 g_gain = dc.enable ? dc.g_pcc : MSM_DPU_PCC_IDENTITY;
	u16 b_gain = dc.enable ? dc.b_pcc : MSM_DPU_PCC_IDENTITY;

	memset(cfg, 0, sizeof(*cfg));
	cfg->extended = !!_dpu_crtc_get_kms(state->crtc)->legacy_color[DPU_SDE_PCC];
	if (pcc) {
		dpu_crtc_load_sde_pcc(pcc, dc, cfg);
		return;
	}

	if (!state->ctm) {
		cfg->r.r = r_gain;
		cfg->g.g = g_gain;
		cfg->b.b = b_gain;
		return;
	}

	ctm = (struct drm_color_ctm *)state->ctm->data;
	if (!ctm)
		return;

	/* Each CTM row drives one output channel and its DC gain. */
	cfg->r.r = _dpu_crtc_scale_ctm_pcc(ctm->matrix[0], r_gain);
	cfg->r.g = _dpu_crtc_scale_ctm_pcc(ctm->matrix[1], r_gain);
	cfg->r.b = _dpu_crtc_scale_ctm_pcc(ctm->matrix[2], r_gain);

	cfg->g.r = _dpu_crtc_scale_ctm_pcc(ctm->matrix[3], g_gain);
	cfg->g.g = _dpu_crtc_scale_ctm_pcc(ctm->matrix[4], g_gain);
	cfg->g.b = _dpu_crtc_scale_ctm_pcc(ctm->matrix[5], g_gain);

	cfg->b.r = _dpu_crtc_scale_ctm_pcc(ctm->matrix[6], b_gain);
	cfg->b.g = _dpu_crtc_scale_ctm_pcc(ctm->matrix[7], b_gain);
	cfg->b.b = _dpu_crtc_scale_ctm_pcc(ctm->matrix[8], b_gain);
}

static void _dpu_crtc_get_gc_lut(struct drm_crtc_state *state,
		struct dpu_hw_gc_lut *gc_lut)
{
	struct drm_color_lut *lut;
	int i;
	u32 val_even, val_odd;

	lut = (struct drm_color_lut *)state->gamma_lut->data;

	if (!lut)
		return;

	/* Pack 1024 10-bit entries in 512 32-bit registers */
	for (i = 0; i < PGC_TBL_LEN; i++) {
		val_even = drm_color_lut_extract(lut[i * 2].green, 10);
		val_odd = drm_color_lut_extract(lut[i * 2 + 1].green, 10);
		gc_lut->c0[i] = val_even | (val_odd << 16);
		val_even = drm_color_lut_extract(lut[i * 2].blue, 10);
		val_odd = drm_color_lut_extract(lut[i * 2 + 1].blue, 10);
		gc_lut->c1[i] = val_even | (val_odd << 16);
		val_even = drm_color_lut_extract(lut[i * 2].red, 10);
		val_odd = drm_color_lut_extract(lut[i * 2 + 1].red, 10);
		gc_lut->c2[i] = val_even | (val_odd << 16);
	}

	/* Disable 8-bit rounding mode */
	gc_lut->flags = 0;
}

static void dpu_crtc_program_pcc(struct drm_crtc *crtc,
				 struct msm_dpu_dc_dimming dc)
{
	struct drm_crtc_state *state = crtc->state;
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(state);
	struct dpu_crtc_mixer *mixer = cstate->mixers;
	struct dpu_hw_pcc_cfg cfg;
	bool enable_pcc = state->ctm || cstate->legacy_color[DPU_SDE_PCC] || dc.enable;
	int i;

	if (enable_pcc)
		_dpu_crtc_get_pcc_coeff(state, dc, &cfg);

	for (i = 0; i < cstate->num_mixers; i++) {
		struct dpu_hw_ctl *ctl = mixer[i].lm_ctl;
		struct dpu_hw_dspp *dspp = mixer[i].hw_dspp;

		if (!dspp || !dspp->ops.setup_pcc)
			continue;

		dspp->ops.setup_pcc(dspp, enable_pcc ? &cfg : NULL);

		/* stage config flush mask */
		ctl->ops.update_pending_flush_dspp(ctl,
			mixer[i].hw_dspp->idx, DPU_DSPP_PCC);
	}

	dpu_crtc->applied_dc_pcc = dc;
}

static void dpu_crtc_program_pa(struct dpu_hw_dspp *dspp, struct dpu_hw_ctl *ctl,
				const struct dpu_crtc_state *old,
				const struct dpu_crtc_state *cstate, bool modeset)
{
	for (unsigned int i = DPU_SDE_PA_BASE; i < DPU_SDE_COLOR_COUNT; i++) {
		const void *data = dpu_crtc_sde_data(cstate, i);

		if (old->legacy_color[i] == cstate->legacy_color[i] && (!modeset || !data))
			continue;

		if (i == DPU_SDE_DITHER)
			dpu_sm8150_setup_pa_dither(dspp, data);
		else if (i == DPU_SDE_VLUT)
			dpu_sm8150_setup_vlut(dspp, ctl, data);
		else
			dpu_sm8150_setup_pa(dspp, i - DPU_SDE_PA_BASE, data);
	}
}

static u32 dpu_crtc_scale_gc_entry(u32 packed, u16 gain)
{
	u32 even = packed & GENMASK(9, 0);
	u32 odd = (packed >> 16) & GENMASK(9, 0);

	even = min_t(u32, (even * gain + (MSM_DPU_PCC_IDENTITY >> 1)) >> 15,
		     GENMASK(9, 0));
	odd = min_t(u32, (odd * gain + (MSM_DPU_PCC_IDENTITY >> 1)) >> 15,
		    GENMASK(9, 0));

	return even | (odd << 16);
}

static void dpu_crtc_scale_gc_lut(struct dpu_hw_gc_lut *dst,
				  const struct dpu_hw_gc_lut *src,
				  struct msm_dpu_dc_dimming dc)
{
	unsigned int i;

	/*
	 * DSPP GC channel order matches hardware ports: c0=green, c1=blue,
	 * c2=red. Clear 8-bit rounding so PingPong dither keeps 10-bit input.
	 */
	dst->flags = src->flags & ~(u64)PGC_8B_ROUND;
	for (i = 0; i < PGC_TBL_LEN; i++) {
		dst->c0[i] = dpu_crtc_scale_gc_entry(src->c0[i], dc.g_pcc);
		dst->c1[i] = dpu_crtc_scale_gc_entry(src->c1[i], dc.b_pcc);
		dst->c2[i] = dpu_crtc_scale_gc_entry(src->c2[i], dc.r_pcc);
	}
}

static bool dpu_crtc_dc_uses_gc(const struct drm_crtc_state *state)
{
	const struct dpu_crtc_state *cstate = to_dpu_crtc_state(state);

	if (!state->gamma_lut && !cstate->legacy_color[DPU_SDE_GC])
		return false;
	if (!cstate->num_mixers || !cstate->mixers[0].hw_dspp ||
	    !cstate->mixers[0].hw_dspp->ops.setup_gc)
		return false;

	return true;
}

u8 dpu_crtc_get_dither_mode(struct drm_crtc *crtc)
{
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);
	struct drm_crtc_state *state = crtc->state;
	const struct dpu_crtc_state *cstate;
	bool pa_dither, want;
	u16 min_pcc;

	if (!state)
		return READ_ONCE(kms->dither_enabled) ? 1 : 0;

	cstate = to_dpu_crtc_state(state);
	pa_dither = !!dpu_crtc_sde_data(cstate, DPU_SDE_DITHER);
	want = (READ_ONCE(kms->dither_enabled) ||
		cstate->dc_dimming.enable) && !pa_dither;
	if (!want)
		return 0;

	if (cstate->dc_dimming.enable &&
	    drm_mode_vrefresh(&state->adjusted_mode) >= 90) {
		min_pcc = min3(cstate->dc_dimming.r_pcc,
			       cstate->dc_dimming.g_pcc,
			       cstate->dc_dimming.b_pcc);
		if (min_pcc < (MSM_DPU_PCC_IDENTITY >> 2))
			return 2;
	}

	return 1;
}

static void _dpu_crtc_setup_cp_blocks(struct drm_crtc *crtc,
				      struct drm_crtc_state *old_state)
{
	const struct dpu_crtc_state *old = to_dpu_crtc_state(old_state);
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);
	struct drm_crtc_state *state = crtc->state;
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(crtc->state);
	struct dpu_crtc_mixer *mixer = cstate->mixers;
	const struct dpu_hw_gc_lut *sde_gc;
	struct dpu_hw_gc_lut *gc_lut = NULL;
	struct dpu_hw_ctl *ctl;
	struct dpu_hw_dspp *dspp;
	bool modeset = drm_atomic_crtc_needs_modeset(state);
	bool cp_changed = state->color_mgmt_changed || modeset;
	bool dc_on_gc = cstate->dc_dimming.enable && dpu_crtc_dc_uses_gc(state);
	struct msm_dpu_dc_dimming pcc_dc = dc_on_gc ?
		(struct msm_dpu_dc_dimming){} : cstate->dc_dimming;
	struct msm_dpu_dc_dimming gc_dc = dc_on_gc ?
		cstate->dc_dimming : (struct msm_dpu_dc_dimming){};
	bool pcc_changed = cp_changed ||
			   !msm_dpu_dc_dimming_equal(dpu_crtc->applied_dc_pcc,
						     pcc_dc);
	bool gc_dc_changed = !msm_dpu_dc_dimming_equal(dpu_crtc->applied_dc_gc,
						       gc_dc);
	bool set_igc, set_gamut, set_gc;
	int i;

	if (pcc_changed)
		dpu_crtc_program_pcc(crtc, pcc_dc);

	if (!cp_changed && !gc_dc_changed)
		return;

	/* Avoid reloading thousands of LUT entries on a matrix update. */
	set_igc = cp_changed &&
		  (modeset || old->legacy_color[DPU_SDE_IGC] != cstate->legacy_color[DPU_SDE_IGC]);
	set_gamut = cp_changed &&
		    (modeset ||
		     old->legacy_color[DPU_SDE_GAMUT] != cstate->legacy_color[DPU_SDE_GAMUT]);
	set_gc = (!kms->legacy_color[DPU_SDE_GC] && cp_changed) || modeset ||
		 old_state->gamma_lut != state->gamma_lut ||
		 old->legacy_color[DPU_SDE_GC] != cstate->legacy_color[DPU_SDE_GC] ||
		 gc_dc_changed;

	sde_gc = dpu_crtc_sde_data(cstate, DPU_SDE_GC);
	if (set_gc) {
		if (state->gamma_lut) {
			gc_lut = &dpu_crtc->gc_lut;
			memset(gc_lut, 0, sizeof(*gc_lut));
			_dpu_crtc_get_gc_lut(state, gc_lut);
			if (gc_dc.enable)
				dpu_crtc_scale_gc_lut(gc_lut, gc_lut, gc_dc);
		} else if (sde_gc) {
			if (gc_dc.enable) {
				gc_lut = &dpu_crtc->gc_lut;
				dpu_crtc_scale_gc_lut(gc_lut, sde_gc, gc_dc);
			} else {
				gc_lut = (struct dpu_hw_gc_lut *)sde_gc;
			}
		}
	}

	for (i = 0; i < cstate->num_mixers; i++) {
		ctl = mixer[i].lm_ctl;
		dspp = mixer[i].hw_dspp;

		if (!dspp)
			continue;

		/* SM8150 latches all DSPP sub-blocks with the PCC flush above. */
		if (kms->legacy_color[DPU_SDE_IGC] && set_igc)
			dpu_sm8150_setup_igc(dspp, kms->mmio,
					     dpu_crtc_sde_data(cstate, DPU_SDE_IGC));
		if (kms->legacy_color[DPU_SDE_GAMUT] && set_gamut)
			dpu_sm8150_setup_gamut(dspp, dpu_crtc_sde_data(cstate, DPU_SDE_GAMUT));

		if (cp_changed && kms->legacy_color[DPU_SDE_PA_BASE])
			dpu_crtc_program_pa(dspp, ctl, old, cstate, modeset);

		if (dspp->ops.setup_gc && set_gc) {
			dspp->ops.setup_gc(dspp, gc_lut);

			/* stage config flush mask */
			ctl->ops.update_pending_flush_dspp(ctl,
				mixer[i].hw_dspp->idx, DPU_DSPP_GC);
		}
	}

	if (set_gc)
		dpu_crtc->applied_dc_gc = gc_dc;
}

static void dpu_crtc_sync_fingerprint_active(struct dpu_kms *kms,
					     const struct dpu_crtc_state *cstate)
{
	bool dim = cstate->fingerprint_request == DPU_FINGERPRINT_DIM_NORMAL ||
		   cstate->fingerprint_request == DPU_FINGERPRINT_DIM_DOZE;

	WRITE_ONCE(kms->fingerprint_dim_active, dim);
	WRITE_ONCE(kms->fingerprint_doze_active,
		   cstate->fingerprint_request == DPU_FINGERPRINT_DIM_DOZE);
	WRITE_ONCE(kms->fingerprint_press_active,
		   cstate->fingerprint_press_requested);
}

static void dpu_crtc_atomic_begin(struct drm_crtc *crtc,
		struct drm_atomic_commit *state)
{
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(crtc->state);
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);
	struct drm_encoder *encoder;

	if (!crtc->state->enable) {
		DRM_DEBUG_ATOMIC("crtc%d -> enable %d, skip atomic_begin\n",
				crtc->base.id, crtc->state->enable);
		return;
	}

	DRM_DEBUG_ATOMIC("crtc%d\n", crtc->base.id);

	_dpu_crtc_check_and_setup_lm_bounds(crtc, crtc->state);

	if (kms->legacy_input_fence)
		cstate->input_fence_deadline = jiffies + DPU_SDE_INPUT_FENCE_TIMEOUT;

	/* encoder will trigger pending mask now */
	drm_for_each_encoder_mask(encoder, crtc->dev, crtc->state->encoder_mask)
		dpu_encoder_trigger_kickoff_pending(encoder);

	/*
	 * If no mixers have been allocated in dpu_crtc_atomic_check(),
	 * it means we are trying to flush a CRTC whose state is disabled:
	 * nothing else needs to be done.
	 */
	if (unlikely(!cstate->num_mixers))
		return;

	if (kms->plane_cust) {
		struct drm_connector *fp_conn = READ_ONCE(kms->fingerprint_connector);

		if (fp_conn &&
		    (crtc->state->connector_mask & drm_connector_mask(fp_conn)))
			dpu_crtc_sync_fingerprint_active(kms, cstate);
	}

	if (cstate->fingerprint_dim_stage != DPU_STAGE_BASE)
		_dpu_crtc_blend_setup(crtc, cstate->fingerprint_dim_stage,
				      cstate->fingerprint_dim_alpha, true);
	else
		_dpu_crtc_blend_setup(crtc, DPU_STAGE_BASE, 0, false);

	_dpu_crtc_setup_cp_blocks(crtc, drm_atomic_get_old_crtc_state(state, crtc));

	{
		u8 dither_mode = dpu_crtc_get_dither_mode(crtc);

		if (drm_atomic_crtc_needs_modeset(crtc->state) ||
		    dpu_crtc->applied_dc_dither != dither_mode) {
			dpu_crtc->applied_dc_dither = dither_mode;
			drm_for_each_encoder_mask(encoder, crtc->dev,
						  crtc->state->encoder_mask)
				dpu_encoder_set_dither(encoder, dither_mode > 0,
						       dither_mode > 1);
		}
	}

	/*
	 * PP_DONE irq is only used by command mode for now.
	 * It is better to request pending before FLUSH and START trigger
	 * to make sure no pp_done irq missed.
	 * This is safe because no pp_done will happen before SW trigger
	 * in command mode.
	 */
}

static atomic64_t dpu_primary_roi_gen = ATOMIC64_INIT(0);
static atomic_t dpu_primary_roi_sec = ATOMIC_INIT(0);

static bool dpu_crtc_has_only_internal_output(struct drm_crtc_state *crtc_state);

void oneplus_sm8150_dpu_read_roi_state(u64 *roi_gen, bool *roi_sec)
{
	*roi_gen = atomic64_read(&dpu_primary_roi_gen);
	*roi_sec = !!atomic_read(&dpu_primary_roi_sec);
}
EXPORT_SYMBOL_GPL(oneplus_sm8150_dpu_read_roi_state);

static bool dpu_crtc_is_primary_dsi(struct drm_crtc *crtc)
{
	struct dpu_kms *dpu_kms = _dpu_crtc_get_kms(crtc);
	struct drm_connector *panel_conn = READ_ONCE(dpu_kms->panel_connector);

	if (panel_conn)
		return !!(crtc->state->connector_mask &
			  drm_connector_mask(panel_conn));

	return dpu_crtc_has_only_internal_output(crtc->state);
}

static void dpu_crtc_update_roi_state(struct drm_crtc *crtc)
{
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct drm_plane *plane;
	u64 sig = 0xcbf29ce484222325ULL;
	bool sec = false;

	if (!dpu_crtc_is_primary_dsi(crtc))
		return;

	drm_atomic_crtc_for_each_plane(plane, crtc) {
		const struct drm_plane_state *pstate = plane->state;
		const struct dpu_plane_state *dpu_pstate;
		u64 tuple[6];
		unsigned int i;

		if (!pstate || !pstate->visible)
			continue;

		dpu_pstate = to_dpu_plane_state(pstate);
		if (dpu_pstate->protected_scanout ||
		    (pstate->fb && msm_framebuffer_is_protected(pstate->fb)))
			sec = true;

		tuple[0] = ((u64)plane->base.id << 32) |
			   (pstate->fb ? pstate->fb->base.id : 0);
		tuple[1] = ((u64)(u32)pstate->crtc_x << 32) |
			   (u32)pstate->crtc_y;
		tuple[2] = ((u64)pstate->crtc_w << 32) | pstate->crtc_h;
		tuple[3] = ((u64)pstate->src_x << 32) | pstate->src_y;
		tuple[4] = ((u64)pstate->src_w << 32) | pstate->src_h;
		tuple[5] = ((u64)pstate->alpha << 32) | pstate->normalized_zpos;

		for (i = 0; i < ARRAY_SIZE(tuple); i++) {
			sig ^= tuple[i];
			sig *= 0x100000001b3ULL;
		}
	}

	atomic_set(&dpu_primary_roi_sec, sec ? 1 : 0);
	if (!dpu_crtc->roi_sig_valid || dpu_crtc->roi_sig != sig) {
		dpu_crtc->roi_sig = sig;
		dpu_crtc->roi_sig_valid = true;
		atomic64_inc(&dpu_primary_roi_gen);
	}
}

static void dpu_crtc_atomic_flush(struct drm_crtc *crtc,
		struct drm_atomic_commit *state)
{
	struct dpu_crtc *dpu_crtc;
	struct drm_device *dev;
	struct drm_plane *plane;
	struct msm_drm_private *priv;
	unsigned long flags;
	struct dpu_crtc_state *cstate;
	int ret;

	if (!crtc->state->enable) {
		DRM_DEBUG_ATOMIC("crtc%d -> enable %d, skip atomic_flush\n",
				crtc->base.id, crtc->state->enable);
		return;
	}

	DRM_DEBUG_ATOMIC("crtc%d\n", crtc->base.id);

	dpu_crtc = to_dpu_crtc(crtc);
	cstate = to_dpu_crtc_state(crtc->state);
	dev = crtc->dev;
	priv = dev->dev_private;

	if (crtc->index >= ARRAY_SIZE(priv->kms->event_thread)) {
		DPU_ERROR("invalid crtc index[%d]\n", crtc->index);
		return;
	}

	WARN_ON(dpu_crtc->event);
	spin_lock_irqsave(&dev->event_lock, flags);
	dpu_crtc->event = crtc->state->event;
	crtc->state->event = NULL;
	spin_unlock_irqrestore(&dev->event_lock, flags);

	/*
	 * If no mixers has been allocated in dpu_crtc_atomic_check(),
	 * it means we are trying to flush a CRTC whose state is disabled:
	 * nothing else needs to be done.
	 */
	if (unlikely(!cstate->num_mixers))
		return;

	/* update performance setting before crtc kickoff */
	ret = dpu_core_perf_crtc_update(crtc, 1);
	WRITE_ONCE(dpu_crtc->handoff_ready, !ret && crtc->legacy_output_fence_property);

	/*
	 * Final plane updates: Give each plane a chance to complete all
	 *                      required writes/flushing before crtc's "flush
	 *                      everything" call below.
	 */
	drm_atomic_crtc_for_each_plane(plane, crtc) {
		if (dpu_crtc->smmu_state.transition_error)
			dpu_plane_set_error(plane, true);
		dpu_plane_flush(plane);
	}

	dpu_crtc_update_roi_state(crtc);

	/* Kickoff will be scheduled by outer layer */
}

/**
 * dpu_crtc_destroy_state - state destroy hook
 * @crtc: drm CRTC
 * @state: CRTC state object to release
 */
static void dpu_crtc_destroy_state(struct drm_crtc *crtc,
		struct drm_crtc_state *state)
{
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(state);

	DRM_DEBUG_ATOMIC("crtc%d\n", crtc->base.id);

	for (unsigned int i = 0; i < DPU_SDE_COLOR_COUNT; i++)
		drm_property_blob_put(cstate->legacy_color[i]);
	__drm_atomic_helper_crtc_destroy_state(state);

	if (dpu_crtc_state_cache)
		kmem_cache_free(dpu_crtc_state_cache, cstate);
	else
		kfree(cstate);
}

static int _dpu_crtc_wait_for_frame_done(struct drm_crtc *crtc)
{
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	int ret, rc = 0;

	if (!atomic_read(&dpu_crtc->frame_pending)) {
		DRM_DEBUG_ATOMIC("no frames pending\n");
		return 0;
	}

	DPU_ATRACE_BEGIN("frame done completion wait");
	ret = wait_for_completion_timeout(&dpu_crtc->frame_done_comp,
			msecs_to_jiffies(DPU_CRTC_FRAME_DONE_TIMEOUT_MS));
	if (!ret) {
		DRM_ERROR("frame done wait timed out, ret:%d\n", ret);
		rc = -ETIMEDOUT;
	}
	DPU_ATRACE_END("frame done completion wait");

	return rc;
}

static enum msm_dpu_panel_power_state
dpu_crtc_legacy_lp_to_panel_power(enum drm_connector_legacy_lp_mode lp_mode)
{
	switch (lp_mode) {
	case DRM_CONNECTOR_LEGACY_LP_DOZE:
		return MSM_DPU_PANEL_DOZE_LP1;
	case DRM_CONNECTOR_LEGACY_LP_DOZE_SUSPEND:
		return MSM_DPU_PANEL_DOZE_LP2;
	case DRM_CONNECTOR_LEGACY_LP_OFF:
		return MSM_DPU_PANEL_OFF;
	default:
		return MSM_DPU_PANEL_ON;
	}
}

static int dpu_crtc_prepare_dc_dimming(struct drm_crtc *crtc)
{
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(crtc->state);
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);
	int ret;

	guard(mutex)(&kms->fingerprint_lock);
	if (!kms->dc_connector || kms->dc_connector->state->crtc != crtc)
		return 0;

	ret = kms->dc_ops->prepare(kms->dc_data, cstate->dc_dimming);
	if (ret < 0) {
		WRITE_ONCE(cstate->dc_result, ret);
		dpu_crtc_program_pcc(crtc, (struct msm_dpu_dc_dimming){ .enable = true });
	}

	return ret;
}

static void dpu_crtc_begin_frame(struct dpu_crtc *dpu_crtc, int events)
{
	struct drm_crtc *crtc = &dpu_crtc->base;
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);

	reinit_completion(&dpu_crtc->frame_done_comp);
	/* Keep a vote across completion of the previous in-flight frame. */
	atomic_inc(&kms->bandwidth_ref);
	if (atomic_add_return(events, &dpu_crtc->frame_pending) == events) {
		DRM_DEBUG_ATOMIC("crtc%d first commit\n", crtc->base.id);
	} else {
		atomic_dec(&kms->bandwidth_ref);
		DRM_DEBUG_ATOMIC("crtc%d commit\n", crtc->base.id);
	}
	dpu_crtc->play_count++;
}

static int dpu_crtc_kickoff_clone_mode(struct drm_crtc *crtc)
{
	struct drm_encoder *encoder;
	struct drm_encoder *rt_encoder = NULL, *wb_encoder = NULL;
	struct dpu_kms *dpu_kms = _dpu_crtc_get_kms(crtc);

	/* Find encoder for real time display */
	drm_for_each_encoder_mask(encoder, crtc->dev,
				  crtc->state->encoder_mask) {
		if (encoder->encoder_type == DRM_MODE_ENCODER_VIRTUAL)
			wb_encoder = encoder;
		else
			rt_encoder = encoder;
	}

	if (!rt_encoder || !wb_encoder) {
		DRM_DEBUG_ATOMIC("real time or wb encoder not found\n");
		return -EINVAL;
	}

	dpu_encoder_prepare_for_kickoff(wb_encoder);
	dpu_encoder_prepare_for_kickoff(rt_encoder);

	if (dpu_kms->plane_cust)
		dpu_crtc_prepare_dc_dimming(crtc);
	dpu_vbif_clear_errors(dpu_kms);

	dpu_crtc_begin_frame(to_dpu_crtc(crtc), 2);
	/*
	 * Kickoff real time encoder last as it's the encoder that
	 * will do the flush
	 */
	dpu_encoder_kickoff(wb_encoder);
	dpu_encoder_kickoff(rt_encoder);

	/* Don't start frame done timers until the kickoffs have finished */
	dpu_encoder_start_frame_done_timer(wb_encoder);
	dpu_encoder_start_frame_done_timer(rt_encoder);

	return 0;
}

static int dpu_crtc_fingerprint_hbm_off(struct dpu_kms *kms, struct drm_crtc *crtc,
					enum msm_dpu_fingerprint_scene scene, bool wait)
{
	int ret;

	lockdep_assert_held(&kms->fingerprint_lock);
	if (kms->fingerprint_owner != crtc)
		return 0;

	ret = kms->fingerprint_ops->set_hbm(kms->fingerprint_data, scene, false);
	if (!wait || ret) {
		kms->fingerprint_ops->report_ready(kms->fingerprint_data, false);
		kms->fingerprint_ready = false;
	}
	if (!ret)
		kms->fingerprint_owner = NULL;
	return ret;
}

/* A true return indicates that the tracked transfer already started scanout. */
static bool dpu_crtc_kickoff_fingerprint(struct drm_crtc *crtc,
					 struct drm_encoder *encoder)
{
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(crtc->state);
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);
	enum msm_dpu_fingerprint_scene scene = cstate->fingerprint_doze ?
		MSM_DPU_FINGERPRINT_DOZE : MSM_DPU_FINGERPRINT_NORMAL;
	struct drm_connector *connector;
	int ret;

	guard(mutex)(&kms->fingerprint_lock);
	connector = kms->fingerprint_connector;
	if (connector && connector->state->crtc == crtc &&
	    encoder->encoder_type == DRM_MODE_ENCODER_DSI) {
		kms->fingerprint_owner = crtc;
		ret = kms->fingerprint_ops->set_hbm(kms->fingerprint_data, scene, true);
	} else {
		ret = -ENODEV;
	}
	if (ret) {
		dpu_crtc_fingerprint_hbm_off(kms, crtc, scene, false);
		WRITE_ONCE(cstate->fingerprint_result, ret);
		_dpu_crtc_blend_setup(crtc, DPU_STAGE_BASE, 0, false);
		return false;
	}

	if (cstate->fingerprint_press_visible == kms->fingerprint_ready) {
		/* Retry delivery to a new listener without stalling scanout. */
		if (kms->fingerprint_ready)
			kms->fingerprint_ops->report_ready(kms->fingerprint_data, true);
		return false;
	}

	dpu_crtc_begin_frame(to_dpu_crtc(crtc), 1);
	ret = dpu_encoder_kickoff_and_wait_for_transfer(encoder);
	if (ret) {
		dpu_crtc_fingerprint_hbm_off(kms, crtc, scene, false);
		WRITE_ONCE(cstate->fingerprint_result, ret);
	} else {
		kms->fingerprint_ready = cstate->fingerprint_press_visible;
		kms->fingerprint_ops->report_ready(kms->fingerprint_data, kms->fingerprint_ready);
	}

	return true;
}

static bool dpu_crtc_kickoff_fingerprint_release(struct drm_crtc *crtc,
						 struct drm_encoder *encoder)
{
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(crtc->state);
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);
	enum msm_dpu_fingerprint_scene scene = MSM_DPU_FINGERPRINT_NORMAL;
	struct drm_connector *connector;
	bool wait;
	int ret;

	guard(mutex)(&kms->fingerprint_lock);
	if (kms->fingerprint_owner != crtc)
		return false;

	if (cstate->fingerprint_doze && cstate->fingerprint_request != DPU_FINGERPRINT_AUTH_DONE)
		scene = MSM_DPU_FINGERPRINT_DOZE;
	/* Withdraw readiness after the replacement frame reaches the panel. */
	connector = kms->fingerprint_connector;
	wait = kms->fingerprint_ready && connector && connector->state->crtc == crtc &&
	       encoder->encoder_type == DRM_MODE_ENCODER_DSI &&
	       dpu_encoder_get_intf_mode(encoder) == INTF_MODE_CMD;
	ret = dpu_crtc_fingerprint_hbm_off(kms, crtc, scene, wait);
	WRITE_ONCE(cstate->fingerprint_result, ret);
	if (!wait || ret)
		return false;

	dpu_crtc_begin_frame(to_dpu_crtc(crtc), 1);
	ret = dpu_encoder_kickoff_and_wait_for_transfer(encoder);
	kms->fingerprint_ops->report_ready(kms->fingerprint_data, false);
	kms->fingerprint_ready = false;
	WRITE_ONCE(cstate->fingerprint_result, ret);
	return true;
}

static void dpu_crtc_kickoff_dc_dimming(struct drm_crtc *crtc, struct drm_encoder *encoder)
{
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(crtc->state);
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);
	int ret;

	dpu_crtc_begin_frame(to_dpu_crtc(crtc), 1);
	ret = dpu_encoder_kickoff_and_wait_for_transfer(encoder);
	if (!ret) {
		scoped_guard(mutex, &kms->fingerprint_lock) {
			if (kms->dc_connector && kms->dc_connector->state->crtc == crtc)
				ret = kms->dc_ops->finish(kms->dc_data, cstate->dc_dimming);
			else
				ret = -ENODEV;
		}
	}
	WRITE_ONCE(cstate->dc_result, ret);
}

static int dpu_crtc_seamless_switch(struct drm_crtc *crtc)
{
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);
	struct drm_crtc_state *state = crtc->state;
	struct drm_encoder *encoder;
	int ret;

	scoped_guard(mutex, &kms->fingerprint_lock) {
		struct drm_connector *connector = kms->panel_connector;
		const struct msm_dpu_panel_ops *ops = kms->panel_ops;

		if (!connector || !(state->connector_mask & drm_connector_mask(connector)) ||
		    !ops || !ops->seamless_switch)
			return -ENODEV;

		ret = ops->seamless_switch(kms->panel_data, &state->adjusted_mode);
		if (ret) {
			msm_dpu_report_panel_dead(connector);
			return ret;
		}
	}

	drm_for_each_encoder_mask(encoder, crtc->dev, state->encoder_mask)
		dpu_encoder_seamless_mode_switch(encoder, &state->adjusted_mode);

	return 0;
}

/**
 * dpu_crtc_commit_kickoff - trigger kickoff of the commit for this crtc
 * @crtc: Pointer to drm crtc object
 */
void dpu_crtc_commit_kickoff(struct drm_crtc *crtc)
{
	struct drm_encoder *encoder;
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct dpu_kms *dpu_kms = _dpu_crtc_get_kms(crtc);
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(crtc->state);
	bool optical_dim = cstate->fingerprint_dim_stage != DPU_STAGE_BASE;
	int dc_transition = 0;

	if (dpu_kms->plane_cust &&
	    (!cstate->num_mixers || drm_crtc_in_clone_mode(crtc->state))) {
		scoped_guard(mutex, &dpu_kms->fingerprint_lock) {
			int ret = dpu_crtc_fingerprint_hbm_off(dpu_kms, crtc,
							      MSM_DPU_FINGERPRINT_NORMAL, false);

			WRITE_ONCE(cstate->fingerprint_result, ret);
		}
	}

	/*
	 * If no mixers has been allocated in dpu_crtc_atomic_check(),
	 * it means we are trying to start a CRTC whose state is disabled:
	 * nothing else needs to be done.
	 */
	if (unlikely(!cstate->num_mixers))
		return;

	DPU_ATRACE_BEGIN("crtc_commit");

	drm_for_each_encoder_mask(encoder, crtc->dev,
			crtc->state->encoder_mask) {
		if (!dpu_encoder_is_valid_for_commit(encoder)) {
			DRM_DEBUG_ATOMIC("invalid FB not kicking off crtc\n");
			goto end;
		}
	}

	if (drm_crtc_in_clone_mode(crtc->state)) {
		if (dpu_crtc_kickoff_clone_mode(crtc))
			goto end;
	} else {
		if (cstate->seamless_mode_switch) {
			int ret = dpu_crtc_seamless_switch(crtc);

			cstate->seamless_mode_switch = false;
			if (ret) {
				DPU_ERROR("crtc%d refresh switch failed: %d\n",
					  crtc->base.id, ret);
				_dpu_crtc_complete_flip(crtc, ret);
				goto end;
			}
		}

		/*
		 * Encoder will flush/start now, unless it has a tx pending.
		 * If so, it may delay and flush at an irq event (e.g. ppdone)
		 */
		drm_for_each_encoder_mask(encoder, crtc->dev,
				crtc->state->encoder_mask)
			dpu_encoder_prepare_for_kickoff(encoder);

		dpu_vbif_clear_errors(dpu_kms);

		if (dpu_kms->panel_connector && dpu_kms->panel_ops &&
		    dpu_kms->panel_ops->lp_mode_changed) {
			struct drm_connector *panel_conn;
			const struct msm_dpu_panel_ops *panel_ops;
			void *panel_data;
			enum msm_dpu_panel_power_state pwr;

			scoped_guard(mutex, &dpu_kms->fingerprint_lock) {
				panel_conn = dpu_kms->panel_connector;
				panel_ops = dpu_kms->panel_ops;
				panel_data = dpu_kms->panel_data;
			}
			if (panel_conn && panel_conn->state &&
			    panel_conn->state->crtc == crtc &&
			    panel_ops && panel_ops->lp_mode_changed) {
				enum drm_connector_legacy_lp_mode lp_mode;

				lp_mode = panel_conn->state->legacy_lp_mode;
				pwr = dpu_crtc_legacy_lp_to_panel_power(lp_mode);
				panel_ops->lp_mode_changed(panel_data, pwr);
			}
		}

		if (!cstate->dc_internal_commit) {
			u64 now_ns = ktime_get_mono_fast_ns();
			unsigned int vrefresh =
				drm_mode_vrefresh(&crtc->state->adjusted_mode);

			atomic64_set(&dpu_crtc->last_sf_commit_ns, now_ns);
			atomic64_set(&dpu_kms->last_sf_commit_ns, now_ns);
			frame_rtg_on_commit_kickoff(vrefresh);
		}

		if (dpu_kms->plane_cust)
			dc_transition = dpu_crtc_prepare_dc_dimming(crtc);

		drm_for_each_encoder_mask(encoder, crtc->dev,
				crtc->state->encoder_mask) {
			if (dc_transition > 0 && !optical_dim) {
				dpu_crtc_kickoff_dc_dimming(crtc, encoder);
				sm8150_touch_frame_kick();
				goto end;
			}
			if (dpu_kms->plane_cust && dc_transition >= 0) {
				bool submitted = optical_dim ?
					dpu_crtc_kickoff_fingerprint(crtc, encoder) :
					dpu_crtc_kickoff_fingerprint_release(crtc, encoder);

				if (submitted)
					goto end;
			}
			dpu_crtc_begin_frame(dpu_crtc, 1);
			dpu_encoder_kickoff(encoder);
			dpu_encoder_start_frame_done_timer(encoder);
			sm8150_touch_frame_kick();
		}
	}

end:
	DPU_ATRACE_END("crtc_commit");
}

static void dpu_crtc_reset(struct drm_crtc *crtc)
{
	struct dpu_crtc_state *cstate;

	if (dpu_crtc_state_cache)
		cstate = kmem_cache_zalloc(dpu_crtc_state_cache, GFP_KERNEL);
	else
		cstate = kzalloc_obj(*cstate);

	if (crtc->state)
		dpu_crtc_destroy_state(crtc, crtc->state);

	if (cstate)
		__drm_atomic_helper_crtc_reset(crtc, &cstate->base);
	else
		__drm_atomic_helper_crtc_reset(crtc, NULL);
}

/**
 * dpu_crtc_duplicate_state - state duplicate hook
 * @crtc: Pointer to drm crtc structure
 */
static struct drm_crtc_state *dpu_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct dpu_crtc_state *cstate, *old_cstate = to_dpu_crtc_state(crtc->state);

	if (dpu_crtc_state_cache) {
		cstate = kmem_cache_alloc(dpu_crtc_state_cache, GFP_KERNEL);
		if (cstate)
			memcpy(cstate, old_cstate, sizeof(*old_cstate));
	} else {
		cstate = kmemdup(old_cstate, sizeof(*old_cstate), GFP_KERNEL);
	}
	if (!cstate) {
		DPU_ERROR("failed to allocate state\n");
		return NULL;
	}

	/* duplicate base helper */
	__drm_atomic_helper_crtc_duplicate_state(crtc, &cstate->base);
	for (unsigned int i = 0; i < DPU_SDE_COLOR_COUNT; i++)
		if (cstate->legacy_color[i])
			drm_property_blob_get(cstate->legacy_color[i]);
	cstate->seamless_mode_switch = false;
	cstate->dc_internal_commit = false;

	return &cstate->base;
}

static void dpu_crtc_atomic_print_state(struct drm_printer *p,
					const struct drm_crtc_state *state)
{
	const struct dpu_crtc_state *cstate = to_dpu_crtc_state(state);
	int i;

	for (i = 0; i < cstate->num_mixers; i++) {
		drm_printf(p, "\tlm[%d]=%d\n", i, cstate->mixers[i].hw_lm->idx - LM_0);
		drm_printf(p, "\tctl[%d]=%d\n", i, cstate->mixers[i].lm_ctl->idx - CTL_0);
		if (cstate->mixers[i].hw_dspp)
			drm_printf(p, "\tdspp[%d]=%d\n", i, cstate->mixers[i].hw_dspp->idx - DSPP_0);
	}
}

static void dpu_crtc_disable(struct drm_crtc *crtc,
			     struct drm_atomic_commit *state)
{
	struct drm_crtc_state *old_crtc_state = drm_atomic_get_old_crtc_state(state,
									      crtc);
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);
	struct drm_encoder *encoder;
	unsigned long flags;
	bool release_bandwidth = false;
	int pending;

	DRM_DEBUG_KMS("crtc%d\n", crtc->base.id);

	if (kms->plane_cust) {
		struct drm_connector *fp_conn = READ_ONCE(kms->fingerprint_connector);

		if (fp_conn &&
		    (old_crtc_state->connector_mask & drm_connector_mask(fp_conn))) {
			WRITE_ONCE(kms->fingerprint_dim_active, false);
			WRITE_ONCE(kms->fingerprint_doze_active, false);
			WRITE_ONCE(kms->fingerprint_press_active, false);
		}
		scoped_guard(mutex, &kms->fingerprint_lock)
			dpu_crtc_fingerprint_hbm_off(kms, crtc, MSM_DPU_FINGERPRINT_NORMAL, false);
	}
	if (kms->plane_cust) {
		const struct msm_dpu_panel_ops *panel_ops;
		struct drm_connector *panel_conn;

		guard(mutex)(&kms->fingerprint_lock);
		panel_conn = kms->panel_connector;
		panel_ops = kms->panel_ops;
		if (panel_conn && panel_ops && panel_ops->lp_mode_changed &&
		    (old_crtc_state->connector_mask & drm_connector_mask(panel_conn)))
			panel_ops->lp_mode_changed(kms->panel_data, MSM_DPU_PANEL_OFF);
	}

	/* If disable is triggered while in self refresh mode,
	 * reset the encoder software state so that in enable
	 * it won't trigger a warn while assigning crtc.
	 */
	if (old_crtc_state->self_refresh_active) {
		drm_for_each_encoder_mask(encoder, crtc->dev,
					old_crtc_state->encoder_mask) {
			dpu_encoder_assign_crtc(encoder, NULL);
		}
		return;
	}

	/* Disable/save vblank irq handling */
	drm_crtc_vblank_off(crtc);

	/* The queued vblank disable still needs the encoder's CRTC. */
	if (crtc->legacy_output_fence_property)
		flush_workqueue(kms->base.wq);

	drm_for_each_encoder_mask(encoder, crtc->dev,
				  old_crtc_state->encoder_mask) {
		/* in video mode, we hold an extra bandwidth reference
		 * as we cannot drop bandwidth at frame-done if any
		 * crtc is being used in video mode.
		 */
		if (dpu_encoder_get_intf_mode(encoder) == INTF_MODE_VIDEO)
			release_bandwidth = true;

		/*
		 * If disable is triggered during psr active(e.g: screen dim in PSR),
		 * we will need encoder->crtc connection to process the device sleep &
		 * preserve it during psr sequence.
		 */
		if (!crtc->state->self_refresh_active)
			dpu_encoder_assign_crtc(encoder, NULL);
	}

	/* wait for frame_event_done completion */
	if (_dpu_crtc_wait_for_frame_done(crtc))
		DPU_ERROR("crtc%d wait for frame done failed;frame_pending%d\n",
				crtc->base.id,
				atomic_read(&dpu_crtc->frame_pending));

	trace_dpu_crtc_disable(DRMID(crtc), false, dpu_crtc);
	dpu_crtc->enabled = false;
	frame_rtg_set_display_active(false);
	dpu_crtc->applied_dc_pcc = (struct msm_dpu_dc_dimming){};
	dpu_crtc->applied_dc_gc = (struct msm_dpu_dc_dimming){};
	dpu_crtc->applied_dc_dither = 0;
	dpu_crtc->roi_sig_valid = false;
	if (dpu_crtc_is_primary_dsi(crtc))
		atomic_set(&dpu_primary_roi_sec, 0);

	pending = atomic_xchg(&dpu_crtc->frame_pending, 0);
	if (pending) {
		trace_dpu_crtc_disable_frame_pending(DRMID(crtc), pending);
		dpu_core_perf_crtc_release_bw(crtc);
	}
	if (release_bandwidth)
		dpu_core_perf_crtc_release_bw(crtc);

	dpu_core_perf_crtc_update(crtc, 0);

	if (crtc->state->event && !crtc->state->active) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}

	pm_runtime_put_sync(crtc->dev->dev);
	dpu_core_perf_crtc_reset_idle(crtc);
}

static void dpu_crtc_enable(struct drm_crtc *crtc,
		struct drm_atomic_commit *state)
{
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct drm_encoder *encoder;
	bool request_bandwidth = false;
	struct drm_crtc_state *old_crtc_state;

	old_crtc_state = drm_atomic_get_old_crtc_state(state, crtc);

	pm_runtime_get_sync(crtc->dev->dev);

	DRM_DEBUG_KMS("crtc%d\n", crtc->base.id);

	drm_for_each_encoder_mask(encoder, crtc->dev, crtc->state->encoder_mask) {
		/* in video mode, we hold an extra bandwidth reference
		 * as we cannot drop bandwidth at frame-done if any
		 * crtc is being used in video mode.
		 */
		if (dpu_encoder_get_intf_mode(encoder) == INTF_MODE_VIDEO)
			request_bandwidth = true;
	}

	if (request_bandwidth)
		atomic_inc(&_dpu_crtc_get_kms(crtc)->bandwidth_ref);

	trace_dpu_crtc_enable(DRMID(crtc), true, dpu_crtc);
	dpu_crtc->enabled = true;
	frame_rtg_set_display_active(true);
	dpu_core_perf_crtc_reset_idle(crtc);
	dpu_crtc->applied_dc_pcc = (struct msm_dpu_dc_dimming){};
	dpu_crtc->applied_dc_gc = (struct msm_dpu_dc_dimming){};
	dpu_crtc->applied_dc_dither = 0;

	if (!old_crtc_state->self_refresh_active) {
		drm_for_each_encoder_mask(encoder, crtc->dev, crtc->state->encoder_mask)
			dpu_encoder_assign_crtc(encoder, crtc);
	}

	/* Enable/restore vblank irq handling */
	drm_crtc_vblank_on(crtc);
}

static bool dpu_crtc_needs_dirtyfb(struct drm_crtc_state *cstate)
{
	struct drm_crtc *crtc = cstate->crtc;
	struct drm_encoder *encoder;

	if (cstate->self_refresh_active)
		return true;

	drm_for_each_encoder_mask (encoder, crtc->dev, cstate->encoder_mask) {
		if (dpu_encoder_get_intf_mode(encoder) == INTF_MODE_CMD) {
			return true;
		}
	}

	return false;
}

static int dpu_crtc_assign_planes(struct drm_crtc *crtc, struct drm_crtc_state *crtc_state)
{
	int total_planes = crtc->dev->mode_config.num_total_plane;
	struct drm_atomic_commit *state = crtc_state->state;
	struct dpu_global_state *global_state;
	struct drm_plane_state *stack_states[MAX_PLANES] = {};
	struct drm_plane_state **states = stack_states;
	struct drm_plane *plane;
	int ret;

	global_state = dpu_kms_get_global_state(crtc_state->state);
	if (IS_ERR(global_state))
		return PTR_ERR(global_state);

	if (!crtc_state->enable)
		return 0;

	if (total_planes > ARRAY_SIZE(stack_states)) {
		states = kzalloc_objs(*states, total_planes);
		if (!states)
			return -ENOMEM;
	}

	drm_atomic_crtc_state_for_each_plane(plane, crtc_state) {
		struct drm_plane_state *plane_state =
			drm_atomic_get_plane_state(state, plane);

		if (IS_ERR(plane_state)) {
			ret = PTR_ERR(plane_state);
			goto done;
		}

		states[plane_state->normalized_zpos] = plane_state;
	}

	ret = dpu_assign_plane_resources(global_state, state, crtc, states, total_planes);

done:
	if (states != stack_states)
		kfree(states);
	return ret;
}

static int dpu_crtc_reassign_planes(struct drm_crtc *crtc, struct drm_crtc_state *crtc_state)
{
	struct dpu_global_state *global_state;

	global_state = dpu_kms_get_global_state(crtc_state->state);
	if (IS_ERR(global_state))
		return PTR_ERR(global_state);

	dpu_rm_release_all_sspp(global_state, crtc);

	return dpu_crtc_assign_planes(crtc, crtc_state);
}

#define MAX_CHANNELS_PER_CRTC PIPES_PER_PLANE
#define MAX_HDISPLAY_SPLIT 1080

static struct msm_display_topology dpu_crtc_get_topology(
		struct drm_crtc *crtc,
		struct dpu_kms *dpu_kms,
		struct drm_crtc_state *crtc_state)
{
	struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	struct msm_display_topology topology = {0};
	struct drm_encoder *drm_enc;
	bool has_dsi = false;

	drm_for_each_encoder_mask(drm_enc, crtc->dev, crtc_state->encoder_mask) {
		if (drm_enc->encoder_type == DRM_MODE_ENCODER_DSI)
			has_dsi = true;
		dpu_encoder_update_topology(drm_enc, &topology, crtc_state->state,
					    &crtc_state->adjusted_mode);
	}

	topology.cwb_enabled = drm_crtc_in_clone_mode(crtc_state);

	/*
	 * Datapath topology selection
	 *
	 * Dual display
	 * 2 LM, 2 INTF ( Split display using 2 interfaces)
	 *
	 * Single display
	 * 1 LM, 1 INTF
	 * 2 LM, 1 INTF (stream merge to support high resolution interfaces)
	 *
	 * If DSC is enabled, use 2 LMs for 2:2:1 topology
	 *
	 * Add dspps to the reservation requirements if ctm or gamma_lut are requested
	 *
	 * Only hardcode num_lm to 2 for cases where num_intf == 2 and CWB is not
	 * enabled. This is because in cases where CWB is enabled, num_intf will
	 * count both the WB and real-time phys encoders.
	 *
	 * For non-DSC CWB usecases, have the num_lm be decided by the
	 * (mode->hdisplay > MAX_HDISPLAY_SPLIT) check.
	 */

	if (topology.num_intf == 2 && !topology.cwb_enabled)
		topology.num_lm = 2;
	else if (topology.num_dsc == 2)
		topology.num_lm = 2;
	else if (dpu_kms->catalog->caps->has_3d_merge &&
		 topology.num_dsc == 0)
		topology.num_lm = (mode->hdisplay > MAX_HDISPLAY_SPLIT) ? 2 : 1;
	else
		topology.num_lm = 1;

	if (crtc_state->ctm || crtc_state->gamma_lut ||
	    dpu_crtc_has_sde_color(to_dpu_crtc_state(crtc_state)) ||
	    (dpu_kms->plane_cust && has_dsi &&
	     dpu_kms->catalog->dspp_count >= topology.num_lm))
		topology.num_dspp = topology.num_lm;

	return topology;
}

static int dpu_crtc_assign_resources(struct drm_crtc *crtc,
				     struct drm_crtc_state *crtc_state)
{
	struct dpu_hw_blk *hw_ctl[MAX_CHANNELS_PER_CRTC];
	struct dpu_hw_blk *hw_lm[MAX_CHANNELS_PER_CRTC];
	struct dpu_hw_blk *hw_dspp[MAX_CHANNELS_PER_CRTC];
	int i, num_lm, num_ctl, num_dspp;
	struct dpu_kms *dpu_kms = _dpu_crtc_get_kms(crtc);
	struct dpu_global_state *global_state;
	struct dpu_crtc_state *cstate;
	struct msm_display_topology topology;
	int ret;

	/*
	 * Release and Allocate resources on every modeset
	 */
	global_state = dpu_kms_get_global_state(crtc_state->state);
	if (IS_ERR(global_state))
		return PTR_ERR(global_state);

	dpu_rm_release(global_state, crtc);

	if (!crtc_state->enable)
		return 0;

	topology = dpu_crtc_get_topology(crtc, dpu_kms, crtc_state);
	ret = dpu_rm_reserve(&dpu_kms->rm, global_state,
			     crtc_state->crtc, &topology);
	if (ret)
		return ret;

	cstate = to_dpu_crtc_state(crtc_state);

	num_ctl = dpu_rm_get_assigned_resources(&dpu_kms->rm, global_state,
						crtc_state->crtc,
						DPU_HW_BLK_CTL, hw_ctl,
						ARRAY_SIZE(hw_ctl));
	num_lm = dpu_rm_get_assigned_resources(&dpu_kms->rm, global_state,
					       crtc_state->crtc,
					       DPU_HW_BLK_LM, hw_lm,
					       ARRAY_SIZE(hw_lm));
	num_dspp = dpu_rm_get_assigned_resources(&dpu_kms->rm, global_state,
						 crtc_state->crtc,
						 DPU_HW_BLK_DSPP, hw_dspp,
						 ARRAY_SIZE(hw_dspp));

	for (i = 0; i < num_lm; i++) {
		int ctl_idx = (i < num_ctl) ? i : (num_ctl-1);

		cstate->mixers[i].hw_lm = to_dpu_hw_mixer(hw_lm[i]);
		cstate->mixers[i].lm_ctl = to_dpu_hw_ctl(hw_ctl[ctl_idx]);
		if (i < num_dspp)
			cstate->mixers[i].hw_dspp = to_dpu_hw_dspp(hw_dspp[i]);
	}

	cstate->num_mixers = num_lm;

	return 0;
}

/**
 * dpu_crtc_check_mode_changed: check if full modeset is required
 * @old_crtc_state:	Previous CRTC state
 * @new_crtc_state:	Corresponding CRTC state to be checked
 *
 * Check if the changes in the object properties demand full mode set.
 */
int dpu_crtc_check_mode_changed(struct drm_crtc_state *old_crtc_state,
				struct drm_crtc_state *new_crtc_state)
{
	struct drm_encoder *drm_enc;
	struct drm_crtc *crtc = new_crtc_state->crtc;
	bool clone_mode_enabled = drm_crtc_in_clone_mode(old_crtc_state);
	bool clone_mode_requested = drm_crtc_in_clone_mode(new_crtc_state);

	DRM_DEBUG_ATOMIC("%d\n", crtc->base.id);

	/* there might be cases where encoder needs a modeset too */
	drm_for_each_encoder_mask(drm_enc, crtc->dev, new_crtc_state->encoder_mask) {
		if (dpu_encoder_needs_modeset(drm_enc, new_crtc_state->state))
			new_crtc_state->mode_changed = true;
	}

	if ((clone_mode_requested && !clone_mode_enabled) ||
	    (!clone_mode_requested && clone_mode_enabled))
		new_crtc_state->mode_changed = true;

	return 0;
}

static int dpu_crtc_check_fingerprint_dim(struct dpu_crtc_state *cstate)
{
	struct drm_crtc_state *state = &cstate->base;
	const struct drm_plane_state *pstate;
	enum dpu_stage icon = DPU_STAGE_BASE, pressed = DPU_STAGE_BASE;
	enum dpu_stage icon_top = DPU_STAGE_BASE, last = DPU_STAGE_BASE;
	struct dpu_kms *kms = _dpu_crtc_get_kms(state->crtc);
	struct drm_connector_state *connector_state;
	struct drm_connector *connector;
	struct drm_encoder *encoder;
	struct drm_plane *plane;
	enum msm_dpu_fingerprint_scene scene = MSM_DPU_FINGERPRINT_NORMAL;
	bool command_display = false;
	int alpha;

	cstate->fingerprint_dim_stage = DPU_STAGE_BASE;
	cstate->fingerprint_dim_alpha = 0;
	cstate->fingerprint_result = 0;
	cstate->fingerprint_press_visible = false;
	cstate->fingerprint_doze = false;
	if (!kms->plane_cust)
		return 0;

	drm_for_each_encoder_mask(encoder, state->crtc->dev, state->encoder_mask) {
		command_display = encoder->encoder_type == DRM_MODE_ENCODER_DSI &&
				  dpu_encoder_get_intf_mode(encoder) == INTF_MODE_CMD;
	}
	if (!command_display || hweight32(state->encoder_mask) != 1)
		goto reset;

	scoped_guard(mutex, &kms->fingerprint_lock) {
		connector = kms->fingerprint_connector;
		if (!connector || !(state->connector_mask & drm_connector_mask(connector)))
			goto reset;
		connector_state = drm_atomic_get_new_connector_state(state->state, connector);
		if (!connector_state)
			connector_state = connector->state;
		cstate->fingerprint_doze =
			connector_state->legacy_lp_mode == DRM_CONNECTOR_LEGACY_LP_DOZE ||
			connector_state->legacy_lp_mode == DRM_CONNECTOR_LEGACY_LP_DOZE_SUSPEND;

		switch (cstate->fingerprint_request) {
		case DPU_FINGERPRINT_OFF:
		case DPU_FINGERPRINT_AUTH_DONE:
			return 0;
		case DPU_FINGERPRINT_DIM_DOZE:
			if (!cstate->fingerprint_doze)
				goto reset;
			scene = MSM_DPU_FINGERPRINT_DOZE;
			break;
		case DPU_FINGERPRINT_DIM_NORMAL:
			if (connector_state->legacy_lp_mode != DRM_CONNECTOR_LEGACY_LP_ON)
				goto reset;
			break;
		}
		alpha = kms->fingerprint_ops->read_dim_alpha(kms->fingerprint_data, scene);
	}
	if (alpha <= 0)
		goto reset;

	cstate->fingerprint_dim_alpha = alpha;
	if (!cstate->num_mixers)
		return -EINVAL;
	for (u32 i = 0; i < cstate->num_mixers; i++) {
		const struct dpu_hw_mixer *lm = cstate->mixers[i].hw_lm;

		if (!lm->ops.setup_dim_layer || !drm_rect_visible(&cstate->lm_bounds[i]))
			return -EINVAL;
	}

	drm_atomic_crtc_state_for_each_plane_state(plane, pstate, state) {
		const struct dpu_plane_state *dpu_pstate = to_dpu_plane_state(pstate);

		if (!pstate->visible)
			continue;

		/* HWC splits one optical layer across both mixer halves. */
		last = max(last, dpu_pstate->stage);
		switch (dpu_plane_effective_custom_role(dpu_pstate)) {
		case DPU_PLANE_CUSTOM_FINGERPRINT_ICON:
			icon = min_not_zero(icon, dpu_pstate->stage);
			icon_top = max(icon_top, dpu_pstate->stage);
			break;
		case DPU_PLANE_CUSTOM_FINGERPRINT_PRESSED:
			pressed = min_not_zero(pressed, dpu_pstate->stage);
			break;
		default:
			break;
		}
	}

	if (last == DPU_STAGE_BASE) {
		if (cstate->fingerprint_doze)
			return 0;
		goto reset;
	}
	/* A normal-screen press layer can precede the HAL press notification. */
	cstate->fingerprint_press_visible = pressed != DPU_STAGE_BASE &&
					   (!cstate->fingerprint_doze ||
					    cstate->fingerprint_press_requested);
	if (cstate->fingerprint_doze && !cstate->fingerprint_press_visible)
		return 0;
	if (pressed != DPU_STAGE_BASE && icon_top >= pressed)
		return -EINVAL;
	if (last + 1 >= _dpu_crtc_get_kms(state->crtc)->catalog->caps->max_mixer_blendstages)
		return -EINVAL;

	cstate->fingerprint_dim_stage = icon ?: pressed ?: last + 1;
	return 0;

reset:
	cstate->fingerprint_request = DPU_FINGERPRINT_OFF;
	cstate->fingerprint_press_requested = false;
	return 0;
}

static void dpu_crtc_check_dc_dimming(struct dpu_crtc_state *cstate)
{
	struct drm_crtc_state *state = &cstate->base;
	struct dpu_kms *kms = _dpu_crtc_get_kms(state->crtc);
	const struct drm_plane_state *plane_state;
	struct drm_connector_state *conn_state;
	struct drm_connector *connector;
	struct drm_encoder *encoder;
	struct drm_plane *plane;
	bool has_command_dsi = false;
	bool has_visible_plane = false;

	cstate->dc_dimming = (struct msm_dpu_dc_dimming){};
	cstate->dc_result = 0;
	if (!kms->plane_cust || !cstate->num_mixers)
		return;

	drm_for_each_encoder_mask(encoder, state->crtc->dev, state->encoder_mask) {
		if (encoder->encoder_type == DRM_MODE_ENCODER_DSI &&
		    dpu_encoder_get_intf_mode(encoder) == INTF_MODE_CMD)
			has_command_dsi = true;
	}
	if (!has_command_dsi)
		return;

	guard(mutex)(&kms->fingerprint_lock);
	connector = kms->dc_connector;
	if (!connector || !(state->connector_mask & drm_connector_mask(connector)))
		return;

	for (u32 i = 0; i < cstate->num_mixers; i++) {
		const struct dpu_hw_dspp *dspp = cstate->mixers[i].hw_dspp;

		if (!dspp || !dspp->ops.setup_pcc ||
		    !drm_rect_visible(&cstate->lm_bounds[i]))
			return;
	}

	drm_atomic_crtc_state_for_each_plane_state(plane, plane_state, state) {
		if (plane_state->visible) {
			has_visible_plane = true;
			break;
		}
	}

	conn_state = drm_atomic_get_new_connector_state(state->state, connector);
	if (!conn_state)
		conn_state = connector->state;
	if (hweight32(state->encoder_mask) != 1 || !has_visible_plane ||
	    cstate->fingerprint_dim_stage != DPU_STAGE_BASE ||
	    kms->fingerprint_owner == state->crtc || state->self_refresh_active ||
	    !conn_state || conn_state->legacy_lp_mode == DRM_CONNECTOR_LEGACY_LP_OFF)
		return;

	cstate->dc_dimming =
		kms->dc_ops->read(kms->dc_data,
				  drm_mode_vrefresh(&state->adjusted_mode),
				  dpu_crtc_legacy_lp_to_panel_power(conn_state->legacy_lp_mode));
}

static bool dpu_crtc_has_only_internal_output(struct drm_crtc_state *crtc_state)
{
	struct drm_connector_list_iter iter;
	struct drm_connector *connector;
	u32 pending = crtc_state->connector_mask;

	if (!pending)
		return false;

	drm_connector_list_iter_begin(crtc_state->crtc->dev, &iter);
	drm_for_each_connector_iter(connector, &iter) {
		u32 mask = drm_connector_mask(connector);

		if (!(pending & mask))
			continue;
		if (connector->connector_type != DRM_MODE_CONNECTOR_DSI)
			break;
		pending &= ~mask;
	}
	drm_connector_list_iter_end(&iter);

	return !pending;
}

static int dpu_crtc_normalize_fod_stages(struct drm_crtc *crtc,
					 struct drm_crtc_state *crtc_state)
{
	struct drm_atomic_commit *state = crtc_state->state;
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);
	unsigned int total_planes = hweight32(crtc_state->plane_mask);
	struct drm_plane_state *stack_states[16];
	struct drm_plane_state **states = stack_states;
	struct drm_plane *plane;
	bool has_fod_zpos = false;
	unsigned int i, j, n = 0;
	int ret = 0;

	if (!crtc_state->enable || total_planes <= 1)
		return 0;

	drm_atomic_crtc_state_for_each_plane(plane, crtc_state) {
		const struct drm_plane_state *ps =
			drm_atomic_get_new_plane_state(state, plane) ?: plane->state;

		if (ps && ps->zpos >= DPU_FOD_PRESSED_ZORDER_MASK) {
			has_fod_zpos = true;
			break;
		}
	}
	if (!has_fod_zpos)
		return 0;

	if (total_planes > ARRAY_SIZE(stack_states)) {
		states = kzalloc_objs(*states, total_planes);
		if (!states)
			return -ENOMEM;
	}

	drm_atomic_crtc_state_for_each_plane(plane, crtc_state) {
		struct drm_plane_state *ps = drm_atomic_get_plane_state(state, plane);

		if (IS_ERR(ps)) {
			ret = PTR_ERR(ps);
			goto out;
		}
		states[n++] = ps;
	}

	for (i = 1; i < n; i++) {
		struct drm_plane_state *cur = states[i];
		enum dpu_plane_custom_role cur_role =
			dpu_plane_effective_custom_role(to_dpu_plane_state(cur));
		u32 cur_tier = cur_role == DPU_PLANE_CUSTOM_FINGERPRINT_PRESSED ? 2 :
			       cur_role == DPU_PLANE_CUSTOM_FINGERPRINT_ICON ? 1 : 0;
		u32 cur_z = cur_tier ? (cur->zpos & 0x00ffffffU) : cur->zpos;

		j = i;
		while (j > 0) {
			struct drm_plane_state *prev = states[j - 1];
			enum dpu_plane_custom_role prev_role =
				dpu_plane_effective_custom_role(to_dpu_plane_state(prev));
			u32 prev_tier = prev_role == DPU_PLANE_CUSTOM_FINGERPRINT_PRESSED ? 2 :
					prev_role == DPU_PLANE_CUSTOM_FINGERPRINT_ICON ? 1 : 0;
			u32 prev_z = prev_tier ? (prev->zpos & 0x00ffffffU) : prev->zpos;

			if (prev_tier < cur_tier ||
			    (prev_tier == cur_tier &&
			     (prev_z < cur_z ||
			      (prev_z == cur_z && prev->plane->base.id < cur->plane->base.id))))
				break;
			states[j] = prev;
			j--;
		}
		states[j] = cur;
	}

	for (i = 0; i < n; i++) {
		struct dpu_plane_state *dpu_pstate = to_dpu_plane_state(states[i]);
		enum dpu_stage stage = DPU_STAGE_0 + i;

		if (states[i]->visible && stage >= kms->catalog->caps->max_mixer_blendstages) {
			ret = -EINVAL;
			goto out;
		}
		if (states[i]->normalized_zpos != i) {
			states[i]->normalized_zpos = i;
			crtc_state->zpos_changed = true;
		}
		if (states[i]->visible)
			dpu_pstate->stage = stage;
	}

out:
	if (states != stack_states)
		kfree(states);
	return ret;
}

static int dpu_crtc_atomic_check(struct drm_crtc *crtc,
		struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state,
									  crtc);
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(crtc_state);

	const struct drm_plane_state *pstate;
	struct drm_plane *plane;
	bool protected_scanout = false;

	int rc = 0;

	bool needs_dirtyfb = dpu_crtc_needs_dirtyfb(crtc_state);
	struct drm_crtc_state *old_crtc_state =
		drm_atomic_get_old_crtc_state(state, crtc);
	struct dpu_kms *dpu_kms = _dpu_crtc_get_kms(crtc);

	rc = dpu_crtc_check_sde_color(cstate);
	if (rc)
		return rc;

	if (old_crtc_state && old_crtc_state->active && crtc_state->active &&
	    !crtc_state->active_changed && !crtc_state->connectors_changed &&
	    !crtc_state->color_mgmt_changed && crtc_state->mode_changed) {
		bool seamless = false;

		scoped_guard(mutex, &dpu_kms->fingerprint_lock) {
			if (dpu_kms->panel_connector &&
			    (crtc_state->connector_mask &
			     drm_connector_mask(dpu_kms->panel_connector)) &&
			    dpu_kms->panel_ops &&
			    dpu_kms->panel_ops->can_seamless_switch)
				seamless = dpu_kms->panel_ops->can_seamless_switch(
					dpu_kms->panel_data,
					&old_crtc_state->mode,
					&crtc_state->mode);
		}
		if (seamless) {
			crtc_state->mode_changed = false;
			cstate->seamless_mode_switch = true;
		}
	}

	/* don't reallocate resources if only ACTIVE has beeen changed */
	if (crtc_state->mode_changed || crtc_state->connectors_changed ||
	    crtc_state->color_mgmt_changed) {
		rc = dpu_crtc_assign_resources(crtc, crtc_state);
		if (rc < 0)
			return rc;
	}

	if (crtc_state->enable && dpu_crtc_has_sde_color(cstate)) {
		if (!cstate->num_mixers)
			return -EOPNOTSUPP;
		for (unsigned int i = 0; i < cstate->num_mixers; i++) {
			struct dpu_hw_dspp *dspp = cstate->mixers[i].hw_dspp;

			if (!dspp || !dspp->ops.setup_pcc || !dspp->ops.setup_gc ||
			    dspp->cap->sblk->pcc.version != 0x40000 ||
			    dspp->idx < DSPP_0 || dspp->idx > DSPP_3)
				return -EOPNOTSUPP;
		}
	}

	rc = dpu_crtc_normalize_fod_stages(crtc, crtc_state);
	if (rc < 0)
		return rc;

	if (crtc_state->planes_changed || crtc_state->zpos_changed) {
		if (dpu_use_virtual_planes)
			rc = dpu_crtc_reassign_planes(crtc, crtc_state);
		else
			rc = dpu_crtc_assign_planes(crtc, crtc_state);
		if (rc < 0)
			return rc;
	}

	if (!crtc_state->enable || !drm_atomic_crtc_effectively_active(crtc_state)) {
		DRM_DEBUG_ATOMIC("crtc%d -> enable %d, active %d, skip atomic_check\n",
				crtc->base.id, crtc_state->enable,
				crtc_state->active);
		memset(&cstate->new_perf, 0, sizeof(cstate->new_perf));
		cstate->legacy_split_bw = false;
		cstate->fingerprint_request = DPU_FINGERPRINT_OFF;
		cstate->fingerprint_doze = false;
		cstate->fingerprint_press_requested = false;
		cstate->fingerprint_press_visible = false;
		cstate->fingerprint_dim_alpha = 0;
		cstate->fingerprint_dim_stage = DPU_STAGE_BASE;
		cstate->fingerprint_result = 0;
		cstate->dc_dimming = (struct msm_dpu_dc_dimming){};
		cstate->dc_result = 0;
		return 0;
	}

	DRM_DEBUG_ATOMIC("%s: check\n", dpu_crtc->name);

	if (cstate->num_mixers) {
		rc = _dpu_crtc_check_and_setup_lm_bounds(crtc, crtc_state);
		if (rc)
			return rc;
	}

	rc = dpu_crtc_check_fingerprint_dim(cstate);
	if (rc)
		return rc;
	if (!cstate->dc_internal_commit) {
		u64 now_ns = ktime_get_mono_fast_ns();

		atomic64_set(&dpu_crtc->last_sf_commit_ns, now_ns);
		atomic64_set(&dpu_kms->last_sf_commit_ns, now_ns);
	}
	dpu_crtc_check_dc_dimming(cstate);

	/* FIXME: move this to dpu_plane_atomic_check? */
	drm_atomic_crtc_state_for_each_plane_state(plane, pstate, crtc_state) {
		struct dpu_plane_state *dpu_pstate = to_dpu_plane_state(pstate);

		if (IS_ERR_OR_NULL(pstate)) {
			rc = PTR_ERR(pstate);
			DPU_ERROR("%s: failed to get plane%d state, %d\n",
					dpu_crtc->name, plane->base.id, rc);
			return rc;
		}

		if (!pstate->visible)
			continue;

		protected_scanout |= dpu_pstate->protected_scanout;
		dpu_pstate->needs_dirtyfb = needs_dirtyfb;
	}

	if (protected_scanout && !dpu_crtc_has_only_internal_output(crtc_state))
		return -EACCES;

	return 0;
}

static enum drm_mode_status dpu_crtc_mode_valid(struct drm_crtc *crtc,
						const struct drm_display_mode *mode)
{
	struct dpu_kms *dpu_kms = _dpu_crtc_get_kms(crtc);
	u64 adjusted_mode_clk;

	/* if there is no 3d_mux block we cannot merge LMs so we cannot
	 * split the large layer into 2 LMs, filter out such modes
	 */
	if (!dpu_kms->catalog->caps->has_3d_merge &&
	    mode->hdisplay > dpu_kms->catalog->caps->max_mixer_width)
		return MODE_BAD_HVALUE;

	adjusted_mode_clk = dpu_core_perf_adjusted_mode_clk(mode->clock,
							    dpu_kms->perf.perf_cfg);

	if (dpu_kms->catalog->caps->has_3d_merge)
		adjusted_mode_clk /= 2;

	/*
	 * The given mode, adjusted for the perf clock factor, should not exceed
	 * the max core clock rate
	 */
	if (dpu_kms->perf.max_core_clk_rate < adjusted_mode_clk * 1000)
		return MODE_CLOCK_HIGH;

	/*
	 * max crtc width is equal to the max mixer width * 2 and max height is 4K
	 */
	return drm_mode_validate_size(mode,
				      2 * dpu_kms->catalog->caps->max_mixer_width,
				      4096);
}

/**
 * dpu_crtc_vblank - enable or disable vblanks for this crtc
 * @crtc: Pointer to drm crtc object
 * @en: true to enable vblanks, false to disable
 */
int dpu_crtc_vblank(struct drm_crtc *crtc, bool en)
{
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct drm_encoder *enc;

	trace_dpu_crtc_vblank(DRMID(&dpu_crtc->base), en, dpu_crtc);

	/*
	 * Normally we would iterate through encoder_mask in crtc state to find
	 * attached encoders. In this case, we might be disabling vblank _after_
	 * encoder_mask has been cleared.
	 *
	 * Instead, we "assign" a crtc to the encoder in enable and clear it in
	 * disable (which is also after encoder_mask is cleared). So instead of
	 * using encoder mask, we'll ask the encoder to toggle itself iff it's
	 * currently assigned to our crtc.
	 *
	 * Note also that this function cannot be called while crtc is disabled
	 * since we use drm_crtc_vblank_on/off. So we don't need to worry
	 * about the assigned crtcs being inconsistent with the current state
	 * (which means no need to worry about modeset locks).
	 */
	list_for_each_entry(enc, &crtc->dev->mode_config.encoder_list, head) {
		trace_dpu_crtc_vblank_enable(DRMID(crtc), DRMID(enc), en,
					     dpu_crtc);

		dpu_encoder_toggle_vblank_for_crtc(enc, crtc, en);
	}

	return 0;
}

/**
 * dpu_crtc_get_num_lm - Get mixer number in this CRTC pipeline
 * @state: Pointer to drm crtc state object
 */
unsigned int dpu_crtc_get_num_lm(const struct drm_crtc_state *state)
{
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(state);

	return cstate->num_mixers;
}

#ifdef CONFIG_DEBUG_FS
static int _dpu_debugfs_status_show(struct seq_file *s, void *data)
{
	struct dpu_crtc *dpu_crtc;
	struct dpu_plane_state *pstate = NULL;
	struct dpu_crtc_mixer *m;

	struct drm_crtc *crtc;
	struct drm_plane *plane;
	struct drm_display_mode *mode;
	struct drm_framebuffer *fb;
	struct drm_plane_state *state;
	struct dpu_crtc_state *cstate;

	int i, out_width;

	dpu_crtc = s->private;
	crtc = &dpu_crtc->base;

	drm_modeset_lock_all(crtc->dev);
	cstate = to_dpu_crtc_state(crtc->state);

	mode = &crtc->state->adjusted_mode;
	out_width = mode->hdisplay / cstate->num_mixers;

	seq_printf(s, "crtc:%d width:%d height:%d\n", crtc->base.id,
				mode->hdisplay, mode->vdisplay);

	seq_puts(s, "\n");

	for (i = 0; i < cstate->num_mixers; ++i) {
		m = &cstate->mixers[i];
		seq_printf(s, "\tmixer:%d ctl:%d width:%d height:%d\n",
			m->hw_lm->idx - LM_0, m->lm_ctl->idx - CTL_0,
			out_width, mode->vdisplay);
	}

	seq_puts(s, "\n");

	drm_atomic_crtc_for_each_plane(plane, crtc) {
		pstate = to_dpu_plane_state(plane->state);
		state = plane->state;

		if (!pstate || !state)
			continue;

		seq_printf(s, "\tplane:%u stage:%d\n", plane->base.id,
			pstate->stage);

		if (plane->state->fb) {
			fb = plane->state->fb;

			seq_printf(s, "\tfb:%d image format:%4.4s wxh:%ux%u ",
				fb->base.id, (char *) &fb->format->format,
				fb->width, fb->height);
			for (i = 0; i < ARRAY_SIZE(fb->format->cpp); ++i)
				seq_printf(s, "cpp[%d]:%u ",
						i, fb->format->cpp[i]);
			seq_puts(s, "\n\t");

			seq_printf(s, "modifier:%8llu ", fb->modifier);
			seq_puts(s, "\n");

			seq_puts(s, "\t");
			for (i = 0; i < ARRAY_SIZE(fb->pitches); i++)
				seq_printf(s, "pitches[%d]:%8u ", i,
							fb->pitches[i]);
			seq_puts(s, "\n");

			seq_puts(s, "\t");
			for (i = 0; i < ARRAY_SIZE(fb->offsets); i++)
				seq_printf(s, "offsets[%d]:%8u ", i,
							fb->offsets[i]);
			seq_puts(s, "\n");
		}

		seq_printf(s, "\tsrc_x:%4d src_y:%4d src_w:%4d src_h:%4d\n",
			state->src_x, state->src_y, state->src_w, state->src_h);

		seq_printf(s, "\tdst x:%4d dst_y:%4d dst_w:%4d dst_h:%4d\n",
			state->crtc_x, state->crtc_y, state->crtc_w,
			state->crtc_h);

		for (i = 0; i < PIPES_PER_PLANE; i++) {
			if (!pstate->pipe[i].sspp)
				continue;
			seq_printf(s, "\tsspp[%d]:%s\n",
				   i, pstate->pipe[i].sspp->cap->name);
			seq_printf(s, "\tmultirect[%d]: mode: %d index: %d\n",
				   i, pstate->pipe[i].multirect_mode,
				   pstate->pipe[i].multirect_index);
		}

		seq_puts(s, "\n");
	}
	if (dpu_crtc->vblank_cb_count) {
		ktime_t diff = ktime_sub(ktime_get(), dpu_crtc->vblank_cb_time);
		s64 diff_ms = ktime_to_ms(diff);
		s64 fps = diff_ms ? div_s64(
				dpu_crtc->vblank_cb_count * 1000, diff_ms) : 0;

		seq_printf(s,
			"vblank fps:%lld count:%u total:%llums total_framecount:%llu\n",
				fps, dpu_crtc->vblank_cb_count,
				ktime_to_ms(diff), dpu_crtc->play_count);

		/* reset time & count for next measurement */
		dpu_crtc->vblank_cb_count = 0;
		dpu_crtc->vblank_cb_time = ktime_set(0, 0);
	}

	drm_modeset_unlock_all(crtc->dev);

	return 0;
}

DEFINE_SHOW_ATTRIBUTE(_dpu_debugfs_status);

static int dpu_crtc_debugfs_state_show(struct seq_file *s, void *v)
{
	struct drm_crtc *crtc = s->private;
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);

	seq_printf(s, "client type: %d\n", dpu_crtc_get_client_type(crtc));
	seq_printf(s, "intf_mode: %d\n", dpu_crtc_get_intf_mode(crtc));
	seq_printf(s, "core_clk_rate: %llu\n",
			dpu_crtc->cur_perf.core_clk_rate);
	seq_printf(s, "bw_ctl: %uk\n",
		   (u32)DIV_ROUND_UP_ULL(dpu_crtc->cur_perf.bw_ctl, 1000));
	seq_printf(s, "max_per_pipe_ib: %u\n",
				dpu_crtc->cur_perf.max_per_pipe_ib);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dpu_crtc_debugfs_state);

static int _dpu_crtc_init_debugfs(struct drm_crtc *crtc)
{
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);

	debugfs_create_file("status", 0400,
			crtc->debugfs_entry,
			dpu_crtc, &_dpu_debugfs_status_fops);
	debugfs_create_file("state", 0600,
			crtc->debugfs_entry,
			&dpu_crtc->base,
			&dpu_crtc_debugfs_state_fops);

	return 0;
}
#else
static int _dpu_crtc_init_debugfs(struct drm_crtc *crtc)
{
	return 0;
}
#endif /* CONFIG_DEBUG_FS */

static void dpu_crtc_boot_report(struct work_struct *work)
{
	static const char fmt[] =
		"CRTC %u on=%u kickoff=%llu pending=%d done=%u vblank=%u wait_plane=%u level=%d\n";
	struct dpu_crtc *dpu_crtc = container_of(to_delayed_work(work),
						 struct dpu_crtc, boot_report);
	struct drm_crtc *crtc = &dpu_crtc->base;
	u64 frames = READ_ONCE(dpu_crtc->play_count);

	/* Sample software counters even when no further commit can run. */
	if (!drm_crtc_index(crtc) || frames)
		ramoops_boot_progress(fmt, crtc->base.id, READ_ONCE(dpu_crtc->enabled), frames,
				      atomic_read(&dpu_crtc->frame_pending),
				      READ_ONCE(dpu_crtc->pp_done_count),
				      READ_ONCE(dpu_crtc->vblank_cb_count),
				      READ_ONCE(dpu_crtc->input_wait_plane),
				      READ_ONCE(console_loglevel));

	if (ktime_get_boottime_seconds() < DPU_BOOT_REPORT_SECONDS)
		schedule_delayed_work(&dpu_crtc->boot_report, HZ);
}

static void dpu_crtc_stop_boot_report(struct drm_device *dev, void *data)
{
	cancel_delayed_work_sync(data);
}

static ssize_t vsync_event_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct dpu_crtc *dpu_crtc = dev_get_drvdata(dev);
	ktime_t ts = READ_ONCE(dpu_crtc->vblank_last_cb_time);

	return sysfs_emit(buf, "VSYNC=%llu\n", (u64)ktime_to_ns(ts));
}
static DEVICE_ATTR_RO(vsync_event);

static struct attribute *dpu_crtc_sde_attrs[] = {
	&dev_attr_vsync_event.attr,
	NULL,
};
ATTRIBUTE_GROUPS(dpu_crtc_sde);

static void dpu_crtc_sde_register(struct drm_crtc *crtc)
{
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct device *parent;
	struct device *kdev;
	struct kernfs_node *sf;
	unsigned long flags;

	if (!oneplus_sm8150_machine() || !crtc->dev->primary ||
	    !crtc->dev->primary->kdev || dpu_crtc->sde_kdev)
		return;

	parent = crtc->dev->primary->kdev;
	kdev = device_create_with_groups(parent->class, parent, MKDEV(0, 0),
					 dpu_crtc, dpu_crtc_sde_groups,
					 "sde-crtc-%d", crtc->index);
	if (IS_ERR(kdev)) {
		DPU_ERROR("failed to create sde-crtc-%d sysfs: %ld\n",
			  crtc->index, PTR_ERR(kdev));
		return;
	}

	sf = sysfs_get_dirent(kdev->kobj.sd, "vsync_event");
	if (!sf) {
		DPU_ERROR("failed to get sde-crtc-%d vsync_event dirent\n",
			  crtc->index);
		device_unregister(kdev);
		return;
	}

	dpu_crtc->sde_kdev = kdev;
	spin_lock_irqsave(&dpu_crtc->event_lock, flags);
	dpu_crtc->vsync_event_sf = sf;
	spin_unlock_irqrestore(&dpu_crtc->event_lock, flags);
}

static void dpu_crtc_early_unregister(struct drm_crtc *crtc)
{
	struct dpu_crtc *dpu_crtc = to_dpu_crtc(crtc);
	struct kernfs_node *sf;
	unsigned long flags;

	spin_lock_irqsave(&dpu_crtc->event_lock, flags);
	sf = dpu_crtc->vsync_event_sf;
	dpu_crtc->vsync_event_sf = NULL;
	spin_unlock_irqrestore(&dpu_crtc->event_lock, flags);

	if (sf)
		sysfs_put(sf);
	if (dpu_crtc->sde_kdev) {
		device_unregister(dpu_crtc->sde_kdev);
		dpu_crtc->sde_kdev = NULL;
	}
}

static int dpu_crtc_late_register(struct drm_crtc *crtc)
{
	dpu_crtc_sde_register(crtc);

	if (crtc->legacy_output_fence_property &&
	    ktime_get_boottime_seconds() < DPU_BOOT_REPORT_SECONDS) {
		struct delayed_work *report = &to_dpu_crtc(crtc)->boot_report;

		INIT_DELAYED_WORK(report, dpu_crtc_boot_report);
		if (!drmm_add_action(crtc->dev, dpu_crtc_stop_boot_report, report))
			schedule_delayed_work(report, HZ);
	}

	return _dpu_crtc_init_debugfs(crtc);
}

static int dpu_crtc_attach_sde_colors(struct drm_crtc *crtc)
{
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);
	struct drm_device *dev = crtc->dev;

	for (int i = 0; i < DPU_SDE_COLOR_COUNT; i++) {
		struct drm_property **prop = &kms->legacy_color[i];
		const char *name = dpu_sde_colors[i].name;

		if (!*prop) {
			if (i == DPU_SDE_VLUT)
				*prop = drm_property_create_range(dev, 0, name, 0, U64_MAX);
			else
				*prop = drm_property_create(dev, DRM_MODE_PROP_BLOB, name, 0);
			if (!*prop)
				return -ENOMEM;
		}
		drm_object_attach_property(&crtc->base, *prop, 0);
	}
	return 0;
}

static int dpu_crtc_color_index(struct drm_crtc *crtc, struct drm_property *property)
{
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);

	for (int i = 0; i < DPU_SDE_COLOR_COUNT; i++)
		if (kms->legacy_color[i] == property)
			return i;

	return -ENOENT;
}

static int dpu_crtc_perf_index(struct drm_crtc *crtc, struct drm_property *property)
{
	struct dpu_kms *kms = _dpu_crtc_get_kms(crtc);

	for (int i = 0; i < DPU_SDE_PERF_COUNT; i++)
		if (kms->legacy_perf[i] == property)
			return i;

	return -EINVAL;
}

/*
 * SDE VLUT v1 takes a userspace pointer instead of a blob ID. Snapshot
 * the table during property assignment, including when the same address
 * is reused for a later frame. Never carry a pointer into the commit.
 */
static int dpu_crtc_set_vlut(struct drm_crtc *crtc, struct drm_crtc_state *state, u64 val)
{
	struct dpu_crtc_state *cstate = to_dpu_crtc_state(state);
	struct drm_property_blob **dst = &cstate->legacy_color[DPU_SDE_VLUT];
	struct drm_property_blob *blob = NULL;

	if (val) {
		size_t len = dpu_sde_colors[DPU_SDE_VLUT].size;
		void *data = memdup_user(u64_to_user_ptr(val), len);

		if (IS_ERR(data))
			return PTR_ERR(data);
		blob = drm_property_create_blob(crtc->dev, len, data);
		kfree(data);
		if (IS_ERR(blob))
			return PTR_ERR(blob);
	}

	state->color_mgmt_changed |= drm_property_replace_blob(dst, blob);
	drm_property_blob_put(blob);
	return 0;
}

static int dpu_crtc_atomic_set_property(struct drm_crtc *crtc, struct drm_crtc_state *state,
					struct drm_property *property, u64 val)
{
	int idx = dpu_crtc_color_index(crtc, property);

	if (idx >= 0) {
		struct dpu_crtc_state *cstate = to_dpu_crtc_state(state);
		bool replaced = false;
		int ret;

		if (idx == DPU_SDE_VLUT)
			return dpu_crtc_set_vlut(crtc, state, val);
		if (val > U32_MAX)
			return -EINVAL;
		ret = drm_property_replace_blob_from_id(crtc->dev, &cstate->legacy_color[idx],
							val, -1, dpu_sde_colors[idx].size, -1,
							&replaced);
		state->color_mgmt_changed |= replaced;
		return ret;
	}

	idx = dpu_crtc_perf_index(crtc, property);
	if (idx < 0)
		return idx;

	if (idx >= DPU_SDE_LLCC_AB)
		to_dpu_crtc_state(state)->legacy_split_bw = true;
	to_dpu_crtc_state(state)->legacy_perf[idx] = val;
	return 0;
}

static int dpu_crtc_atomic_get_property(struct drm_crtc *crtc, const struct drm_crtc_state *state,
					struct drm_property *property, u64 *val)
{
	int idx = dpu_crtc_color_index(crtc, property);

	if (idx >= 0) {
		const struct dpu_crtc_state *cstate = to_dpu_crtc_state(state);
		const struct drm_property_blob *blob = cstate->legacy_color[idx];

		/* Pointer properties are write-only. */
		*val = blob && idx != DPU_SDE_VLUT ? blob->base.id : 0;
		return 0;
	}

	idx = dpu_crtc_perf_index(crtc, property);
	if (idx < 0)
		return idx;

	*val = to_dpu_crtc_state(state)->legacy_perf[idx];
	return 0;
}

static const struct drm_crtc_funcs dpu_crtc_funcs = {
	.atomic_set_property = dpu_crtc_atomic_set_property,
	.atomic_get_property = dpu_crtc_atomic_get_property,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.reset = dpu_crtc_reset,
	.atomic_duplicate_state = dpu_crtc_duplicate_state,
	.atomic_destroy_state = dpu_crtc_destroy_state,
	.atomic_print_state = dpu_crtc_atomic_print_state,
	.late_register = dpu_crtc_late_register,
	.early_unregister = dpu_crtc_early_unregister,
	.verify_crc_source = dpu_crtc_verify_crc_source,
	.set_crc_source = dpu_crtc_set_crc_source,
	.enable_vblank  = msm_crtc_enable_vblank,
	.disable_vblank = msm_crtc_disable_vblank,
	.get_vblank_timestamp = drm_crtc_vblank_helper_get_vblank_timestamp,
	.get_vblank_counter = dpu_crtc_get_vblank_counter,
};

int msm_dpu_set_fingerprint_request(struct drm_connector *connector,
				    enum msm_dpu_fingerprint_request request, bool enable)
{
	struct drm_device *dev = connector->dev;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_crtc_state *crtc_state;
	struct drm_atomic_commit *state;
	struct drm_crtc *crtc;
	struct dpu_crtc_state *cstate;
	struct dpu_kms *kms;
	int ret;

	if (connector->connector_type != DRM_MODE_CONNECTOR_DSI)
		return -EOPNOTSUPP;

	kms = dpu_kms_oneplus_connector(connector);
	if (kms && READ_ONCE(kms->fingerprint_connector) == connector) {
		bool *slot = NULL;

		switch (request) {
		case MSM_DPU_FINGERPRINT_DIM:
			if (!enable && !READ_ONCE(kms->fingerprint_press_active))
				slot = &kms->fingerprint_dim_active;
			break;
		case MSM_DPU_FINGERPRINT_PRESS:
			slot = &kms->fingerprint_press_active;
			break;
		default:
			break;
		}
		if (slot && READ_ONCE(*slot) == enable)
			return 0;
	}

	DRM_MODESET_LOCK_ALL_BEGIN(dev, ctx, DRM_MODESET_ACQUIRE_INTERRUPTIBLE, ret);
	crtc = connector->state ? connector->state->crtc : NULL;
	if (!crtc || !crtc->state->active) {
		ret = enable ? -EPIPE : 0;
		goto unlock;
	}
	if (crtc->funcs != &dpu_crtc_funcs || !_dpu_crtc_get_kms(crtc)->plane_cust) {
		ret = -EOPNOTSUPP;
		goto unlock;
	}
	kms = _dpu_crtc_get_kms(crtc);
	scoped_guard(mutex, &kms->fingerprint_lock) {
		if (kms->fingerprint_connector != connector) {
			ret = -ENODEV;
			goto unlock;
		}
	}

	/* The Goodix HAL also writes 2 during normal-screen authentication. */
	if (request == MSM_DPU_FINGERPRINT_DIM_DOZE &&
	    connector->state->legacy_lp_mode == DRM_CONNECTOR_LEGACY_LP_ON)
		goto unlock;

	state = drm_atomic_commit_alloc(dev);
	if (!state) {
		ret = -ENOMEM;
		goto unlock;
	}
	state->acquire_ctx = &ctx;
	state->allow_modeset = false;
	crtc_state = drm_atomic_get_crtc_state(state, crtc);
	if (IS_ERR(crtc_state)) {
		ret = PTR_ERR(crtc_state);
		goto put;
	}
	cstate = to_dpu_crtc_state(crtc_state);
	switch (request) {
	case MSM_DPU_FINGERPRINT_DIM:
		cstate->fingerprint_request = enable ? DPU_FINGERPRINT_DIM_NORMAL :
						       DPU_FINGERPRINT_OFF;
		if (!enable)
			cstate->fingerprint_press_requested = false;
		break;
	case MSM_DPU_FINGERPRINT_DIM_DOZE:
		cstate->fingerprint_request = DPU_FINGERPRINT_DIM_DOZE;
		cstate->fingerprint_press_requested = true;
		break;
	case MSM_DPU_FINGERPRINT_AUTH_DONE:
		cstate->fingerprint_request = DPU_FINGERPRINT_AUTH_DONE;
		cstate->fingerprint_press_requested = false;
		break;
	case MSM_DPU_FINGERPRINT_PRESS:
		cstate->fingerprint_press_requested = enable;
		break;
	default:
		ret = -EINVAL;
		goto put;
	}

	ret = drm_atomic_add_affected_planes(state, crtc);
	if (!ret)
		ret = drm_atomic_commit(state);
	if (!ret) {
		dpu_crtc_sync_fingerprint_active(kms, cstate);
		ret = READ_ONCE(cstate->fingerprint_result);
		if (!ret && enable &&
		    (request == MSM_DPU_FINGERPRINT_DIM ||
		     request == MSM_DPU_FINGERPRINT_DIM_DOZE) &&
		    cstate->fingerprint_request == DPU_FINGERPRINT_OFF)
			ret = -EPIPE;
	}
put:
	drm_atomic_commit_put(state);
unlock:
	DRM_MODESET_LOCK_ALL_END(dev, ctx, ret);
	return ret;
}
EXPORT_SYMBOL_GPL(msm_dpu_set_fingerprint_request);

int msm_dpu_update_dc_dimming(struct drm_connector *connector)
{
	struct drm_device *dev = connector->dev;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_crtc_state *crtc_state;
	struct drm_atomic_commit *state;
	struct drm_crtc *crtc;
	int ret;

	DRM_MODESET_LOCK_ALL_BEGIN(dev, ctx, DRM_MODESET_ACQUIRE_INTERRUPTIBLE, ret);
	crtc = connector->state ? connector->state->crtc : NULL;
	if (!crtc || !crtc->state->active)
		goto unlock;
	if (crtc->funcs != &dpu_crtc_funcs || !_dpu_crtc_get_kms(crtc)->plane_cust) {
		ret = -EOPNOTSUPP;
		goto unlock;
	}

	state = drm_atomic_commit_alloc(dev);
	if (!state) {
		ret = -ENOMEM;
		goto unlock;
	}
	state->acquire_ctx = &ctx;
	state->allow_modeset = false;
	crtc_state = drm_atomic_get_crtc_state(state, crtc);
	if (IS_ERR(crtc_state)) {
		ret = PTR_ERR(crtc_state);
		goto put;
	}
	to_dpu_crtc_state(crtc_state)->dc_internal_commit = true;
	ret = drm_atomic_add_affected_planes(state, crtc);
	if (!ret)
		ret = drm_atomic_commit(state);
	if (!ret)
		ret = READ_ONCE(to_dpu_crtc_state(crtc_state)->dc_result);
put:
	drm_atomic_commit_put(state);
unlock:
	DRM_MODESET_LOCK_ALL_END(dev, ctx, ret);
	return ret;
}
EXPORT_SYMBOL_GPL(msm_dpu_update_dc_dimming);

bool msm_dpu_dc_dimming_commit_active(struct drm_connector *connector)
{
	struct dpu_kms *kms = dpu_kms_oneplus_connector(connector);
	u64 last_ns, now_ns;

	if (!kms)
		return false;

	last_ns = atomic64_read(&kms->last_sf_commit_ns);
	if (!last_ns)
		return false;

	now_ns = ktime_get_mono_fast_ns();
	return now_ns >= last_ns && (now_ns - last_ns) < 35 * NSEC_PER_MSEC;
}
EXPORT_SYMBOL_GPL(msm_dpu_dc_dimming_commit_active);

int msm_dpu_set_dither(struct drm_connector *connector, bool enable)
{
	struct drm_device *dev = connector->dev;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_encoder *encoder;
	struct drm_crtc *crtc;
	struct dpu_kms *kms;
	int ret;

	DRM_MODESET_LOCK_ALL_BEGIN(dev, ctx, DRM_MODESET_ACQUIRE_INTERRUPTIBLE, ret);
	crtc = connector->state ? connector->state->crtc : NULL;
	if (!crtc || crtc->funcs != &dpu_crtc_funcs) {
		ret = 0;
		goto unlock;
	}
	kms = _dpu_crtc_get_kms(crtc);
	WRITE_ONCE(kms->dither_enabled, enable);
	if (crtc->state && crtc->state->active) {
		u8 dither_mode = dpu_crtc_get_dither_mode(crtc);

		to_dpu_crtc(crtc)->applied_dc_dither = dither_mode;
		drm_for_each_encoder_mask(encoder, dev, crtc->state->encoder_mask)
			dpu_encoder_set_dither(encoder, dither_mode > 0,
					       dither_mode > 1);
	}
	ret = 0;
unlock:
	DRM_MODESET_LOCK_ALL_END(dev, ctx, ret);
	return ret;
}
EXPORT_SYMBOL_GPL(msm_dpu_set_dither);

static const struct drm_crtc_helper_funcs dpu_crtc_helper_funcs = {
	.atomic_disable = dpu_crtc_disable,
	.atomic_enable = dpu_crtc_enable,
	.atomic_check = dpu_crtc_atomic_check,
	.atomic_begin = dpu_crtc_atomic_begin,
	.atomic_flush = dpu_crtc_atomic_flush,
	.mode_valid = dpu_crtc_mode_valid,
	.get_scanout_position = dpu_crtc_get_scanout_position,
};

/**
 * dpu_crtc_init - create a new crtc object
 * @dev: dpu device
 * @plane: base plane
 * @cursor: cursor plane
 * @return: new crtc object or error
 *
 * initialize CRTC
 */
struct drm_crtc *dpu_crtc_init(struct drm_device *dev, struct drm_plane *plane,
				struct drm_plane *cursor)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct dpu_kms *dpu_kms = to_dpu_kms(priv->kms);
	struct drm_crtc *crtc = NULL;
	struct dpu_crtc *dpu_crtc;
	int i, ret;

	dpu_crtc = drmm_crtc_alloc_with_planes(dev, struct dpu_crtc, base,
					       plane, cursor,
					       &dpu_crtc_funcs,
					       NULL);

	if (IS_ERR(dpu_crtc))
		return ERR_CAST(dpu_crtc);

	crtc = &dpu_crtc->base;
	crtc->dev = dev;

	if (oneplus_sm8150_machine()) {
		ret = drm_crtc_attach_legacy_output_fence(crtc);
		if (ret)
			return ERR_PTR(ret);

		for (i = 0; i < DPU_SDE_PERF_COUNT; i++)
			drm_object_attach_property(&crtc->base, dpu_kms->legacy_perf[i], 0);

		if (dpu_kms->catalog == &dpu_sm8150_cfg) {
			ret = dpu_crtc_attach_sde_colors(crtc);
			if (ret)
				return ERR_PTR(ret);
		}
	}

	spin_lock_init(&dpu_crtc->spin_lock);
	atomic_set(&dpu_crtc->frame_pending, 0);

	init_completion(&dpu_crtc->frame_done_comp);

	INIT_LIST_HEAD(&dpu_crtc->frame_event_list);

	for (i = 0; i < ARRAY_SIZE(dpu_crtc->frame_events); i++) {
		INIT_LIST_HEAD(&dpu_crtc->frame_events[i].list);
		list_add(&dpu_crtc->frame_events[i].list,
				&dpu_crtc->frame_event_list);
		kthread_init_work(&dpu_crtc->frame_events[i].work,
				dpu_crtc_frame_event_work);
	}

	drm_crtc_helper_add(crtc, &dpu_crtc_helper_funcs);

	if (dpu_kms->catalog->dspp_count) {
		const struct dpu_dspp_cfg *dspp = &dpu_kms->catalog->dspp[0];

		if (dspp->sblk->gc.base) {
			drm_mode_crtc_set_gamma_size(crtc, DPU_GAMMA_LUT_SIZE);
			drm_crtc_enable_color_mgmt(crtc, 0, true, DPU_GAMMA_LUT_SIZE);
		} else {
			drm_crtc_enable_color_mgmt(crtc, 0, true, 0);
		}
	}

	/* save user friendly CRTC name for later */
	snprintf(dpu_crtc->name, DPU_CRTC_NAME_SIZE, "crtc%u", crtc->base.id);

	/* initialize event handling */
	spin_lock_init(&dpu_crtc->event_lock);

	ret = drm_self_refresh_helper_init(crtc);
	if (ret) {
		DPU_ERROR("Failed to initialize %s with self-refresh helpers %d\n",
			crtc->name, ret);
		return ERR_PTR(ret);
	}

	DRM_DEBUG_KMS("%s: successfully initialized crtc\n", dpu_crtc->name);
	return crtc;
}
