// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2016-2018, The Linux Foundation. All rights reserved.
 */

#define pr_fmt(fmt)	"[drm:%s:%d] " fmt, __func__, __LINE__

#include <linux/debugfs.h>
#include <linux/errno.h>
#include <linux/mutex.h>
#include <linux/pm_opp.h>
#include <linux/sort.h>
#include <linux/clk.h>
#include <linux/bitmap.h>

#include <drm/drm_modeset_lock.h>

#include "dpu_kms.h"
#include "dpu_trace.h"
#include "dpu_crtc.h"
#include "dpu_core_perf.h"

/**
 * enum dpu_perf_mode - performance tuning mode
 * @DPU_PERF_MODE_NORMAL: performance controlled by user mode client
 * @DPU_PERF_MODE_MINIMUM: performance bounded by minimum setting
 * @DPU_PERF_MODE_FIXED: performance bounded by fixed setting
 * @DPU_PERF_MODE_MAX: maximum value, used for error checking
 */
enum dpu_perf_mode {
	DPU_PERF_MODE_NORMAL,
	DPU_PERF_MODE_MINIMUM,
	DPU_PERF_MODE_FIXED,
	DPU_PERF_MODE_MAX
};

/**
 * dpu_core_perf_adjusted_mode_clk - Adjust given mode clock rate according to
 *   the perf clock factor.
 * @mode_clk_rate: unadjusted mode clock rate
 * @perf_cfg: performance configuration
 */
u64 dpu_core_perf_adjusted_mode_clk(u64 mode_clk_rate,
				    const struct dpu_perf_cfg *perf_cfg)
{
	u32 clk_factor;

	clk_factor = perf_cfg->clk_inefficiency_factor;
	if (clk_factor) {
		mode_clk_rate *= clk_factor;
		do_div(mode_clk_rate, 100);
	}

	return mode_clk_rate;
}

static struct dpu_kms *_dpu_crtc_get_kms(struct drm_crtc *crtc)
{
	struct msm_drm_private *priv;
	priv = crtc->dev->dev_private;
	return to_dpu_kms(priv->kms);
}

static void _dpu_core_perf_calc_crtc(const struct dpu_perf_cfg *perf_cfg,
				     struct drm_crtc_state *state,
				     struct dpu_core_perf_params *perf)
{
	const struct drm_display_mode *mode = &state->adjusted_mode;
	const struct drm_plane_state *plane_state;
	struct drm_plane *plane;

	perf->bw_ctl = 0;
	perf->max_per_pipe_ib = perf_cfg->min_dram_ib;
	perf->core_clk_rate = (u64)mode->vtotal * mode->hdisplay * drm_mode_vrefresh(mode);

	drm_atomic_crtc_state_for_each_plane_state(plane, plane_state, state)
		dpu_plane_calc_perf(plane_state, mode, perf);

	if (perf_cfg->bw_inefficiency_factor) {
		perf->bw_ctl *= perf_cfg->bw_inefficiency_factor;
		do_div(perf->bw_ctl, 100);
	}

	perf->core_clk_rate = dpu_core_perf_adjusted_mode_clk(perf->core_clk_rate, perf_cfg);
	DRM_DEBUG_ATOMIC(
		"crtc=%d clk_rate=%llu core_ib=%u core_ab=%u\n",
			state->crtc->base.id, perf->core_clk_rate,
			perf->max_per_pipe_ib,
			(u32)DIV_ROUND_UP_ULL(perf->bw_ctl, 1000));
}

static void dpu_core_perf_apply_sde(const struct dpu_kms *kms, struct dpu_crtc_state *state)
{
	struct dpu_core_perf_params *perf = &state->new_perf;
	const u64 *vote = state->legacy_perf;
	u64 limit = 1000ULL * kms->perf.perf_cfg->max_bw_high;
	u64 ab, ib;

	perf->core_clk_rate = max(perf->core_clk_rate,
				  min(vote[DPU_SDE_CORE_CLK], kms->perf.max_core_clk_rate));
	if (!kms->num_paths)
		return;

	/* Unsplit clients request the full core peak on each shared link. */
	ab = vote[DPU_SDE_CORE_AB];
	ib = vote[DPU_SDE_CORE_IB];
	if (state->legacy_split_bw) {
		ab = max3(ab, vote[DPU_SDE_LLCC_AB], vote[DPU_SDE_DRAM_AB]);
		ib = DIV_ROUND_UP_ULL(min(ib, limit), kms->num_paths);
		ib = max3(ib, vote[DPU_SDE_LLCC_IB], vote[DPU_SDE_DRAM_IB]);
	}

	perf->bw_ctl = max(perf->bw_ctl, min(ab, limit));
	perf->max_per_pipe_ib = max_t(u32, perf->max_per_pipe_ib,
				      DIV_ROUND_UP_ULL(min(ib, limit), 1000));
}

static void dpu_core_perf_aggregate(struct drm_crtc *crtc,
				    const struct dpu_core_perf_params *vote,
				    struct dpu_core_perf_params *perf)
{
	enum dpu_crtc_client_type curr_client_type = dpu_crtc_get_client_type(crtc);
	struct drm_crtc *tmp_crtc;

	drm_for_each_crtc(tmp_crtc, crtc->dev) {
		if (tmp_crtc->enabled &&
		    curr_client_type == dpu_crtc_get_client_type(tmp_crtc)) {
			/* Other CRTCs may still be scanning out their previous frame. */
			const struct dpu_core_perf_params *cur = tmp_crtc == crtc ? vote :
				&to_dpu_crtc(tmp_crtc)->cur_perf;

			perf->max_per_pipe_ib = max(perf->max_per_pipe_ib,
						    cur->max_per_pipe_ib);

			perf->bw_ctl += cur->bw_ctl;

			DRM_DEBUG_ATOMIC("crtc=%d bw=%llu\n",
					 tmp_crtc->base.id,
					 cur->bw_ctl);
		}
	}
}

/**
 * dpu_core_perf_atomic_check - validate the aggregate bandwidth of a commit
 * @kms: DPU device
 * @commit: atomic commit with the assigned display resources
 * Return: zero if success, or error code otherwise
 */
int dpu_core_perf_atomic_check(struct dpu_kms *kms,
			       struct drm_atomic_commit *commit)
{
	const struct dpu_perf_cfg *cfg = kms->perf.perf_cfg;
	struct drm_crtc_state *state;
	struct drm_crtc *crtc;
	bool check_bw = false;
	u64 bw = 0;
	int i, ret;

	for_each_new_crtc_in_state(commit, crtc, state, i) {
		if (!state->enable || !drm_atomic_crtc_effectively_active(state) ||
		    dpu_crtc_get_client_type(crtc) == NRT_CLIENT)
			continue;

		_dpu_core_perf_calc_crtc(cfg, state, &to_dpu_crtc_state(state)->new_perf);
		if (kms->legacy_capabilities)
			dpu_core_perf_apply_sde(kms, to_dpu_crtc_state(state));
		check_bw = true;
	}

	if (!check_bw)
		return 0;

	drm_for_each_crtc(crtc, kms->dev) {
		state = drm_atomic_get_new_crtc_state(commit, crtc);
		if (!state) {
			ret = drm_modeset_lock(&crtc->mutex, commit->acquire_ctx);
			if (ret)
				return ret;
			state = crtc->state;
		}

		if (state->enable && drm_atomic_crtc_effectively_active(state) &&
		    dpu_crtc_get_client_type(crtc) != NRT_CLIENT)
			bw += to_dpu_crtc_state(state)->new_perf.bw_ctl;
	}

	bw = DIV_ROUND_UP_ULL(bw, 1000);
	if (!cfg->max_bw_high || bw > cfg->max_bw_high) {
		DPU_ERROR("exceeds bandwidth: %llu kB/s > %u kB/s\n", bw, cfg->max_bw_high);
		return -E2BIG;
	}

	return 0;
}

static int _dpu_core_perf_crtc_update_bus(struct dpu_kms *kms,
					  struct drm_crtc *crtc,
					  const struct dpu_core_perf_params *vote)
{
	struct dpu_core_perf_params perf = { 0 };
	int i, ret, first_error = 0;
	u32 avg_bw;
	u32 peak_bw;

	if (!kms->num_paths)
		return 0;

	if (kms->perf.perf_tune.mode == DPU_PERF_MODE_MINIMUM) {
		avg_bw = 0;
		peak_bw = 0;
	} else if (kms->perf.perf_tune.mode == DPU_PERF_MODE_FIXED) {
		avg_bw = kms->perf.fix_core_ab_vote;
		peak_bw = kms->perf.fix_core_ib_vote;
	} else {
		dpu_core_perf_aggregate(crtc, vote, &perf);

		avg_bw = div_u64(perf.bw_ctl, 1000); /*Bps_to_icc*/
		peak_bw = perf.max_per_pipe_ib;
	}

	avg_bw /= kms->num_paths;

	for (i = 0; i < kms->num_paths; i++) {
		ret = icc_set_bw(kms->path[i], avg_bw, peak_bw);
		if (ret && !first_error)
			first_error = ret;
	}

	return first_error;
}

/**
 * dpu_core_perf_crtc_release_bw() - request zero bandwidth
 * @crtc: pointer to a crtc
 *
 * Function checks a state variable for the crtc, if all pending commit
 * requests are done, meaning no more bandwidth is needed, release
 * bandwidth request.
 */
void dpu_core_perf_crtc_release_bw(struct drm_crtc *crtc)
{
	struct dpu_crtc *dpu_crtc;
	struct dpu_kms *kms;

	if (!crtc) {
		DPU_ERROR("invalid crtc\n");
		return;
	}

	kms = _dpu_crtc_get_kms(crtc);
	dpu_crtc = to_dpu_crtc(crtc);

	if (atomic_dec_return(&kms->bandwidth_ref) > 0)
		return;

	/* Release the bandwidth */
	if (kms->perf.enable_bw_release) {
		guard(mutex)(&kms->perf.lock);
		trace_dpu_cmd_release_bw(crtc->base.id);
		DRM_DEBUG_ATOMIC("Release BW crtc=%d\n", crtc->base.id);
		dpu_crtc->cur_perf.bw_ctl = 0;
		_dpu_core_perf_crtc_update_bus(kms, crtc,
					       &to_dpu_crtc_state(crtc->state)->new_perf);
	}
}

static bool _dpu_core_perf_all_crtcs_idle(struct dpu_kms *kms)
{
	struct drm_crtc *tmp_crtc;
	bool has_enabled = false;

	drm_for_each_crtc(tmp_crtc, kms->dev) {
		struct dpu_crtc *tmp_dpu_crtc = to_dpu_crtc(tmp_crtc);

		if (!tmp_crtc->enabled || !tmp_dpu_crtc->enabled)
			continue;
		has_enabled = true;
		if (!tmp_dpu_crtc->perf_idle)
			return false;
	}

	return has_enabled;
}

static u64 _dpu_core_perf_get_core_clk_rate(struct dpu_kms *kms,
					    struct drm_crtc *target, u64 clk_rate)
{
	struct drm_crtc *crtc;

	if (kms->perf.perf_tune.mode == DPU_PERF_MODE_FIXED)
		return kms->perf.fix_core_clk_rate;

	if (kms->perf.perf_tune.mode == DPU_PERF_MODE_MINIMUM)
		return kms->perf.max_core_clk_rate;

	drm_for_each_crtc(crtc, kms->dev) {
		if (crtc != target && crtc->enabled)
			clk_rate = max(to_dpu_crtc(crtc)->cur_perf.core_clk_rate, clk_rate);
	}

	return clk_rate;
}

/**
 * dpu_core_perf_crtc_update - update performance of the given crtc
 * @crtc: Pointer to crtc
 * @params_changed: true if crtc parameters are modified
 * return: zero if success, or error code otherwise
 */
int dpu_core_perf_crtc_update(struct drm_crtc *crtc,
			      int params_changed)
{
	struct dpu_core_perf_params *new, *old;
	bool update_bus, update_clk = false;
	u64 clk_rate = 0;
	struct dpu_crtc *dpu_crtc;
	struct dpu_crtc_state *dpu_cstate;
	struct dpu_kms *kms;
	int ret, bus_ret = 0;

	if (!crtc) {
		DPU_ERROR("invalid crtc\n");
		return -EINVAL;
	}

	kms = _dpu_crtc_get_kms(crtc);
	guard(mutex)(&kms->perf.lock);

	dpu_crtc = to_dpu_crtc(crtc);
	dpu_cstate = to_dpu_crtc_state(crtc->state);

	DRM_DEBUG_ATOMIC("crtc:%d enabled:%d core_clk:%llu\n",
			crtc->base.id, crtc->enabled, kms->perf.core_clk_rate);

	old = &dpu_crtc->cur_perf;
	new = &dpu_cstate->new_perf;
	update_bus = dpu_crtc->bus_vote_failed;

	if (crtc->enabled) {
		if (dpu_crtc->perf_idle) {
			if (!params_changed)
				return 0;

			ret = msm_mdss_set_mdp_data_idle(&kms->pdev->dev, false);
			if (ret) {
				DPU_ERROR("crtc-%d: failed to restore mdss data bw: %d\n",
					  crtc->base.id, ret);
				return ret;
			}
			dpu_crtc->perf_idle = false;
			update_bus = true;
			update_clk = true;
		}

		/*
		 * cases for bus bandwidth update.
		 * 1. new bandwidth vote - "ab or ib vote" is higher
		 *    than current vote for update request.
		 * 2. new bandwidth vote - "ab or ib vote" is lower
		 *    than current vote at end of commit or stop.
		 */
		if ((params_changed && ((new->bw_ctl > old->bw_ctl) ||
			(new->max_per_pipe_ib > old->max_per_pipe_ib)))	||
			(!params_changed && ((new->bw_ctl < old->bw_ctl) ||
			(new->max_per_pipe_ib < old->max_per_pipe_ib)))) {
			DRM_DEBUG_ATOMIC("crtc=%d p=%d new_bw=%llu,old_bw=%llu\n",
				crtc->base.id, params_changed,
				new->bw_ctl, old->bw_ctl);
			update_bus = true;
		}

		if ((params_changed && new->core_clk_rate > old->core_clk_rate) ||
		    (!params_changed && new->core_clk_rate < old->core_clk_rate))
			update_clk = true;
	} else {
		DRM_DEBUG_ATOMIC("crtc=%d disable\n", crtc->base.id);
		dpu_crtc->perf_idle = false;
		update_bus = true;
		update_clk = true;
	}

	trace_dpu_perf_crtc_update(crtc->base.id, new->bw_ctl,
		new->core_clk_rate, !crtc->enabled, update_bus, update_clk);

	if (update_bus) {
		struct dpu_core_perf_params vote = {};

		if (crtc->enabled) {
			vote = *new;
			if (params_changed) {
				vote.bw_ctl = max(vote.bw_ctl, old->bw_ctl);
				vote.max_per_pipe_ib = max(vote.max_per_pipe_ib,
							   old->max_per_pipe_ib);
			}
		}
		bus_ret = _dpu_core_perf_crtc_update_bus(kms, crtc, &vote);
		dpu_crtc->bus_vote_failed = !!bus_ret;
		if (bus_ret) {
			DPU_ERROR("crtc-%d: failed to update bus bw vote: %d\n",
				  crtc->base.id, bus_ret);
			/* Either vote can still be active on a memory path. */
			vote.bw_ctl = max(vote.bw_ctl, old->bw_ctl);
			vote.max_per_pipe_ib = max(vote.max_per_pipe_ib, old->max_per_pipe_ib);
		}
		old->bw_ctl = vote.bw_ctl;
		old->max_per_pipe_ib = vote.max_per_pipe_ib;
	}

	/* Request bandwidth first, then vote the core clock for this frame. */
	if (update_clk) {
		u64 request = crtc->enabled ? new->core_clk_rate : 0;

		clk_rate = _dpu_core_perf_get_core_clk_rate(kms, crtc, request);

		DRM_DEBUG_ATOMIC("clk:%llu\n", clk_rate);

		trace_dpu_core_perf_update_clk(kms->dev, !crtc->enabled, clk_rate);

		/* If we're going offline, PM callbacks will disable the clocks instead */
		if (!clk_rate) {
			old->core_clk_rate = 0;
			return bus_ret;
		}

		clk_rate = min(clk_rate, kms->perf.max_core_clk_rate);
		ret = dev_pm_opp_set_rate(&kms->pdev->dev, clk_rate);
		if (ret) {
			DPU_ERROR("failed to set core clock rate %llu\n", clk_rate);
			return bus_ret ?: ret;
		}

		old->core_clk_rate = request;
		kms->perf.core_clk_rate = clk_rate;
		DRM_DEBUG_ATOMIC("update clk rate = %lld HZ\n", clk_rate);
	}
	return bus_ret;
}

/**
 * dpu_core_perf_crtc_set_idle - toggle command-mode IDLE_PC perf floor
 * @crtc: pointer to a crtc
 * @idle: true to collapse data-bus votes and lower MDP_CLK OPP, false to restore
 *
 * Keeps MDP_CLK, AHB_CLK, and VSYNC_CLK enabled and ungated; only data-bus
 * bandwidth and the core clock OPP rate are reduced during IDLE_PC.
 */
int dpu_core_perf_crtc_set_idle(struct drm_crtc *crtc, bool idle)
{
	struct dpu_core_perf_params *old, *new;
	struct dpu_crtc *dpu_crtc;
	struct dpu_kms *kms;
	int ret = 0, bus_ret = 0;

	if (!crtc)
		return -EINVAL;

	kms = _dpu_crtc_get_kms(crtc);
	guard(mutex)(&kms->perf.lock);

	dpu_crtc = to_dpu_crtc(crtc);
	old = &dpu_crtc->cur_perf;

	if (idle) {
		struct dpu_core_perf_params zero = {};
		u64 idle_clk = kms->perf.min_core_clk_rate;

		if (dpu_crtc->perf_idle || !crtc->enabled ||
		    !dpu_crtc->enabled ||
		    kms->perf.perf_tune.mode != DPU_PERF_MODE_NORMAL)
			return 0;

		dpu_crtc->perf_idle = true;

		bus_ret = _dpu_core_perf_crtc_update_bus(kms, crtc, &zero);
		dpu_crtc->bus_vote_failed = !!bus_ret;
		if (bus_ret) {
			DPU_ERROR("crtc-%d: failed to release idle bus bw: %d\n",
				  crtc->base.id, bus_ret);
		} else {
			old->bw_ctl = 0;
			old->max_per_pipe_ib = 0;
		}

		if (idle_clk) {
			u64 clk_rate;

			clk_rate = _dpu_core_perf_get_core_clk_rate(kms, crtc,
								    idle_clk);
			clk_rate = min(clk_rate, kms->perf.max_core_clk_rate);
			trace_dpu_core_perf_update_clk(kms->dev, false, clk_rate);
			ret = dev_pm_opp_set_rate(&kms->pdev->dev, clk_rate);
			if (ret) {
				DPU_ERROR("failed to set idle core clock rate %llu\n",
					  clk_rate);
			} else {
				old->core_clk_rate = idle_clk;
				kms->perf.core_clk_rate = clk_rate;
			}
		}

		if (!bus_ret && _dpu_core_perf_all_crtcs_idle(kms))
			msm_mdss_set_mdp_data_idle(&kms->pdev->dev, true);

		return bus_ret ?: ret;
	}

	if (!dpu_crtc->perf_idle)
		return 0;

	ret = msm_mdss_set_mdp_data_idle(&kms->pdev->dev, false);
	if (ret) {
		DPU_ERROR("crtc-%d: failed to restore mdss data bw: %d\n",
			  crtc->base.id, ret);
		return ret;
	}

	dpu_crtc->perf_idle = false;

	if (!crtc->enabled || !dpu_crtc->enabled || !crtc->state)
		return 0;

	new = &to_dpu_crtc_state(crtc->state)->new_perf;

	bus_ret = _dpu_core_perf_crtc_update_bus(kms, crtc, new);
	dpu_crtc->bus_vote_failed = !!bus_ret;
	if (bus_ret) {
		DPU_ERROR("crtc-%d: failed to restore bus bw vote: %d\n",
			  crtc->base.id, bus_ret);
	} else {
		old->bw_ctl = new->bw_ctl;
		old->max_per_pipe_ib = new->max_per_pipe_ib;
	}

	if (new->core_clk_rate) {
		u64 clk_rate;

		clk_rate = _dpu_core_perf_get_core_clk_rate(kms, crtc,
							    new->core_clk_rate);
		clk_rate = min(clk_rate, kms->perf.max_core_clk_rate);
		trace_dpu_core_perf_update_clk(kms->dev, false, clk_rate);
		ret = dev_pm_opp_set_rate(&kms->pdev->dev, clk_rate);
		if (ret) {
			DPU_ERROR("failed to restore core clock rate %llu\n",
				  clk_rate);
		} else {
			old->core_clk_rate = new->core_clk_rate;
			kms->perf.core_clk_rate = clk_rate;
		}
	}

	return bus_ret ?: ret;
}

void dpu_core_perf_crtc_reset_idle(struct drm_crtc *crtc)
{
	struct dpu_crtc *dpu_crtc;
	struct dpu_kms *kms;

	if (!crtc)
		return;

	kms = _dpu_crtc_get_kms(crtc);
	dpu_crtc = to_dpu_crtc(crtc);

	guard(mutex)(&kms->perf.lock);
	dpu_crtc->perf_idle = false;
	if (!_dpu_core_perf_all_crtcs_idle(kms))
		msm_mdss_set_mdp_data_idle(&kms->pdev->dev, false);
}

#ifdef CONFIG_DEBUG_FS

static ssize_t _dpu_core_perf_mode_write(struct file *file,
		    const char __user *user_buf, size_t count, loff_t *ppos)
{
	struct dpu_core_perf *perf = file->private_data;
	u32 perf_mode = 0;
	int ret;

	ret = kstrtouint_from_user(user_buf, count, 0, &perf_mode);
	if (ret)
		return ret;

	if (perf_mode >= DPU_PERF_MODE_MAX)
		return -EINVAL;

	if (perf_mode == DPU_PERF_MODE_FIXED) {
		DRM_INFO("fix performance mode\n");
	} else if (perf_mode == DPU_PERF_MODE_MINIMUM) {
		/* run the driver with max clk and BW vote */
		DRM_INFO("minimum performance mode\n");
	} else if (perf_mode == DPU_PERF_MODE_NORMAL) {
		/* reset the perf tune params to 0 */
		DRM_INFO("normal performance mode\n");
	}
	perf->perf_tune.mode = perf_mode;

	return count;
}

static ssize_t _dpu_core_perf_mode_read(struct file *file,
			char __user *buff, size_t count, loff_t *ppos)
{
	struct dpu_core_perf *perf = file->private_data;
	int len;
	char buf[128];

	len = scnprintf(buf, sizeof(buf),
			"mode %d\n",
			perf->perf_tune.mode);

	return simple_read_from_buffer(buff, count, ppos, buf, len);
}

static const struct file_operations dpu_core_perf_mode_fops = {
	.open = simple_open,
	.read = _dpu_core_perf_mode_read,
	.write = _dpu_core_perf_mode_write,
};

/**
 * dpu_core_perf_debugfs_init - initialize debugfs for core performance context
 * @dpu_kms: Pointer to the dpu_kms struct
 * @parent: Pointer to parent debugfs
 */
int dpu_core_perf_debugfs_init(struct dpu_kms *dpu_kms, struct dentry *parent)
{
	struct dpu_core_perf *perf = &dpu_kms->perf;
	struct dentry *entry;

	entry = debugfs_create_dir("core_perf", parent);

	debugfs_create_u64("max_core_clk_rate", 0600, entry,
			&perf->max_core_clk_rate);
	debugfs_create_u64("core_clk_rate", 0600, entry,
			&perf->core_clk_rate);
	debugfs_create_u32("enable_bw_release", 0600, entry,
			(u32 *)&perf->enable_bw_release);
	debugfs_create_u32("low_core_ab", 0400, entry,
			(u32 *)&perf->perf_cfg->max_bw_low);
	debugfs_create_u32("max_core_ab", 0400, entry,
			(u32 *)&perf->perf_cfg->max_bw_high);
	debugfs_create_u32("min_core_ib", 0400, entry,
			(u32 *)&perf->perf_cfg->min_core_ib);
	debugfs_create_u32("min_llcc_ib", 0400, entry,
			(u32 *)&perf->perf_cfg->min_llcc_ib);
	debugfs_create_u32("min_dram_ib", 0400, entry,
			(u32 *)&perf->perf_cfg->min_dram_ib);
	debugfs_create_file("perf_mode", 0600, entry,
			(u32 *)perf, &dpu_core_perf_mode_fops);
	debugfs_create_u64("fix_core_clk_rate", 0600, entry,
			&perf->fix_core_clk_rate);
	debugfs_create_u32("fix_core_ib_vote", 0600, entry,
			&perf->fix_core_ib_vote);
	debugfs_create_u32("fix_core_ab_vote", 0600, entry,
			&perf->fix_core_ab_vote);

	return 0;
}
#endif

/**
 * dpu_core_perf_init - initialize the given core performance context
 * @perf: Pointer to core performance context
 * @dev: Pointer to DPU platform device
 * @perf_cfg: Pointer to platform performance configuration
 * @max_core_clk_rate: Maximum core clock rate
 */
int dpu_core_perf_init(struct dpu_core_perf *perf,
		       struct device *dev,
		       const struct dpu_perf_cfg *perf_cfg,
		       unsigned long max_core_clk_rate)
{
	unsigned long min_freq = 0;
	struct dev_pm_opp *opp;

	mutex_init(&perf->lock);
	perf->perf_cfg = perf_cfg;
	perf->max_core_clk_rate = max_core_clk_rate;

	opp = dev_pm_opp_find_freq_ceil(dev, &min_freq);
	if (!IS_ERR(opp)) {
		dev_pm_opp_put(opp);
		perf->min_core_clk_rate = min(min_freq, max_core_clk_rate);
	}

	return 0;
}
