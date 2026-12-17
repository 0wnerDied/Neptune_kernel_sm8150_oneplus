// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2014 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#include <linux/kthread.h>
#include <linux/of.h>
#include <linux/oneplus/guacamole.h>
#include <linux/slab.h>

#include <drm/drm_atomic_uapi.h>
#include <drm/drm_self_refresh_helper.h>
#include <drm/drm_vblank.h>

#include "msm_atomic_trace.h"
#include "msm_drv.h"
#include "msm_gem.h"
#include "msm_kms.h"

/*
 * Helpers to control vblanks while we flush.. basically just to ensure
 * that vblank accounting is switched on, so we get valid seqn/timestamp
 * on pageflip events (if requested)
 */

static void vblank_get(struct msm_kms *kms, unsigned crtc_mask)
{
	struct drm_crtc *crtc;

	for_each_crtc_mask(kms->dev, crtc, crtc_mask) {
		if (!crtc->state->active)
			continue;
		drm_crtc_vblank_get(crtc);
	}
}

static void vblank_put(struct msm_kms *kms, unsigned crtc_mask)
{
	struct drm_crtc *crtc;

	for_each_crtc_mask(kms->dev, crtc, crtc_mask) {
		if (!crtc->state->active)
			continue;
		drm_crtc_vblank_put(crtc);
	}
}

static void lock_crtcs(struct msm_kms *kms, unsigned int crtc_mask)
{
	int crtc_index;
	struct drm_crtc *crtc;

	for_each_crtc_mask(kms->dev, crtc, crtc_mask) {
		crtc_index = drm_crtc_index(crtc);
		mutex_lock_nested(&kms->commit_lock[crtc_index], crtc_index);
	}
}

static void unlock_crtcs(struct msm_kms *kms, unsigned int crtc_mask)
{
	struct drm_crtc *crtc;

	for_each_crtc_mask_reverse(kms->dev, crtc, crtc_mask)
		mutex_unlock(&kms->commit_lock[drm_crtc_index(crtc)]);
}

static void msm_atomic_async_commit(struct msm_kms *kms, int crtc_idx)
{
	unsigned crtc_mask = BIT(crtc_idx);

	trace_msm_atomic_async_commit_start(crtc_mask);

	lock_crtcs(kms, crtc_mask);

	if (!test_and_clear_bit(crtc_idx, &kms->pending_crtcs)) {
		unlock_crtcs(kms, crtc_mask);
		goto out;
	}

	vblank_get(kms, crtc_mask);

	/*
	 * Flush hardware updates:
	 */
	trace_msm_atomic_flush_commit(crtc_mask);
	kms->funcs->flush_commit(kms, crtc_mask);

	/*
	 * Wait for flush to complete:
	 */
	trace_msm_atomic_wait_flush_start(crtc_mask);
	kms->funcs->wait_flush(kms, crtc_mask);
	trace_msm_atomic_wait_flush_finish(crtc_mask);

	vblank_put(kms, crtc_mask);

	kms->funcs->complete_commit(kms, crtc_mask);
	unlock_crtcs(kms, crtc_mask);
	kms->funcs->disable_commit(kms);

out:
	trace_msm_atomic_async_commit_finish(crtc_mask);
}

static void msm_atomic_pending_work(struct kthread_work *work)
{
	struct msm_pending_timer *timer = container_of(work,
			struct msm_pending_timer, work.work);

	msm_atomic_async_commit(timer->kms, timer->crtc_idx);
}

int msm_atomic_init_pending_timer(struct msm_pending_timer *timer,
		struct msm_kms *kms, int crtc_idx)
{
	timer->kms = kms;
	timer->crtc_idx = crtc_idx;

	timer->worker = kthread_run_worker(0, "atomic-worker-%d", crtc_idx);
	if (IS_ERR(timer->worker)) {
		int ret = PTR_ERR(timer->worker);
		timer->worker = NULL;
		return ret;
	}
	sched_set_fifo(timer->worker->task);

	msm_hrtimer_work_init(&timer->work, timer->worker,
			      msm_atomic_pending_work,
			      CLOCK_MONOTONIC, HRTIMER_MODE_ABS);

	return 0;
}

void msm_atomic_destroy_pending_timer(struct msm_pending_timer *timer)
{
	if (!timer->worker)
		return;

	/* Finish a deferred flush before the IRQ and power state go away. */
	if (hrtimer_cancel(&timer->work.timer))
		kthread_queue_work(timer->worker, &timer->work.work);
	kthread_destroy_worker(timer->worker);
	timer->worker = NULL;
}

static bool can_do_async(struct drm_atomic_commit *state,
		struct drm_crtc **async_crtc)
{
	struct drm_connector_state *connector_state;
	struct drm_connector *connector;
	struct drm_crtc_state *crtc_state;
	struct drm_crtc *crtc;
	int i, num_crtcs = 0;

	if (!(state->legacy_cursor_update || state->async_update))
		return false;

	/* any connector change, means slow path: */
	for_each_new_connector_in_state(state, connector, connector_state, i)
		return false;

	for_each_new_crtc_in_state(state, crtc, crtc_state, i) {
		if (drm_atomic_crtc_needs_modeset(crtc_state))
			return false;
		if (!crtc_state->active)
			return false;
		if (++num_crtcs > 1)
			return false;
		*async_crtc = crtc;
	}

	return num_crtcs == 1;
}

/* Get bitmask of crtcs that will need to be flushed.  The bitmask
 * can be used with for_each_crtc_mask() iterator, to iterate
 * effected crtcs without needing to preserve the atomic state.
 */
static unsigned get_crtc_mask(struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state;
	struct drm_crtc *crtc;
	unsigned i, mask = 0;

	for_each_new_crtc_in_state(state, crtc, crtc_state, i)
		mask |= drm_crtc_mask(crtc);

	return mask;
}

int msm_atomic_check(struct drm_device *dev, struct drm_atomic_commit *state)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	struct drm_crtc_state *old_crtc_state, *new_crtc_state;
	struct drm_crtc *crtc;
	int i;

	/*
	 * FIXME: stop setting allow_modeset and move this check to the DPU
	 * driver.
	 */
	for_each_oldnew_crtc_in_state(state, crtc, old_crtc_state,
				      new_crtc_state, i) {
		if ((old_crtc_state->ctm && !new_crtc_state->ctm) ||
		    (!old_crtc_state->ctm && new_crtc_state->ctm)) {
			new_crtc_state->mode_changed = true;
			state->allow_modeset = true;
		}
	}

	if (kms && kms->funcs && kms->funcs->atomic_check)
		return kms->funcs->atomic_check(kms, state);

	return drm_atomic_helper_check(dev, state);
}

static void msm_report_flip_timeout(struct drm_crtc *crtc)
{
	struct drm_plane *plane;
	u32 fences = 0;

	/* The commit worker may drop the fence at any time. */
	drm_atomic_crtc_for_each_plane(plane, crtc)
		if (READ_ONCE(plane->state->fence))
			fences |= drm_plane_mask(plane);

	drm_err_ratelimited(crtc->dev,
			    "[CRTC:%u] flip timeout: fences=%#x hw_done=%d vblank=%llu\n",
			    crtc->base.id, fences, completion_done(&crtc->state->commit->hw_done),
			    drm_crtc_vblank_count(crtc));
}

static int msm_wait_for_flip(struct drm_crtc_commit *commit, unsigned long deadline)
{
	unsigned long now;
	long ret;

	if (!commit || completion_done(&commit->flip_done))
		return 0;

	now = jiffies;
	ret = wait_for_completion_interruptible_timeout(&commit->flip_done,
			time_after(deadline, now) ? deadline - now : 0);
	if (!ret)
		return -EBUSY;

	return ret < 0 ? ret : 0;
}

struct msm_commit_work {
	struct kthread_work work;
	struct drm_atomic_commit *state;
};

static void msm_atomic_commit_kwork(struct kthread_work *work)
{
	struct msm_commit_work *cwork =
		container_of(work, struct msm_commit_work, work);
	struct drm_atomic_commit *state = cwork->state;
	struct drm_device *dev = state->dev;
	struct drm_crtc_state *new_crtc_state;
	struct drm_crtc *crtc;
	ktime_t start;
	s64 commit_time_ms;
	unsigned int i, new_self_refresh_mask = 0;

	kfree(cwork);

	start = ktime_get();

	drm_atomic_helper_wait_for_fences(dev, state, false);
	drm_atomic_helper_wait_for_dependencies(state);

	for_each_new_crtc_in_state(state, crtc, new_crtc_state, i)
		if (new_crtc_state->self_refresh_active)
			new_self_refresh_mask |= BIT(i);

	msm_atomic_commit_tail(state);

	commit_time_ms = ktime_ms_delta(ktime_get(), start);
	if (commit_time_ms > 0)
		drm_self_refresh_helper_update_avg_times(state,
							 (unsigned long)commit_time_ms,
							 new_self_refresh_mask);

	drm_atomic_helper_commit_cleanup_done(state);
	drm_atomic_commit_put(state);
}

static int msm_atomic_commit_nonblock(struct drm_device *dev,
				      struct drm_atomic_commit *state,
				      struct kthread_worker *worker)
{
	struct msm_commit_work *cwork;
	int ret;

	cwork = kmalloc_obj(*cwork, GFP_KERNEL);
	if (!cwork)
		return -ENOMEM;

	ret = drm_atomic_helper_setup_commit(state, true);
	if (ret)
		goto err_free;

	ret = drm_atomic_helper_prepare_planes(dev, state);
	if (ret)
		goto err_free;

	ret = drm_atomic_helper_swap_state(state, true);
	if (ret)
		goto err_unprepare;

	drm_atomic_commit_get(state);
	kthread_init_work(&cwork->work, msm_atomic_commit_kwork);
	cwork->state = state;
	kthread_queue_work(worker, &cwork->work);
	return 0;

err_unprepare:
	drm_atomic_helper_unprepare_planes(dev, state);
err_free:
	kfree(cwork);
	return ret;
}

static struct kthread_worker *
msm_atomic_commit_worker(struct msm_kms *kms, struct drm_atomic_commit *state)
{
	unsigned int crtc_mask = get_crtc_mask(state);
	unsigned int crtc_idx;

	if (!crtc_mask)
		return NULL;

	crtc_idx = __ffs(crtc_mask);
	if (crtc_idx >= ARRAY_SIZE(kms->commit_thread))
		return NULL;

	return kms->commit_thread[crtc_idx].worker;
}

int msm_atomic_commit(struct drm_device *dev, struct drm_atomic_commit *state,
		      bool nonblock)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	struct kthread_worker *worker = NULL;
	bool async_update = state->async_update;
	int ret;

	if (nonblock && !async_update && oneplus_sm8150_machine()) {
		unsigned long deadline = jiffies + msecs_to_jiffies(100);
		struct drm_connector_state *old_conn;
		struct drm_connector *conn;
		struct drm_plane_state *old_plane;
		struct drm_plane *plane;
		struct drm_crtc_state *old;
		struct drm_crtc *crtc;
		int i;

		/* Legacy HWC queues the next frame before the previous transfer ends. */
		for_each_old_crtc_in_state(state, crtc, old, i) {
			ret = msm_wait_for_flip(old->commit, deadline);
			if (ret == -EBUSY)
				msm_report_flip_timeout(crtc);
			if (ret)
				return ret;
		}

		/* Detached objects can have a separate commit that completes later. */
		for_each_old_connector_in_state(state, conn, old_conn, i) {
			if (old_conn->crtc)
				continue;
			ret = msm_wait_for_flip(old_conn->commit, deadline);
			if (ret)
				return ret;
		}
		for_each_old_plane_in_state(state, plane, old_plane, i) {
			if (old_plane->crtc)
				continue;
			ret = msm_wait_for_flip(old_plane->commit, deadline);
			if (ret)
				return ret;
		}
	}

	ret = kms->funcs->enable_commit(kms);
	if (ret) {
		drm_err_ratelimited(dev, "failed to power on for commit: %d\n", ret);
		return ret;
	}

	/* A successful full commit passes the reference to its tail. */
	if (nonblock && !async_update)
		worker = msm_atomic_commit_worker(kms, state);
	if (worker)
		ret = msm_atomic_commit_nonblock(dev, state, worker);
	else
		ret = drm_atomic_helper_commit(dev, state, nonblock);
	if (ret || async_update)
		kms->funcs->disable_commit(kms);

	return ret;
}

void msm_atomic_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *dev = state->dev;
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	struct drm_crtc *async_crtc = NULL;
	struct drm_crtc *crtc;
	unsigned crtc_mask = get_crtc_mask(state);
	bool async = can_do_async(state, &async_crtc);

	trace_msm_atomic_commit_tail_start(async, crtc_mask);

	/*
	 * Ensure any previous (potentially async) commit has
	 * completed:
	 */
	lock_crtcs(kms, crtc_mask);
	trace_msm_atomic_wait_flush_start(crtc_mask);
	kms->funcs->wait_flush(kms, crtc_mask);
	trace_msm_atomic_wait_flush_finish(crtc_mask);

	atomic_set(&kms->fault_snapshot_capture, 0);

	/*
	 * Now that there is no in-progress flush, prepare the
	 * current update:
	 */
	if (kms->funcs->prepare_commit)
		kms->funcs->prepare_commit(kms, state);

	/*
	 * Push atomic updates down to hardware:
	 */
	drm_atomic_helper_commit_modeset_disables(dev, state);
	drm_atomic_helper_commit_planes(dev, state, 0);
	drm_atomic_helper_commit_modeset_enables(dev, state);

	if (async) {
		unsigned int crtc_idx = drm_crtc_index(async_crtc);
		struct msm_pending_timer *timer = &kms->pending_timers[crtc_idx];

		/* async updates are limited to single-crtc updates: */
		WARN_ON(crtc_mask != drm_crtc_mask(async_crtc));

		/* The first deferred update holds power for the timer. */
		if (test_bit(crtc_idx, &kms->pending_crtcs)) {
			kms->funcs->disable_commit(kms);
		} else {
			ktime_t vsync_time, wakeup_time;

			if (drm_crtc_next_vblank_start(async_crtc, &vsync_time))
				goto fallback;

			wakeup_time = ktime_sub(vsync_time, ms_to_ktime(1));

			set_bit(crtc_idx, &kms->pending_crtcs);
			msm_hrtimer_queue_work(&timer->work, wakeup_time,
					HRTIMER_MODE_ABS);
		}

		unlock_crtcs(kms, crtc_mask);
		/*
		 * At this point, from drm core's perspective, we
		 * are done with the atomic update, so we can just
		 * go ahead and signal that it is done:
		 */
		goto done;
	}

fallback:
	/*
	 * If there is any async flush pending on updated crtcs, fold
	 * them into the current flush.
	 */
	for_each_crtc_mask(dev, crtc, crtc_mask)
		if (test_and_clear_bit(drm_crtc_index(crtc), &kms->pending_crtcs))
			kms->funcs->disable_commit(kms);

	vblank_get(kms, crtc_mask);

	/*
	 * Flush hardware updates:
	 */
	trace_msm_atomic_flush_commit(crtc_mask);
	kms->funcs->flush_commit(kms, crtc_mask);
	unlock_crtcs(kms, crtc_mask);
	/*
	 * Wait for flush to complete:
	 */
	trace_msm_atomic_wait_flush_start(crtc_mask);
	kms->funcs->wait_flush(kms, crtc_mask);
	trace_msm_atomic_wait_flush_finish(crtc_mask);

	vblank_put(kms, crtc_mask);

	lock_crtcs(kms, crtc_mask);
	kms->funcs->complete_commit(kms, crtc_mask);
	unlock_crtcs(kms, crtc_mask);
	kms->funcs->disable_commit(kms);

done:
	drm_atomic_helper_commit_hw_done(state);
	if (crtc_mask && !oneplus_sm8150_machine())
		msm_mdss_release_boot_handoff(dev->dev);
	drm_atomic_helper_cleanup_planes(dev, state);

	trace_msm_atomic_commit_tail_finish(async, crtc_mask);
}
