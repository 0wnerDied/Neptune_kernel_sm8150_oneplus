// SPDX-License-Identifier: GPL-2.0-only
/*
 * In-kernel auto-detected Frame-RTG (Related Thread Group) for 90 Hz rendering.
 *
 * Tracks serial capacity-scaled execution across the foreground app UI main
 * thread, render threads, and active synchronous Binder targets within each
 * display VSYNC frame window, computing a quadratic deadline ramp and steering
 * cluster placement and schedutil frequency strictly on the preferred cluster.
 */

#include <linux/atomic.h>
#include <linux/cpumask.h>
#include <linux/export.h>
#include <linux/frame_rtg.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/oneplus/sm8150.h>
#include <linux/sched.h>
#include <linux/sched/vip.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#include "sched.h"

#define FRAME_RTG_DEFAULT_TIME_NS	11111111ULL
#define FRAME_RTG_SILVER_MAX_UTIL	250UL
#define FRAME_RTG_GOLD_MAX_UTIL		710UL
#define FRAME_RTG_VLOAD_NUM		81ULL
#define FRAME_RTG_VLOAD_DEN		100ULL
#define FRAME_RTG_PRIME_VTIME_NUM	75ULL
#define FRAME_RTG_PRIME_VTIME_DEN	111ULL

enum frame_rtg_state {
	FRAME_RTG_IDLE = 0,
	FRAME_RTG_START = 1,
	FRAME_RTG_END = 2,
};

static DEFINE_RAW_SPINLOCK(rtg_lock);
static atomic_t rtg_display_active = ATOMIC_INIT(1);
static atomic_t rtg_cluster_nr[FRAME_RTG_NR_CLUSTERS] = {
	ATOMIC_INIT(0),
	ATOMIC_INIT(0),
	ATOMIC_INIT(0),
};

static atomic64_t rtg_curr_window_load = ATOMIC64_INIT(0);
static atomic64_t rtg_curr_window_exec = ATOMIC64_INIT(0);
static atomic64_t rtg_active_start_ns = ATOMIC64_INIT(0);

static u64 rtg_frame_time_ns = FRAME_RTG_DEFAULT_TIME_NS;
static u64 rtg_window_start_ns;
static unsigned long rtg_prev_window_util;
static unsigned long rtg_frame_util;
static enum frame_rtg_state rtg_frame_state = FRAME_RTG_IDLE;
static enum frame_rtg_cluster rtg_pref_cluster = FRAME_RTG_SILVER;

static bool frame_rtg_match_render_comm(const char *comm)
{
	if (!strcmp(comm, "RenderThread") ||
	    !strncmp(comm, "GLThread", 8) ||
	    !strcmp(comm, "UnityMain") ||
	    !strcmp(comm, "UnityGfxDeviceW") ||
	    !strcmp(comm, "CrRendererMain") ||
	    !strcmp(comm, "VizCompositorTh") ||
	    !strcmp(comm, "1.ui") ||
	    !strcmp(comm, "1.raster") ||
	    !strncmp(comm, "io.flutter.", 11) ||
	    !strcmp(comm, "Compositor") ||
	    !strcmp(comm, "CrGpuMain") ||
	    !strncmp(comm, "WMShell", 7) ||
	    !strncmp(comm, "wmshell.", 8) ||
	    !strncmp(comm, "HwuiTask", 8) ||
	    !strcmp(comm, "android.ui") ||
	    !strncmp(comm, "android.anim", 12) ||
	    !strcmp(comm, "android.display") ||
	    !strcmp(comm, "InputReader") ||
	    !strcmp(comm, "InputDispatcher"))
		return true;

	return false;
}

static bool frame_rtg_any_runnable(void)
{
	int i;

	for (i = 0; i < FRAME_RTG_NR_CLUSTERS; i++) {
		if (atomic_read(&rtg_cluster_nr[i]) > 0)
			return true;
	}

	return false;
}

enum frame_rtg_cluster frame_rtg_cpu_cluster(int cpu)
{
	if (cpumask_test_cpu(cpu, cpu_prime_mask))
		return FRAME_RTG_PRIME;
	if (cpumask_test_cpu(cpu, cpu_perf_mask))
		return FRAME_RTG_GOLD;
	return FRAME_RTG_SILVER;
}

const struct cpumask *frame_rtg_cluster_mask(enum frame_rtg_cluster cl)
{
	switch (cl) {
	case FRAME_RTG_PRIME:
		return cpu_prime_mask;
	case FRAME_RTG_GOLD:
		return cpu_perf_mask;
	default:
		return cpu_lp_mask;
	}
}

enum frame_rtg_cluster frame_rtg_preferred_cluster(void)
{
	return READ_ONCE(rtg_pref_cluster);
}

bool frame_rtg_task_active(const struct task_struct *p)
{
	u8 role;

	if (!atomic_read(&rtg_display_active))
		return false;

	if (unlikely(p->flags & PF_KTHREAD))
		return false;

	if (atomic_read(&p->frame_rtg_binder) > 0)
		return true;

	role = READ_ONCE(p->frame_rtg_role);
	if (likely(!role))
		return false;

	if (READ_ONCE(p->in_top_app))
		return true;

	return sm8150_interaction_active() &&
	       schedtune_compat_is_foreground((struct task_struct *)p);
}
EXPORT_SYMBOL_GPL(frame_rtg_task_active);

bool frame_rtg_task_is_ui(const struct task_struct *p)
{
	if (unlikely(p->flags & PF_KTHREAD))
		return false;

	if (READ_ONCE(p->frame_rtg_role) != FRAME_RTG_ROLE_UI)
		return false;

	if (READ_ONCE(p->in_top_app))
		return true;

	return sm8150_interaction_active() &&
	       schedtune_compat_is_foreground((struct task_struct *)p);
}

void frame_rtg_on_cgroup_attach(struct task_struct *p, bool is_top_app)
{
	bool top, fg;

	if (p->flags & PF_KTHREAD)
		return;

	top = is_top_app || schedtune_compat_is_top_app(p);
	WRITE_ONCE(p->in_top_app, top);
	if (top) {
		if (p->pid == p->tgid) {
			WRITE_ONCE(p->frame_rtg_role, FRAME_RTG_ROLE_UI);
			vip_set_static(p, true);
		} else if (frame_rtg_match_render_comm(p->comm)) {
			WRITE_ONCE(p->frame_rtg_role, FRAME_RTG_ROLE_RENDER);
			vip_set_static(p, true);
		} else {
			WRITE_ONCE(p->frame_rtg_role, FRAME_RTG_ROLE_NONE);
			if (!vip_comm_is_static(p->comm))
				vip_set_static(p, false);
		}
		return;
	}

	fg = schedtune_compat_is_foreground(p);
	if (fg) {
		if (p->pid == p->tgid)
			WRITE_ONCE(p->frame_rtg_role, FRAME_RTG_ROLE_UI);
		else if (frame_rtg_match_render_comm(p->comm))
			WRITE_ONCE(p->frame_rtg_role, FRAME_RTG_ROLE_RENDER);
		else
			WRITE_ONCE(p->frame_rtg_role, FRAME_RTG_ROLE_NONE);
	} else if (READ_ONCE(p->frame_rtg_role) != FRAME_RTG_ROLE_NONE) {
		WRITE_ONCE(p->frame_rtg_role, FRAME_RTG_ROLE_NONE);
	}

	if (!vip_comm_is_static(p->comm))
		vip_set_static(p, false);
}

void frame_rtg_on_set_comm(struct task_struct *p)
{
	bool in_top, is_fg;

	if (p->flags & PF_KTHREAD)
		return;

	if (p->pid == p->tgid)
		return;

	in_top = READ_ONCE(p->in_top_app);
	is_fg = !in_top && schedtune_compat_is_foreground(p);
	if ((in_top || is_fg) && frame_rtg_match_render_comm(p->comm)) {
		WRITE_ONCE(p->frame_rtg_role, FRAME_RTG_ROLE_RENDER);
		if (in_top)
			vip_set_static(p, true);
	} else if (READ_ONCE(p->frame_rtg_role) == FRAME_RTG_ROLE_RENDER) {
		WRITE_ONCE(p->frame_rtg_role, FRAME_RTG_ROLE_NONE);
		if (!vip_comm_is_static(p->comm))
			vip_set_static(p, false);
	}
}

void frame_rtg_binder_inc(struct task_struct *p)
{
	if (p->flags & PF_KTHREAD)
		return;

	atomic_inc(&p->frame_rtg_binder);
}
EXPORT_SYMBOL_GPL(frame_rtg_binder_inc);

void frame_rtg_binder_dec(struct task_struct *p)
{
	if (p->flags & PF_KTHREAD)
		return;

	atomic_dec_if_positive(&p->frame_rtg_binder);
}
EXPORT_SYMBOL_GPL(frame_rtg_binder_dec);

static void frame_rtg_reset_idle_locked(void)
{
	atomic64_set(&rtg_curr_window_load, 0);
	atomic64_set(&rtg_curr_window_exec, 0);
	atomic64_set(&rtg_active_start_ns, 0);
	WRITE_ONCE(rtg_window_start_ns, 0);
	WRITE_ONCE(rtg_prev_window_util, 0);
	WRITE_ONCE(rtg_frame_util, 0);
	WRITE_ONCE(rtg_frame_state, FRAME_RTG_IDLE);
	WRITE_ONCE(rtg_pref_cluster, FRAME_RTG_SILVER);
}

void frame_rtg_set_display_active(bool active)
{
	unsigned long flags;

	atomic_set(&rtg_display_active, active ? 1 : 0);
	if (active)
		return;

	raw_spin_lock_irqsave(&rtg_lock, flags);
	frame_rtg_reset_idle_locked();
	raw_spin_unlock_irqrestore(&rtg_lock, flags);
}
EXPORT_SYMBOL_GPL(frame_rtg_set_display_active);

static unsigned long frame_rtg_calc_vload(u64 timeline, u64 frame_time_ns,
					  u64 curr_exec)
{
	u64 max_vload_ns, vtime_us, max_us;
	s64 linear, quad, vload;

	if (!timeline || curr_exec * 4 <= timeline)
		return 0;

	max_vload_ns = div64_u64(frame_time_ns * FRAME_RTG_VLOAD_NUM,
				 FRAME_RTG_VLOAD_DEN);
	if (max_vload_ns < NSEC_PER_MSEC)
		max_vload_ns = NSEC_PER_MSEC;

	if (timeline >= max_vload_ns)
		return SCHED_CAPACITY_SCALE;

	vtime_us = div_u64(timeline, NSEC_PER_USEC);
	max_us = div_u64(max_vload_ns, NSEC_PER_USEC);
	if (!max_us)
		return 0;

	/*
	 * Smooth quadratic deadline ramp matching OpenHarmony calc_frame_vload():
	 * rises toward SCHED_CAPACITY_SCALE as timeline approaches max_vload_ns.
	 */
	linear = div64_u64(vtime_us << SCHED_CAPACITY_SHIFT, max_us);
	quad = div64_s64((s64)(vtime_us * vtime_us) - (s64)(vtime_us * max_us),
			 1000000LL);
	vload = linear + quad;

	return clamp_t(s64, vload, 0, SCHED_CAPACITY_SCALE);
}

static enum frame_rtg_cluster frame_rtg_select_cluster(unsigned long util,
						       bool prime_emergency)
{
	if (prime_emergency || util > FRAME_RTG_GOLD_MAX_UTIL)
		return FRAME_RTG_PRIME;
	if (util > FRAME_RTG_SILVER_MAX_UTIL)
		return FRAME_RTG_GOLD;
	return FRAME_RTG_SILVER;
}

static bool frame_rtg_eval_state(u64 now)
{
	u64 frame_time = READ_ONCE(rtg_frame_time_ns);
	enum frame_rtg_state state = READ_ONCE(rtg_frame_state);
	u64 curr_load = (u64)atomic64_read(&rtg_curr_window_load);
	u64 curr_exec = (u64)atomic64_read(&rtg_curr_window_exec);
	unsigned long prev_util = READ_ONCE(rtg_prev_window_util);
	unsigned long curr_util, vload = 0, util;
	unsigned long old_util = READ_ONCE(rtg_frame_util);
	enum frame_rtg_cluster old_cl = READ_ONCE(rtg_pref_cluster);
	enum frame_rtg_cluster new_cl;
	bool prime_emergency = false;

	if (!frame_time)
		frame_time = FRAME_RTG_DEFAULT_TIME_NS;

	curr_load = min(curr_load, frame_time);
	curr_util = div64_u64(curr_load << SCHED_CAPACITY_SHIFT, frame_time);

	if (state == FRAME_RTG_START) {
		u64 active_start = (u64)atomic64_read(&rtg_active_start_ns);

		if (active_start && now > active_start) {
			u64 active_ns = now - active_start;
			u64 prime_thresh;

			if (curr_exec >= (frame_time >> 2))
				vload = frame_rtg_calc_vload(active_ns,
							     frame_time,
							     curr_exec);

			prime_thresh = div64_u64(frame_time *
						 FRAME_RTG_PRIME_VTIME_NUM,
						 FRAME_RTG_PRIME_VTIME_DEN);
			if (active_ns >= prime_thresh &&
			    curr_exec >= (frame_time >> 1))
				prime_emergency = true;
		}
	}

	util = max3(prev_util, curr_util, vload);
	util = min_t(unsigned long, util, SCHED_CAPACITY_SCALE);
	new_cl = frame_rtg_select_cluster(util, prime_emergency);

	WRITE_ONCE(rtg_frame_util, util);
	WRITE_ONCE(rtg_pref_cluster, new_cl);

	return new_cl > old_cl || util > old_util + 64;
}

static bool frame_rtg_roll_window_locked(u64 now, enum frame_rtg_state next_state)
{
	u64 frame_time = READ_ONCE(rtg_frame_time_ns);
	u64 curr_load = (u64)atomic64_xchg(&rtg_curr_window_load, 0);
	u64 curr_exec = (u64)atomic64_xchg(&rtg_curr_window_exec, 0);
	unsigned long prev_util;

	if (!frame_time)
		frame_time = FRAME_RTG_DEFAULT_TIME_NS;

	if (curr_load || curr_exec) {
		curr_load = min(curr_load, frame_time);
		prev_util = div64_u64(curr_load << SCHED_CAPACITY_SHIFT,
				      frame_time);
	} else if (frame_rtg_any_runnable()) {
		prev_util = READ_ONCE(rtg_prev_window_util) >> 1;
	} else {
		prev_util = 0;
	}

	WRITE_ONCE(rtg_prev_window_util, prev_util);
	WRITE_ONCE(rtg_window_start_ns, now);
	atomic64_set(&rtg_active_start_ns,
		     (next_state == FRAME_RTG_START &&
		      frame_rtg_any_runnable()) ? (s64)now : 0);
	WRITE_ONCE(rtg_frame_state, next_state);
	return frame_rtg_eval_state(now);
}

static bool frame_rtg_handle_stale_window_locked(u64 now, u64 frame_time,
						 bool *handled)
{
	enum frame_rtg_state state;
	u64 win_start, age;
	bool changed = false;

	lockdep_assert_held(&rtg_lock);

	win_start = READ_ONCE(rtg_window_start_ns);
	state = READ_ONCE(rtg_frame_state);
	if (win_start && now > win_start) {
		age = now - win_start;
		if (frame_rtg_any_runnable() &&
		    state == FRAME_RTG_START &&
		    age > frame_time + (frame_time >> 1)) {
			changed = frame_rtg_roll_window_locked(now,
							       FRAME_RTG_START);
			*handled = true;
		} else if (!frame_rtg_any_runnable() &&
			   age > (frame_time << 2)) {
			frame_rtg_reset_idle_locked();
			*handled = true;
		}
	}

	return changed;
}

static bool frame_rtg_handle_stale_window(u64 now, u64 frame_time,
					  bool *handled)
{
	unsigned long flags;
	bool changed;

	if (!raw_spin_trylock_irqsave(&rtg_lock, flags))
		return false;

	changed = frame_rtg_handle_stale_window_locked(now, frame_time,
						       handled);
	raw_spin_unlock_irqrestore(&rtg_lock, flags);

	return changed;
}

static bool frame_rtg_refresh_state_locked(u64 now)
{
	u64 frame_time = READ_ONCE(rtg_frame_time_ns);
	bool handled = false;
	bool changed;

	lockdep_assert_held(&rtg_lock);

	if (!atomic_read(&rtg_display_active))
		return false;

	if (!frame_time)
		frame_time = FRAME_RTG_DEFAULT_TIME_NS;

	changed = frame_rtg_handle_stale_window_locked(now, frame_time,
						       &handled);
	if (handled)
		return changed;

	return frame_rtg_eval_state(now);
}

static bool frame_rtg_refresh_state(u64 now)
{
	u64 frame_time = READ_ONCE(rtg_frame_time_ns);
	u64 win_start = READ_ONCE(rtg_window_start_ns);
	enum frame_rtg_state state = READ_ONCE(rtg_frame_state);

	if (!atomic_read(&rtg_display_active))
		return false;

	if (!frame_time)
		frame_time = FRAME_RTG_DEFAULT_TIME_NS;

	if (win_start && now > win_start) {
		u64 age = now - win_start;
		bool stale_idle = age > (frame_time << 2);
		bool stale_roll = state == FRAME_RTG_START &&
				  age > frame_time + (frame_time >> 1);

		if (stale_idle || (stale_roll && frame_rtg_any_runnable())) {
			bool handled = false;
			bool changed;

			changed = frame_rtg_handle_stale_window(now, frame_time,
								&handled);
			if (handled)
				return changed;
		}
	}

	return frame_rtg_eval_state(now);
}

static void frame_rtg_update_vrefresh_locked(unsigned int vrefresh)
{
	if (vrefresh >= 30 && vrefresh <= 144)
		WRITE_ONCE(rtg_frame_time_ns,
			   div_u64(NSEC_PER_SEC, vrefresh));
}

void frame_rtg_on_vblank(unsigned int vrefresh)
{
	unsigned long flags;
	u64 now;

	if (!atomic_read(&rtg_display_active))
		return;

	now = ktime_get_mono_fast_ns();
	raw_spin_lock_irqsave(&rtg_lock, flags);
	frame_rtg_update_vrefresh_locked(vrefresh);
	if (atomic64_read(&rtg_curr_window_exec) || frame_rtg_any_runnable())
		frame_rtg_roll_window_locked(now, FRAME_RTG_START);
	else
		frame_rtg_roll_window_locked(now, FRAME_RTG_IDLE);
	raw_spin_unlock_irqrestore(&rtg_lock, flags);
}
EXPORT_SYMBOL_GPL(frame_rtg_on_vblank);

void frame_rtg_on_commit_kickoff(unsigned int vrefresh)
{
	unsigned long flags;
	u64 now;

	if (!atomic_read(&rtg_display_active))
		return;

	now = ktime_get_mono_fast_ns();
	raw_spin_lock_irqsave(&rtg_lock, flags);
	frame_rtg_update_vrefresh_locked(vrefresh);
	if (!frame_rtg_any_runnable()) {
		atomic64_set(&rtg_active_start_ns, 0);
		WRITE_ONCE(rtg_frame_state, FRAME_RTG_END);
	}
	frame_rtg_refresh_state_locked(now);
	raw_spin_unlock_irqrestore(&rtg_lock, flags);
}
EXPORT_SYMBOL_GPL(frame_rtg_on_commit_kickoff);

void frame_rtg_on_ui_wakeup(struct task_struct *p)
{
	unsigned long flags;
	u64 now, win_start, frame_time;
	enum frame_rtg_state state;

	if (!atomic_read(&rtg_display_active) || !frame_rtg_task_is_ui(p))
		return;

	now = ktime_get_mono_fast_ns();
	state = READ_ONCE(rtg_frame_state);
	win_start = READ_ONCE(rtg_window_start_ns);
	frame_time = READ_ONCE(rtg_frame_time_ns);

	if (state == FRAME_RTG_START && win_start && now > win_start &&
	    now - win_start < (frame_time * 3) / 4) {
		if (!atomic64_read(&rtg_active_start_ns))
			atomic64_cmpxchg(&rtg_active_start_ns, 0, (s64)now);
		return;
	}

	raw_spin_lock_irqsave(&rtg_lock, flags);
	state = READ_ONCE(rtg_frame_state);
	win_start = READ_ONCE(rtg_window_start_ns);
	frame_time = READ_ONCE(rtg_frame_time_ns);
	if (state != FRAME_RTG_START || !win_start ||
	    (now > win_start && now - win_start >= (frame_time * 3) / 4))
		frame_rtg_roll_window_locked(now, FRAME_RTG_START);
	raw_spin_unlock_irqrestore(&rtg_lock, flags);
}

void frame_rtg_enqueue_task(int cpu, struct task_struct *p, bool is_wakeup)
{
	enum frame_rtg_cluster cl;

	if (p->rtg_queued_cluster)
		return;

	if (!frame_rtg_task_active(p))
		return;

	cl = frame_rtg_cpu_cluster(cpu);
	p->rtg_queued_cluster = (u8)(cl + 1);
	atomic_inc(&rtg_cluster_nr[cl]);

	if (is_wakeup) {
		if (frame_rtg_task_is_ui(p))
			frame_rtg_on_ui_wakeup(p);
		if (READ_ONCE(rtg_frame_state) == FRAME_RTG_START &&
		    !atomic64_read(&rtg_active_start_ns))
			atomic64_cmpxchg(&rtg_active_start_ns, 0,
					 (s64)ktime_get_mono_fast_ns());
	}
}

void frame_rtg_dequeue_task(struct task_struct *p)
{
	u8 qcl = p->rtg_queued_cluster;

	if (likely(!qcl))
		return;

	p->rtg_queued_cluster = 0;
	if (qcl <= FRAME_RTG_NR_CLUSTERS)
		atomic_dec(&rtg_cluster_nr[qcl - 1]);
}

void frame_rtg_account_exec(struct task_struct *p, int cpu, u64 delta_exec,
			    unsigned long cap_curr)
{
	u64 scaled;

	if (likely(!frame_rtg_task_active(p)))
		return;

	if (unlikely(!p->rtg_queued_cluster) && task_is_running(p) &&
	    task_on_rq_queued(p) && !p->se.sched_delayed)
		frame_rtg_enqueue_task(cpu, p, false);

	if (READ_ONCE(rtg_frame_state) == FRAME_RTG_START &&
	    !atomic64_read(&rtg_active_start_ns)) {
		u64 now = ktime_get_mono_fast_ns();
		u64 start = now > delta_exec ? now - delta_exec : now;

		atomic64_cmpxchg(&rtg_active_start_ns, 0, (s64)start);
	}

	scaled = (delta_exec * cap_curr) >> SCHED_CAPACITY_SHIFT;
	atomic64_add((s64)scaled, &rtg_curr_window_load);
	atomic64_add((s64)delta_exec, &rtg_curr_window_exec);
}

bool frame_rtg_tick(struct task_struct *p)
{
	if (likely(!frame_rtg_task_active(p)))
		return false;

	return frame_rtg_refresh_state(ktime_get_mono_fast_ns());
}

void frame_rtg_update_demand(void)
{
	frame_rtg_refresh_state(ktime_get_mono_fast_ns());
}

unsigned long frame_rtg_cluster_util(int cpu)
{
	enum frame_rtg_cluster cl = frame_rtg_cpu_cluster(cpu);

	if (!atomic_read(&rtg_display_active))
		return 0;

	if (cl != READ_ONCE(rtg_pref_cluster))
		return 0;

	if (atomic_read(&rtg_cluster_nr[cl]) <= 0)
		return 0;

	return READ_ONCE(rtg_frame_util);
}
