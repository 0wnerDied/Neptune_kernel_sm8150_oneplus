// SPDX-License-Identifier: GPL-2.0-only

#include <drm/panel-samsung-oneplus.h>
#include <linux/bio.h>
#include <linux/cgroup.h>
#include <linux/frame_rtg.h>
#include <linux/sched/vip.h>
#include <linux/ioprio.h>
#include <linux/export.h>
#include <linux/mutex.h>
#include <linux/oneplus/sm8150.h>
#include <linux/slab.h>

#include "sched.h"

enum schedtune_compat_flag {
	SCHEDTUNE_PREFER_IDLE,
	SCHEDTUNE_NO_OVERRIDE,
	SCHEDTUNE_COLOCATE,
	SCHEDTUNE_NUM_FLAGS,
};

struct schedtune_compat {
	struct cgroup_subsys_state css;
	struct mutex boost_lock; /* serializes schedtune boost updates */
	struct uclamp_se uc_min;
	struct uclamp_se uc_max;
	unsigned int boost;
	bool is_top_app;
	bool is_foreground;
	bool is_background;
	bool flags[SCHEDTUNE_NUM_FLAGS];
};

#define SCHEDTUNE_THAW_BOOST_MS		800U
#define SCHEDTUNE_THAW_WINDOW_MS	500U
#define SCHEDTUNE_BG_TIMER_SLACK_NS	(40ULL * NSEC_PER_MSEC)
#define SCHEDTUNE_SYSBG_TIMER_SLACK_NS	(20ULL * NSEC_PER_MSEC)
#define SCHEDTUNE_OFF_TIMER_SLACK_NS	(10ULL * NSEC_PER_MSEC)

static DEFINE_STATIC_KEY_FALSE(schedtune_compat_used);
static struct uclamp_se touch_top_app_uc_min __read_mostly;
static struct uclamp_se touch_fg_uc_min __read_mostly;
static struct uclamp_se touch_rt_uc_min __read_mostly;
static unsigned long last_cgroup_thaw_jiffies;
static unsigned long top_app_thaw_boost_until;
static unsigned int top_app_cur_boost;

static bool schedtune_thaw_boost_active(void)
{
	unsigned long until = READ_ONCE(top_app_thaw_boost_until);

	return until && time_before(jiffies, until);
}

static bool schedtune_ui_boost_active(void)
{
	return sm8150_interaction_active() ||
	       schedtune_thaw_boost_active() ||
	       READ_ONCE(top_app_cur_boost) > 0;
}

static void schedtune_arm_thaw_boost(void)
{
	unsigned long until = jiffies + msecs_to_jiffies(SCHEDTUNE_THAW_BOOST_MS);

	if (!until)
		until = 1;
	WRITE_ONCE(top_app_thaw_boost_until, until);
}

void schedtune_compat_note_cgroup_thaw(bool has_top_app)
{
	unsigned long now = jiffies;

	if (!static_branch_unlikely(&schedtune_compat_used))
		return;
	if (samsung_oneplus_panel_get_power_state() != MSM_DPU_PANEL_ON)
		return;

	if (!now)
		now = 1;
	WRITE_ONCE(last_cgroup_thaw_jiffies, now);
	if (has_top_app)
		schedtune_arm_thaw_boost();
}

static struct schedtune_compat *css_schedtune(struct cgroup_subsys_state *css)
{
	return container_of(css, struct schedtune_compat, css);
}

static enum sched_cgrp_role task_cpu_cgrp_role(struct task_struct *p)
{
#ifdef CONFIG_CGROUP_SCHED
	struct task_group *tg = css_tg(task_css(p, cpu_cgrp_id));

	return tg ? READ_ONCE(tg->cgrp_role) : SCHED_CGRP_NONE;
#else
	return SCHED_CGRP_NONE;
#endif
}

static struct uclamp_se schedtune_boost_to_uclamp(unsigned int boost)
{
	struct uclamp_se uc_min = {};
	unsigned int util = DIV_ROUND_CLOSEST(boost * SCHED_CAPACITY_SCALE, 100);

	uclamp_se_set(&uc_min, util, false);
	return uc_min;
}

static bool schedtune_fg_ui_eligible(struct task_struct *p,
				     struct schedtune_compat *st)
{
	if (p->flags & PF_KTHREAD)
		return false;
	if (!st->is_foreground &&
	    task_cpu_cgrp_role(p) != SCHED_CGRP_FOREGROUND)
		return false;

	return READ_ONCE(p->frame_rtg_role) != FRAME_RTG_ROLE_NONE ||
	       p->pid == p->tgid || task_nice(p) < 0;
}

struct uclamp_se schedtune_compat_min(struct task_struct *p)
{
	struct cgroup_subsys_state *css;
	struct schedtune_compat *st;
	struct uclamp_se uc_min;
	u16 binder_uc_min;

	if (!static_branch_unlikely(&schedtune_compat_used))
		return (struct uclamp_se){};

	guard(rcu)();
	css = task_css(p, schedtune_cgrp_id);
	st = css_schedtune(css);
	uc_min = READ_ONCE(st->uc_min);
	if (schedtune_ui_boost_active()) {
		struct uclamp_se boost_min = {};

		if (rt_task(p) && !(p->flags & PF_KTHREAD))
			boost_min = READ_ONCE(touch_rt_uc_min);
		else if (st->is_top_app ||
			 task_cpu_cgrp_role(p) == SCHED_CGRP_TOP_APP)
			boost_min = READ_ONCE(touch_top_app_uc_min);
		else if (schedtune_fg_ui_eligible(p, st))
			boost_min = READ_ONCE(touch_fg_uc_min);

		if (boost_min.value > uc_min.value)
			uc_min = boost_min;
	}

	binder_uc_min = READ_ONCE(p->binder_uc_min);
	if (binder_uc_min > uc_min.value)
		uclamp_se_set(&uc_min, binder_uc_min, false);

	return uc_min;
}

struct uclamp_se schedtune_compat_max(struct task_struct *p)
{
	struct cgroup_subsys_state *css;
	struct schedtune_compat *st;
	struct uclamp_se uc_max = {};
	unsigned int cap = SCHED_CAPACITY_SCALE;

	uclamp_se_set(&uc_max, SCHED_CAPACITY_SCALE, false);

	if (!static_branch_unlikely(&schedtune_compat_used))
		return uc_max;

	if ((p->flags & PF_KTHREAD) || rt_task(p) || task_is_vip(p) ||
	    frame_rtg_task_active(p) || READ_ONCE(p->binder_uc_min) ||
	    READ_ONCE(p->binder_prefer_idle))
		return uc_max;

	guard(rcu)();
	css = task_css(p, schedtune_cgrp_id);
	st = css_schedtune(css);
	if (st->is_top_app || task_cpu_cgrp_role(p) == SCHED_CGRP_TOP_APP)
		return uc_max;

	cap = READ_ONCE(st->uc_max).value;

#ifdef CONFIG_CPUSETS
	if (!st->is_foreground &&
	    task_cpu_cgrp_role(p) != SCHED_CGRP_FOREGROUND) {
		css = task_css(p, cpuset_cgrp_id);
		if (css && css->parent && css->cgroup && css->cgroup->kn) {
			const char *name =
				rcu_dereference(css->cgroup->kn->name);

			if (name) {
				if (!strcmp(name, "background") ||
				    !strcmp(name, "restricted"))
					cap = min(cap, 168U);
				else if (!strcmp(name, "system-background") ||
					 !strcmp(name, "dex2oat"))
					cap = min(cap, 224U);
			}
		}
	}
#endif

	if (cap < SCHED_CAPACITY_SCALE)
		uclamp_se_set(&uc_max, cap, false);

	return uc_max;
}

bool schedtune_compat_prefer_idle(struct task_struct *p)
{
	struct cgroup_subsys_state *css;
	struct schedtune_compat *st;

	if (!static_branch_unlikely(&schedtune_compat_used))
		return false;

	if (READ_ONCE(p->binder_prefer_idle) || task_is_vip(p))
		return true;

	guard(rcu)();
	css = task_css(p, schedtune_cgrp_id);
	st = css_schedtune(css);
	if (READ_ONCE(st->flags[SCHEDTUNE_PREFER_IDLE]) ||
	    task_cpu_cgrp_role(p) == SCHED_CGRP_TOP_APP)
		return true;

	return schedtune_ui_boost_active() &&
	       (st->is_top_app || schedtune_fg_ui_eligible(p, st));
}
EXPORT_SYMBOL_GPL(schedtune_compat_prefer_idle);

u16 schedtune_compat_binder_uc_min(struct task_struct *p)
{
	unsigned long uc_min;

	if (!static_branch_unlikely(&schedtune_compat_used) || !uclamp_is_used())
		return 0;

	uc_min = max_t(unsigned long, uclamp_eff_value(p, UCLAMP_MIN),
		       schedtune_compat_min(p).value);
	return min_t(unsigned long, uc_min, SCHED_CAPACITY_SCALE);
}
EXPORT_SYMBOL_GPL(schedtune_compat_binder_uc_min);

bool schedtune_compat_binder_prefer_idle(struct task_struct *p)
{
	if (!static_branch_unlikely(&schedtune_compat_used))
		return false;

	return schedtune_compat_prefer_idle(p) || rt_task(p);
}
EXPORT_SYMBOL_GPL(schedtune_compat_binder_prefer_idle);

void schedtune_compat_binder_set_boost(struct task_struct *p, u16 uc_min,
				       bool prefer_idle)
{
	u16 old_uc_min = READ_ONCE(p->binder_uc_min);

	WRITE_ONCE(p->binder_uc_min, uc_min);
	WRITE_ONCE(p->binder_prefer_idle, prefer_idle);

	if (old_uc_min == uc_min || !uclamp_is_used() ||
	    !static_branch_unlikely(&schedtune_compat_used))
		return;

	/*
	 * Order the boost update before checking whether @p is queued;
	 * sleeping binder threads pick up the updated clamp on wakeup.
	 */
	smp_mb();
	if (READ_ONCE(p->on_rq))
		uclamp_update_active(p);
}
EXPORT_SYMBOL_GPL(schedtune_compat_binder_set_boost);

bool schedtune_compat_should_pack_silver(struct task_struct *p)
{
	struct cgroup_subsys_state *css;
	struct schedtune_compat *st;
	enum sched_cgrp_role role;
	bool is_top, is_fg, is_bg;

	if (!static_branch_unlikely(&schedtune_compat_used))
		return false;

	if (rt_task(p) || dl_task(p) || p->in_execve)
		return false;

	if (READ_ONCE(p->binder_uc_min) || READ_ONCE(p->binder_prefer_idle) ||
	    frame_rtg_task_active(p))
		return false;

	if (p->flags & PF_KTHREAD) {
		if (p->flags & (PF_NO_SETAFFINITY | PF_PERF_CRITICAL))
			return false;
		if (atomic_read(&p->dynamic_vip) != 0)
			return false;
		if (READ_ONCE(p->static_vip) && sm8150_interaction_active())
			return false;
		return true;
	}

	if (task_is_vip(p))
		return false;

	guard(rcu)();
	css = task_css(p, schedtune_cgrp_id);
	st = css_schedtune(css);
	role = task_cpu_cgrp_role(p);

	is_top = st->is_top_app || role == SCHED_CGRP_TOP_APP;
	is_fg = st->is_foreground || role == SCHED_CGRP_FOREGROUND;
	is_bg = st->is_background ||
		role == SCHED_CGRP_BACKGROUND ||
		role == SCHED_CGRP_SYS_BACKGROUND ||
		role == SCHED_CGRP_DEX2OAT;

	if (is_top)
		return false;
	if (is_bg)
		return true;

	if (task_nice(p) < 0)
		return false;

	return !is_fg && !READ_ONCE(st->uc_min).value &&
	       !READ_ONCE(st->flags[SCHEDTUNE_PREFER_IDLE]);
}

bool schedtune_compat_is_top_app(struct task_struct *p)
{
	struct cgroup_subsys_state *css;

	if (!static_branch_unlikely(&schedtune_compat_used))
		return false;

	guard(rcu)();
	css = task_css(p, schedtune_cgrp_id);
	return css_schedtune(css)->is_top_app ||
	       task_cpu_cgrp_role(p) == SCHED_CGRP_TOP_APP;
}
EXPORT_SYMBOL_GPL(schedtune_compat_is_top_app);

u64 schedtune_compat_timer_slack_ns(struct task_struct *p)
{
	struct cgroup_subsys_state *css;
	struct schedtune_compat *st;
	enum sched_cgrp_role role;
	u64 slack = p->timer_slack_ns;
	u64 floor = 0;

	if (!static_branch_unlikely(&schedtune_compat_used))
		return slack;

	if ((p->flags & PF_KTHREAD) || rt_task(p) || dl_task(p) ||
	    task_is_vip(p) || frame_rtg_task_active(p))
		return slack;

	guard(rcu)();
	css = task_css(p, schedtune_cgrp_id);
	st = css_schedtune(css);
	role = task_cpu_cgrp_role(p);

	if (st->is_top_app || role == SCHED_CGRP_TOP_APP)
		return slack;

	if (css->parent && css->cgroup && css->cgroup->kn) {
		const char *st_name = rcu_dereference(css->cgroup->kn->name);

		if (st_name && !strcmp(st_name, "audio-app"))
			return slack;
	}

	if (st->is_background || role == SCHED_CGRP_BACKGROUND) {
		floor = SCHEDTUNE_BG_TIMER_SLACK_NS;
	} else if (role == SCHED_CGRP_SYS_BACKGROUND ||
		   role == SCHED_CGRP_DEX2OAT) {
		floor = SCHEDTUNE_SYSBG_TIMER_SLACK_NS;
	} else {
#ifdef CONFIG_CPUSETS
		struct cgroup_subsys_state *cpuset_css;

		cpuset_css = task_css(p, cpuset_cgrp_id);
		if (cpuset_css && cpuset_css->parent &&
		    cpuset_css->cgroup && cpuset_css->cgroup->kn) {
			const char *name =
				rcu_dereference(cpuset_css->cgroup->kn->name);

			if (name) {
				if (!strcmp(name, "audio-app"))
					return slack;
				if (!strcmp(name, "background") ||
				    !strcmp(name, "restricted"))
					floor = SCHEDTUNE_BG_TIMER_SLACK_NS;
				else if (!strcmp(name, "system-background") ||
					 !strcmp(name, "dex2oat"))
					floor = SCHEDTUNE_SYSBG_TIMER_SLACK_NS;
			}
		}
#endif
	}

#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
	if (floor < SCHEDTUNE_OFF_TIMER_SLACK_NS &&
	    samsung_oneplus_panel_get_power_state() != MSM_DPU_PANEL_ON)
		floor = SCHEDTUNE_OFF_TIMER_SLACK_NS;
#endif

	return max(slack, floor);
}
EXPORT_SYMBOL_GPL(schedtune_compat_timer_slack_ns);

bool schedtune_compat_is_foreground(struct task_struct *p)
{
	struct cgroup_subsys_state *css;

	if (!static_branch_unlikely(&schedtune_compat_used))
		return false;

	guard(rcu)();
	css = task_css(p, schedtune_cgrp_id);
	return css_schedtune(css)->is_foreground ||
	       task_cpu_cgrp_role(p) == SCHED_CGRP_FOREGROUND;
}

#ifdef CONFIG_BLOCK
u16 schedtune_compat_bio_ioprio(struct bio *bio)
{
	struct task_struct *p;
	bool is_top_app = false, is_fg = false, is_bg = false;

	if (!in_task())
		return bio->bi_ioprio;
	if (IOPRIO_PRIO_CLASS(bio->bi_ioprio) != IOPRIO_CLASS_NONE)
		return bio->bi_ioprio;

	p = current;
	if (p->io_context) {
		u16 prio = READ_ONCE(p->io_context->ioprio);

		if (ioprio_valid(prio))
			return prio;
	}

	if (static_branch_unlikely(&schedtune_compat_used)) {
		struct cgroup_subsys_state *css;
		struct schedtune_compat *st;
		enum sched_cgrp_role role;

		guard(rcu)();
		css = task_css(p, schedtune_cgrp_id);
		st = css_schedtune(css);
		role = task_cpu_cgrp_role(p);
		is_top_app = st->is_top_app || role == SCHED_CGRP_TOP_APP;
		is_fg = st->is_foreground || role == SCHED_CGRP_FOREGROUND;
		is_bg = st->is_background ||
			role == SCHED_CGRP_BACKGROUND ||
			role == SCHED_CGRP_SYS_BACKGROUND ||
			role == SCHED_CGRP_DEX2OAT;
	}

	if (is_top_app || task_is_vip(p) || frame_rtg_task_active(p) ||
	    (rt_task(p) && !(p->flags & PF_KTHREAD)) ||
	    p->in_execve || READ_ONCE(p->binder_uc_min) > 0)
		return IOPRIO_PRIO_VALUE(IOPRIO_CLASS_RT, 1);

	if (is_fg &&
	    ((bio_op(bio) == REQ_OP_READ && !(bio->bi_opf & REQ_RAHEAD)) ||
	     (bio->bi_opf & (REQ_SYNC | REQ_FUA | REQ_PREFLUSH))))
		return IOPRIO_PRIO_VALUE(IOPRIO_CLASS_RT, 1);

	if (is_bg &&
	    !(bio->bi_opf & (REQ_META | REQ_PRIO | REQ_PREFLUSH | REQ_FUA)))
		return IOPRIO_PRIO_VALUE(IOPRIO_CLASS_IDLE, 7);

	return 0;
}
EXPORT_SYMBOL_GPL(schedtune_compat_bio_ioprio);
#endif

void schedtune_compat_on_exec(struct task_struct *p)
{
	if (READ_ONCE(p->binder_uc_min) || READ_ONCE(p->binder_prefer_idle))
		schedtune_compat_binder_set_boost(p, 0, false);

	if (!schedtune_compat_is_top_app(p))
		return;
	if (samsung_oneplus_panel_get_power_state() != MSM_DPU_PANEL_ON)
		return;

	sm8150_wake_transition_boost(80);
}

void schedtune_compat_enable_used(void)
{
	if (!static_branch_unlikely(&schedtune_compat_used))
		static_branch_enable(&schedtune_compat_used);
}

static void schedtune_enable_used(void)
{
	schedtune_compat_enable_used();
}

static void schedtune_enable_boost(void)
{
	schedtune_enable_used();
	sched_uclamp_enable();
}

void schedtune_compat_init_top_app(void)
{
	WRITE_ONCE(touch_top_app_uc_min, schedtune_boost_to_uclamp(45));
	WRITE_ONCE(touch_fg_uc_min, schedtune_boost_to_uclamp(35));
	WRITE_ONCE(touch_rt_uc_min, schedtune_boost_to_uclamp(40));
	schedtune_enable_boost();
}

static struct cgroup_subsys_state *schedtune_css_alloc(struct cgroup_subsys_state *parent)
{
	struct schedtune_compat *st;

	if (parent && parent->parent)
		return ERR_PTR(-EINVAL);

	st = kzalloc_obj(*st);
	if (!st)
		return ERR_PTR(-ENOMEM);

	mutex_init(&st->boost_lock);
	uclamp_se_set(&st->uc_max, SCHED_CAPACITY_SCALE, false);

	return &st->css;
}

static int schedtune_css_online(struct cgroup_subsys_state *css)
{
	struct schedtune_compat *st = css_schedtune(css);
	char name[32];

	if (!css->parent || cgroup_name(css->cgroup, name, sizeof(name)) >= sizeof(name))
		return 0;

	if (!strcmp(name, "top-app")) {
		st->is_top_app = true;
		st->flags[SCHEDTUNE_PREFER_IDLE] = true;
		schedtune_compat_init_top_app();
		if (CONFIG_SCHEDTUNE_COMPAT_TOP_APP_BOOST) {
			st->boost = CONFIG_SCHEDTUNE_COMPAT_TOP_APP_BOOST;
			WRITE_ONCE(top_app_cur_boost, st->boost);
			st->uc_min = schedtune_boost_to_uclamp(st->boost);
			schedtune_enable_boost();
		}
	} else if (!strcmp(name, "foreground")) {
		st->is_foreground = true;
		uclamp_se_set(&st->uc_max, 887, false);
		schedtune_enable_boost();
	} else if (!strcmp(name, "background")) {
		st->is_background = true;
		uclamp_se_set(&st->uc_max, 250, false);
		schedtune_enable_boost();
	} else if (!strcmp(name, "system-background") ||
		   !strcmp(name, "dex2oat")) {
		st->is_background = true;
		uclamp_se_set(&st->uc_max, 320, false);
		schedtune_enable_boost();
	}

	return 0;
}

static void schedtune_css_free(struct cgroup_subsys_state *css)
{
	kfree(css_schedtune(css));
}

static void schedtune_attach(struct cgroup_taskset *tset)
{
	struct cgroup_subsys_state *css;
	struct task_struct *task;
	bool update_uclamp = static_branch_unlikely(&schedtune_compat_used) &&
			     uclamp_is_used();
	bool armed = false;

	cgroup_taskset_for_each(task, css, tset) {
		bool is_top = css_schedtune(css)->is_top_app;

		if (is_top && !armed &&
		    samsung_oneplus_panel_get_power_state() ==
		    MSM_DPU_PANEL_ON) {
			unsigned long last_thaw =
				READ_ONCE(last_cgroup_thaw_jiffies);
			unsigned long win =
				msecs_to_jiffies(SCHEDTUNE_THAW_WINDOW_MS);

			if (cgroup_task_frozen(task) ||
			    (last_thaw && time_before(jiffies, last_thaw + win))) {
				schedtune_arm_thaw_boost();
				armed = true;
			}
		}
		frame_rtg_on_cgroup_attach(task, is_top);
		if (update_uclamp)
			uclamp_update_active(task);
	}
}

static u64 schedtune_boost_read(struct cgroup_subsys_state *css, struct cftype *cft)
{
	return READ_ONCE(css_schedtune(css)->boost);
}

static int schedtune_boost_write(struct cgroup_subsys_state *css, struct cftype *cft, u64 boost)
{
	struct schedtune_compat *st = css_schedtune(css);
	struct css_task_iter it;
	struct task_struct *task;

	if (boost > 100)
		return -EINVAL;

	guard(mutex)(&st->boost_lock);
	if (st->boost == boost)
		return 0;

	if (boost)
		schedtune_enable_boost();

	WRITE_ONCE(st->boost, boost);
	if (st->is_top_app)
		WRITE_ONCE(top_app_cur_boost, boost);
	WRITE_ONCE(st->uc_min, schedtune_boost_to_uclamp(boost));
	css_task_iter_start(css, 0, &it);
	while ((task = css_task_iter_next(&it)))
		uclamp_update_active(task);
	css_task_iter_end(&it);

	return 0;
}

static u64 schedtune_flag_read(struct cgroup_subsys_state *css, struct cftype *cft)
{
	return READ_ONCE(css_schedtune(css)->flags[cft->private]);
}

static int schedtune_flag_write(struct cgroup_subsys_state *css, struct cftype *cft, u64 value)
{
	struct schedtune_compat *st = css_schedtune(css);
	bool old;

	if (value > 1)
		return -EINVAL;

	if (cft->private == SCHEDTUNE_PREFER_IDLE && value)
		schedtune_enable_used();

	old = READ_ONCE(st->flags[cft->private]);
	WRITE_ONCE(st->flags[cft->private], value);
	if (cft->private == SCHEDTUNE_PREFER_IDLE && st->is_foreground &&
	    old != (bool)value &&
	    static_branch_unlikely(&schedtune_compat_used) &&
	    uclamp_is_used()) {
		struct css_task_iter it;
		struct task_struct *task;

		css_task_iter_start(css, 0, &it);
		while ((task = css_task_iter_next(&it)))
			uclamp_update_active(task);
		css_task_iter_end(&it);
	}
	return 0;
}

static struct cftype schedtune_files[] = {
	{
		.name = "boost",
		.read_u64 = schedtune_boost_read,
		.write_u64 = schedtune_boost_write,
	}, {
		.name = "prefer_idle",
		.private = SCHEDTUNE_PREFER_IDLE,
		.read_u64 = schedtune_flag_read,
		.write_u64 = schedtune_flag_write,
	}, {
		.name = "sched_boost_no_override",
		.private = SCHEDTUNE_NO_OVERRIDE,
		.read_u64 = schedtune_flag_read,
		.write_u64 = schedtune_flag_write,
	}, {
		.name = "colocate",
		.private = SCHEDTUNE_COLOCATE,
		.read_u64 = schedtune_flag_read,
		.write_u64 = schedtune_flag_write,
	},
	{ }
};

struct cgroup_subsys schedtune_cgrp_subsys = {
	.css_alloc = schedtune_css_alloc,
	.css_online = schedtune_css_online,
	.css_free = schedtune_css_free,
	.attach = schedtune_attach,
	.legacy_cftypes = schedtune_files,
};
