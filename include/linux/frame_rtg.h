/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_FRAME_RTG_H
#define _LINUX_FRAME_RTG_H

#include <linux/cpumask.h>
#include <linux/types.h>

struct task_struct;

enum frame_rtg_cluster {
	FRAME_RTG_SILVER = 0,
	FRAME_RTG_GOLD = 1,
	FRAME_RTG_PRIME = 2,
	FRAME_RTG_NR_CLUSTERS = 3,
};

#define FRAME_RTG_ROLE_NONE	0U
#define FRAME_RTG_ROLE_UI	1U
#define FRAME_RTG_ROLE_RENDER	2U

#ifdef CONFIG_SCHEDTUNE_COMPAT
bool frame_rtg_task_active(const struct task_struct *p);
bool frame_rtg_task_is_ui(const struct task_struct *p);
enum frame_rtg_cluster frame_rtg_cpu_cluster(int cpu);
enum frame_rtg_cluster frame_rtg_preferred_cluster(void);
const struct cpumask *frame_rtg_cluster_mask(enum frame_rtg_cluster cl);
void frame_rtg_on_cgroup_attach(struct task_struct *p, bool is_top_app);
void frame_rtg_on_set_comm(struct task_struct *p);
void frame_rtg_binder_inc(struct task_struct *p);
void frame_rtg_binder_dec(struct task_struct *p);
void frame_rtg_set_display_active(bool active);
void frame_rtg_on_vblank(unsigned int vrefresh);
void frame_rtg_on_commit_kickoff(unsigned int vrefresh);
void frame_rtg_on_ui_wakeup(struct task_struct *p);
void frame_rtg_account_exec(struct task_struct *p, int cpu, u64 delta_exec,
			    unsigned long cap_curr);
bool frame_rtg_tick(struct task_struct *p);
void frame_rtg_enqueue_task(int cpu, struct task_struct *p, bool is_wakeup);
void frame_rtg_dequeue_task(struct task_struct *p);
unsigned long frame_rtg_cluster_util(int cpu);
void frame_rtg_update_demand(void);
#else
static inline bool frame_rtg_task_active(const struct task_struct *p)
{
	return false;
}

static inline bool frame_rtg_task_is_ui(const struct task_struct *p)
{
	return false;
}

static inline enum frame_rtg_cluster frame_rtg_cpu_cluster(int cpu)
{
	return FRAME_RTG_SILVER;
}

static inline enum frame_rtg_cluster frame_rtg_preferred_cluster(void)
{
	return FRAME_RTG_SILVER;
}

static const inline struct cpumask *
frame_rtg_cluster_mask(enum frame_rtg_cluster cl)
{
	return cpu_possible_mask;
}

static inline void frame_rtg_on_cgroup_attach(struct task_struct *p,
					      bool is_top_app)
{
}

static inline void frame_rtg_on_set_comm(struct task_struct *p) {}
static inline void frame_rtg_binder_inc(struct task_struct *p) {}
static inline void frame_rtg_binder_dec(struct task_struct *p) {}
static inline void frame_rtg_set_display_active(bool active) {}
static inline void frame_rtg_on_vblank(unsigned int vrefresh) {}
static inline void frame_rtg_on_commit_kickoff(unsigned int vrefresh) {}
static inline void frame_rtg_on_ui_wakeup(struct task_struct *p) {}
static inline void frame_rtg_account_exec(struct task_struct *p, int cpu,
					  u64 delta_exec,
					  unsigned long cap_curr)
{
}

static inline bool frame_rtg_tick(struct task_struct *p)
{
	return false;
}

static inline void frame_rtg_enqueue_task(int cpu, struct task_struct *p,
					  bool is_wakeup)
{
}

static inline void frame_rtg_dequeue_task(struct task_struct *p) {}

static inline unsigned long frame_rtg_cluster_util(int cpu)
{
	return 0;
}

static inline void frame_rtg_update_demand(void) {}
#endif /* CONFIG_SCHEDTUNE_COMPAT */

#endif /* _LINUX_FRAME_RTG_H */
