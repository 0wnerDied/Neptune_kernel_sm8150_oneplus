/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SCHED_VIP_H
#define _LINUX_SCHED_VIP_H

#include <linux/atomic.h>
#include <linux/ktime.h>
#include <linux/sched.h>
#include <linux/string.h>
#include <linux/types.h>

#define VIP_SLICE_NS		200000ULL
#define VIP_DEPTH_MAX		4U
#define VIP_MAX_DYNAMIC_NS	(32ULL * NSEC_PER_MSEC)
#define VIP_WAIT_SCAN_MAX	8
#define VIP_SLOT_MASK		0xffU
#define VIP_SLOT_MAX		0x7fU

enum vip_type {
	VIP_BINDER = 0,
	VIP_MUTEX = 1,
	VIP_RWSEM = 2,
};

static inline bool task_is_vip(const struct task_struct *p)
{
	return READ_ONCE(p->static_vip) || atomic_read(&p->dynamic_vip) != 0;
}

static inline unsigned int vip_dynamic_count(const struct task_struct *p,
					     enum vip_type type)
{
	return ((unsigned int)atomic_read(&p->dynamic_vip) >>
		((unsigned int)type * 8U)) & VIP_SLOT_MASK;
}

static inline u8 task_vip_depth(const struct task_struct *p)
{
	if (READ_ONCE(p->static_vip))
		return 0;
	return READ_ONCE(p->vip_depth);
}

static inline void vip_set_static(struct task_struct *p, bool enable)
{
	WRITE_ONCE(p->static_vip, enable);
}

static inline bool vip_comm_is_static(const char *comm)
{
	return !strcmp(comm, "surfaceflinger") ||
	       !strcmp(comm, "RenderEngine") ||
	       !strncmp(comm, "composer@", 9) ||
	       !strcmp(comm, "SDM_EventThread") ||
	       !strcmp(comm, "TimerDispatch") ||
	       !strcmp(comm, "app") ||
	       !strcmp(comm, "appSf") ||
	       !strcmp(comm, "audioserver") ||
	       !strcmp(comm, "FastMixer") ||
	       !strcmp(comm, "InputReader") ||
	       !strcmp(comm, "InputDispatcher");
}

static inline void vip_on_set_comm(struct task_struct *p)
{
	if (p->flags & PF_KTHREAD)
		return;

	if (vip_comm_is_static(p->comm))
		WRITE_ONCE(p->static_vip, true);
}

static inline bool vip_dynamic_inc(struct task_struct *p, enum vip_type type,
				   u8 caller_depth)
{
	unsigned int shift = (unsigned int)type * 8U;
	int old, next;

	if (caller_depth >= VIP_DEPTH_MAX)
		return false;

	old = atomic_read(&p->dynamic_vip);
	for (;;) {
		unsigned int cnt = ((unsigned int)old >> shift) & VIP_SLOT_MASK;

		if (cnt >= VIP_SLOT_MAX)
			return false;

		next = old + (1 << shift);
		if (atomic_try_cmpxchg(&p->dynamic_vip, &old, next)) {
			if (old == 0) {
				WRITE_ONCE(p->vip_start_ns,
					   ktime_get_mono_fast_ns());
				WRITE_ONCE(p->vip_depth, caller_depth + 1);
			}
			return true;
		}
	}
}

static inline void vip_dynamic_dec(struct task_struct *p, enum vip_type type)
{
	unsigned int shift = (unsigned int)type * 8U;
	int old, next;

	old = atomic_read(&p->dynamic_vip);
	for (;;) {
		unsigned int cnt = ((unsigned int)old >> shift) & VIP_SLOT_MASK;

		if (!cnt)
			return;

		next = old - (1 << shift);
		if (atomic_try_cmpxchg(&p->dynamic_vip, &old, next)) {
			if (next == 0) {
				WRITE_ONCE(p->vip_depth, 0);
				WRITE_ONCE(p->vip_start_ns, 0);
			}
			return;
		}
	}
}

static inline void vip_check_expire(struct task_struct *p)
{
	u64 start;

	if (likely(!atomic_read(&p->dynamic_vip)))
		return;

	start = READ_ONCE(p->vip_start_ns);
	if (start &&
	    (s64)(ktime_get_mono_fast_ns() - start) >= (s64)VIP_MAX_DYNAMIC_NS) {
		atomic_set(&p->dynamic_vip, 0);
		WRITE_ONCE(p->vip_depth, 0);
		WRITE_ONCE(p->vip_start_ns, 0);
	}
}

#endif /* _LINUX_SCHED_VIP_H */
