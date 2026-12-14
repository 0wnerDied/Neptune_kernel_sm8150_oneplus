/* SPDX-License-Identifier: GPL-2.0 */
#undef TRACE_SYSTEM
#define TRACE_SYSTEM dtask
#define TRACE_INCLUDE_PATH trace/hooks

#if !defined(_TRACE_HOOK_DTASK_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_HOOK_DTASK_H

#include <trace/hooks/vendor_hooks.h>

/*
 * Following tracepoints are not exported in tracefs and provide a
 * mechanism for vendor modules to hook and extend functionality
 */

struct mutex;
struct mutex_waiter;
struct rt_mutex_base;
struct rw_semaphore;

DECLARE_HOOK(android_vh_alter_mutex_list_add,
	TP_PROTO(struct mutex *lock,
		struct mutex_waiter *waiter,
		bool *already_on_list),
	TP_ARGS(lock, waiter, already_on_list));
DECLARE_HOOK(android_vh_mutex_unlock_slowpath,
	TP_PROTO(struct mutex *lock),
	TP_ARGS(lock));
DECLARE_RESTRICTED_HOOK(android_rvh_dpm_prepare,
	TP_PROTO(int flag),
	TP_ARGS(flag), 1);

DECLARE_HOOK(android_vh_mutex_wait_start,
	TP_PROTO(struct mutex *lock),
	TP_ARGS(lock));
DECLARE_HOOK(android_vh_mutex_wait_finish,
	TP_PROTO(struct mutex *lock),
	TP_ARGS(lock));
DECLARE_HOOK(android_vh_mutex_init,
	TP_PROTO(struct mutex *lock),
	TP_ARGS(lock));
DECLARE_HOOK(android_vh_rtmutex_wait_start,
	TP_PROTO(struct rt_mutex_base *lock),
	TP_ARGS(lock));
DECLARE_HOOK(android_vh_rtmutex_wait_finish,
	TP_PROTO(struct rt_mutex_base *lock),
	TP_ARGS(lock));

DECLARE_HOOK(android_vh_rwsem_read_wait_start,
	TP_PROTO(struct rw_semaphore *sem),
	TP_ARGS(sem));
DECLARE_HOOK(android_vh_rwsem_read_wait_finish,
	TP_PROTO(struct rw_semaphore *sem),
	TP_ARGS(sem));
DECLARE_HOOK(android_vh_rwsem_write_wait_start,
	TP_PROTO(struct rw_semaphore *sem),
	TP_ARGS(sem));
DECLARE_HOOK(android_vh_rwsem_write_wait_finish,
	TP_PROTO(struct rw_semaphore *sem),
	TP_ARGS(sem));

struct device;
DECLARE_HOOK(android_vh_dpm_wait_start,
	TP_PROTO(struct device *dev),
	TP_ARGS(dev));
DECLARE_HOOK(android_vh_dpm_wait_finish,
	TP_PROTO(struct device *dev),
	TP_ARGS(dev));

struct irq_desc;
DECLARE_HOOK(android_vh_sync_irq_wait_start,
	TP_PROTO(struct irq_desc *desc),
	TP_ARGS(desc));
DECLARE_HOOK(android_vh_sync_irq_wait_finish,
	TP_PROTO(struct irq_desc *desc),
	TP_ARGS(desc));

struct workqueue_struct;
DECLARE_HOOK(android_vh_flush_wq_wait_start,
	TP_PROTO(struct workqueue_struct *wq),
	TP_ARGS(wq));
DECLARE_HOOK(android_vh_flush_wq_wait_finish,
	TP_PROTO(struct workqueue_struct *wq),
	TP_ARGS(wq));

struct work_struct;
DECLARE_HOOK(android_vh_flush_work_wait_start,
	TP_PROTO(struct work_struct *work),
	TP_ARGS(work));
DECLARE_HOOK(android_vh_flush_work_wait_finish,
	TP_PROTO(struct work_struct *work),
	TP_ARGS(work));

struct task_struct;
struct rq;
DECLARE_HOOK(android_vh_sched_show_task,
	TP_PROTO(struct task_struct *task),
	TP_ARGS(task));

DECLARE_HOOK(android_vh_set_tsk_need_resched_lazy,
	TP_PROTO(struct task_struct *p, struct rq *rq, int *need_lazy),
	TP_ARGS(p, rq, need_lazy));

DECLARE_HOOK(android_vh_lock_delay_schedule,
	TP_PROTO(struct task_struct *prev, int sched_mode, bool *ext_slice),
	TP_ARGS(prev, sched_mode, ext_slice));
DECLARE_HOOK(android_vh_lock_task_fork,
	TP_PROTO(struct task_struct *p),
	TP_ARGS(p));
DECLARE_HOOK(android_vh_lock_task_exit,
	TP_PROTO(struct task_struct *p),
	TP_ARGS(p));

#endif /* _TRACE_HOOK_DTASK_H */
/* This part must be outside protection */
#include <trace/define_trace.h>
