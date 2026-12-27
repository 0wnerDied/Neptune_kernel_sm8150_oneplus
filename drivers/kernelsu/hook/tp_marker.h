/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __KSU_H_TP_MARKER
#define __KSU_H_TP_MARKER

#include <linux/sched.h>
#include <linux/thread_info.h>

#define TIF_KSU_TASK_MARK 62

static inline bool ksu_task_marked(struct task_struct *t)
{
	return test_tsk_thread_flag(t, TIF_KSU_TASK_MARK);
}

void ksu_mark_task(struct task_struct *t, bool mark);
void ksu_unmark_current(void);
void ksu_mark_all_process(void);
void ksu_unmark_all_process(void);
void ksu_mark_running_process(void);

int ksu_get_task_mark(pid_t pid);
int ksu_set_task_mark(pid_t pid, bool mark);

#endif
