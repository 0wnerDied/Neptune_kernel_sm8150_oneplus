// SPDX-License-Identifier: GPL-2.0-only
#include "hook/tp_marker.h"

#include <linux/cred.h>
#include <linux/sched/signal.h>

#include "policy/allowlist.h"
#include "selinux/selinux.h"

void ksu_mark_task(struct task_struct *t, bool mark)
{
	if (mark)
		set_tsk_thread_flag(t, TIF_KSU_TASK_MARK);
	else
		clear_tsk_thread_flag(t, TIF_KSU_TASK_MARK);
}

void ksu_unmark_current(void)
{
	ksu_mark_task(current, false);
}

static void handle_process_mark(bool mark)
{
	struct task_struct *p, *t;

	read_lock(&tasklist_lock);
	for_each_process_thread(p, t) {
		ksu_mark_task(t, mark);
	}
	read_unlock(&tasklist_lock);
}

void ksu_mark_all_process(void)
{
	handle_process_mark(true);
}

void ksu_unmark_all_process(void)
{
	handle_process_mark(false);
}

void ksu_mark_running_process(void)
{
	struct task_struct *p, *t;

	read_lock(&tasklist_lock);
	for_each_process_thread(p, t) {
		if (t->pid != 1 && !t->mm)
			continue;
		const struct cred *cred = get_task_cred(t);
		uid_t uid = cred->uid.val;
		bool ksu_root_process = (uid == 0 && is_task_ksu_domain(cred));
		bool is_zygote_process = is_zygote(cred);
		bool is_shell = (uid == 2000);
		bool is_init_proc = (t->pid == 1);

		ksu_mark_task(t, ksu_root_process || is_zygote_process ||
			      is_shell || is_init_proc ||
					 ksu_is_allow_uid(uid));
		put_cred(cred);
	}
	read_unlock(&tasklist_lock);
}

int ksu_get_task_mark(pid_t pid)
{
	struct task_struct *task;
	int marked = -ESRCH;

	rcu_read_lock();
	task = find_task_by_vpid(pid);
	if (task)
		marked = ksu_task_marked(task) ? 1 : 0;
	rcu_read_unlock();

	return marked;
}

int ksu_set_task_mark(pid_t pid, bool mark)
{
	struct task_struct *task;
	int ret = -ESRCH;

	rcu_read_lock();
	task = find_task_by_vpid(pid);
	if (task) {
		ksu_mark_task(task, mark);
		ret = 0;
	}
	rcu_read_unlock();

	return ret;
}
