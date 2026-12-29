// SPDX-License-Identifier: GPL-2.0
#include <linux/cgroup.h>
#include <linux/export.h>
#include <linux/jiffies.h>
#include <linux/oneplus/sm8150.h>
#include <linux/sched.h>
#include <linux/sched/mm.h>
#include <linux/sched/task.h>
#include <linux/sched/signal.h>
#include <linux/spinlock.h>
#include <linux/swap.h>
#include <linux/workqueue.h>
#include <linux/zswapd.h>

#include "cgroup-internal.h"

#include <trace/events/cgroup.h>

/*
 * Frozen cgroups are tracked on freezer_reclaim_list ordered oldest-frozen
 * first instead of paging out 100% of private anonymous memory on an
 * unconditional timer. zswapd drains bounded chunks on memory pressure once a
 * cgroup has stayed frozen for FREEZER_RECLAIM_MIN_FROZEN_MS, while preserving
 * a FREEZER_RECLAIM_COOLDOWN_MS cooldown across transient thaws.
 *
 * Lock order: cgroup_mutex -> css_set_lock -> freezer_reclaim_lock.
 * freezer_reclaim_lock is a leaf lock taken with interrupts disabled, and
 * css_put() is never called under it. Each cgroup linked on
 * freezer_reclaim_list owns a css reference transferred when unlinked.
 */
#define FREEZER_RECLAIM_MIN_FROZEN_MS	30000
#define FREEZER_RECLAIM_COOLDOWN_MS	30000
#define FREEZER_FILE_COLD_MIN_FROZEN_MS	600000
#define FREEZER_RECLAIM_MAX_MMS		16
#define FREEZER_RECLAIM_MIN_SWAP	((long)(SWAP_CLUSTER_MAX * 64))
#define FREEZER_RECLAIM_MAX_SCAN_CGRPS	64

static DEFINE_SPINLOCK(freezer_reclaim_lock);
static LIST_HEAD(freezer_reclaim_list);
static unsigned long freezer_reclaim_next_jiffies;

static void freezer_reclaim_update_next_locked(void)
{
	struct cgroup *iter;
	unsigned long earliest = 0;
	bool found = false;

	lockdep_assert_held(&freezer_reclaim_lock);

	list_for_each_entry(iter, &freezer_reclaim_list, freezer.reclaim_node) {
		if (!found ||
		    time_before(iter->freezer.reclaim_due_jiffies, earliest)) {
			earliest = iter->freezer.reclaim_due_jiffies;
			found = true;
		}
	}

	if (found)
		WRITE_ONCE(freezer_reclaim_next_jiffies, earliest);
}

/*
 * Queue @cgrp onto freezer_reclaim_list oldest-frozen first while preserving
 * any active re-freeze cooldown from a prior reclaim pass.
 */
static void freezer_reclaim_queue(struct cgroup *cgrp)
{
	unsigned long flags, now, due;
	bool added = false;

	lockdep_assert_held(&css_set_lock);

	if (!cgroup_parent(cgrp) || cgroup_is_dead(cgrp) ||
	    cgrp->freezer.nr_frozen_tasks <= 0)
		return;

	now = jiffies;
	due = now + msecs_to_jiffies(FREEZER_RECLAIM_MIN_FROZEN_MS);

	spin_lock_irqsave(&freezer_reclaim_lock, flags);
	if (list_empty(&cgrp->freezer.reclaim_node) &&
	    css_tryget(&cgrp->self)) {
		if (cgrp->freezer.reclaim_done &&
		    time_after(cgrp->freezer.reclaim_due_jiffies, now) &&
		    time_before(cgrp->freezer.reclaim_due_jiffies,
				now + msecs_to_jiffies(FREEZER_RECLAIM_COOLDOWN_MS) + HZ)) {
			due = now + msecs_to_jiffies(FREEZER_FILE_COLD_MIN_FROZEN_MS);
		} else {
			cgrp->freezer.reclaim_done = false;
		}
		cgrp->freezer.frozen_since_jiffies = now;
		cgrp->freezer.file_cold_done = false;
		cgrp->freezer.reclaim_addr = 0;
		cgrp->freezer.reclaim_due_jiffies = due;
		if (list_empty(&freezer_reclaim_list)) {
			WRITE_ONCE(freezer_reclaim_next_jiffies, due);
			/* Publish deadline before list becomes non-empty. */
			smp_wmb();
		}
		list_add_tail(&cgrp->freezer.reclaim_node,
			      &freezer_reclaim_list);
		freezer_reclaim_update_next_locked();
		added = true;
	}
	spin_unlock_irqrestore(&freezer_reclaim_lock, flags);

	if (added)
		zswapd_schedule_frozen_work();
}

/*
 * Unlink @cgrp on thaw or destruction without wiping its cooldown deadline
 * so brief binder/broadcast thaws do not trigger repeat pageout churn.
 */
void cgroup_freezer_reclaim_cancel(struct cgroup *cgrp)
{
	unsigned long flags;
	bool queued;

	spin_lock_irqsave(&freezer_reclaim_lock, flags);
	cgrp->freezer.reclaim_addr = 0;
	queued = !list_empty(&cgrp->freezer.reclaim_node);
	if (queued) {
		list_del_init(&cgrp->freezer.reclaim_node);
		freezer_reclaim_update_next_locked();
	}
	spin_unlock_irqrestore(&freezer_reclaim_lock, flags);

	if (queued)
		css_put(&cgrp->self);
}

#ifdef CONFIG_SWAP
struct freezer_reclaim_abort_ctx {
	struct cgroup *cgrp;
	bool (*caller_abort)(void *priv);
	void *caller_priv;
};

static long freezer_reclaim_min_swap(void)
{
	return max_t(long, READ_ONCE(total_swap_pages) / 16,
		     FREEZER_RECLAIM_MIN_SWAP);
}

static bool freezer_reclaim_should_abort(void *priv)
{
	struct freezer_reclaim_abort_ctx *ctx = priv;
	struct cgroup *cgrp = ctx->cgrp;

	if (!test_bit(CGRP_FROZEN, &cgrp->flags) || cgroup_is_dead(cgrp) ||
	    get_nr_swap_pages() < freezer_reclaim_min_swap())
		return true;

	return ctx->caller_abort && ctx->caller_abort(ctx->caller_priv);
}

static bool freezer_file_cold_should_abort(void *priv)
{
	struct freezer_reclaim_abort_ctx *ctx = priv;
	struct cgroup *cgrp = ctx->cgrp;

	if (!test_bit(CGRP_FROZEN, &cgrp->flags) || cgroup_is_dead(cgrp))
		return true;

	return ctx->caller_abort && ctx->caller_abort(ctx->caller_priv);
}

/*
 * Reclaim up to @max_pages from @cgrp and either transfer the caller's css
 * reference back to freezer_reclaim_list or drop it once done.
 */
static unsigned long
freezer_reclaim_cgroup_chunk(struct cgroup *cgrp, unsigned long max_pages,
			     bool (*caller_abort)(void *priv),
			     void *caller_priv, bool *caller_stopped)
{
	struct freezer_reclaim_abort_ctx ctx = {
		.cgrp = cgrp,
		.caller_abort = caller_abort,
		.caller_priv = caller_priv,
	};
	struct mm_struct *mms[FREEZER_RECLAIM_MAX_MMS];
	unsigned int nr_mms = 0, i, j;
	unsigned long reclaimed = 0;
	unsigned long next_addr = 0;
	struct css_task_iter it;
	struct task_struct *task;
	bool need_anon = !READ_ONCE(cgrp->freezer.reclaim_done);
	unsigned long cold_due = READ_ONCE(cgrp->freezer.frozen_since_jiffies) +
		msecs_to_jiffies(FREEZER_FILE_COLD_MIN_FROZEN_MS);
	bool run_file_cold = !need_anon &&
		!READ_ONCE(cgrp->freezer.file_cold_done) &&
		time_after_eq(jiffies, cold_due);
	bool all_completed = true;
	bool aborted = false;

	if (!test_bit(CGRP_FROZEN, &cgrp->flags) || cgroup_is_dead(cgrp))
		goto out_put;

	if (need_anon || run_file_cold) {
		css_task_iter_start(&cgrp->self, CSS_TASK_ITER_PROCS, &it);
		while (nr_mms < ARRAY_SIZE(mms) &&
		       (task = css_task_iter_next(&it))) {
			struct mm_struct *mm = get_task_mm(task);

			if (!mm)
				continue;

			for (j = 0; j < nr_mms; j++) {
				if (mms[j] == mm)
					break;
			}
			if (j < nr_mms) {
				mmput(mm);
				continue;
			}
			mms[nr_mms++] = mm;
		}
		css_task_iter_end(&it);
	}

	if (need_anon) {
		for (i = 0; i < nr_mms; i++) {
			if (!aborted && reclaimed < max_pages &&
			    oneplus_vbswap_reclaim_ok()) {
				unsigned long start_addr = nr_mms == 1 ?
					READ_ONCE(cgrp->freezer.reclaim_addr) :
					0;
				unsigned long mm_next = 0;
				bool mm_done = false;

				reclaimed += mm_proactive_pageout_anon(mms[i],
						start_addr,
						max_pages - reclaimed,
						&mm_done, &mm_next,
						freezer_reclaim_should_abort,
						&ctx);
				if (!mm_done) {
					all_completed = false;
					if (nr_mms == 1)
						next_addr = mm_next;
				}
				aborted = freezer_reclaim_should_abort(&ctx);
			} else {
				all_completed = false;
			}
			mmput(mms[i]);
		}
	} else if (run_file_cold) {
		for (i = 0; i < nr_mms; i++) {
			if (!aborted) {
				bool done;

				done = mm_proactive_cold_ro_file(mms[i],
								 freezer_file_cold_should_abort,
								 &ctx);
				if (!done)
					all_completed = false;
				aborted = freezer_file_cold_should_abort(&ctx);
			} else {
				all_completed = false;
			}
			mmput(mms[i]);
		}
	}
	if (aborted)
		all_completed = false;

	if (caller_abort && caller_abort(caller_priv))
		*caller_stopped = true;
	if (need_anon &&
	    (get_nr_swap_pages() < freezer_reclaim_min_swap() ||
	     !oneplus_vbswap_reclaim_ok()))
		*caller_stopped = true;

	spin_lock_irq(&freezer_reclaim_lock);
	if (test_bit(CGRP_FROZEN, &cgrp->flags) && !cgroup_is_dead(cgrp) &&
	    list_empty(&cgrp->freezer.reclaim_node)) {
		bool requeue = false;
		unsigned long due = jiffies;

		if (need_anon) {
			if (all_completed) {
				cgrp->freezer.reclaim_done = true;
				cgrp->freezer.reclaim_addr = 0;
				if (nr_mms && !cgrp->freezer.file_cold_done) {
					unsigned long next_cold =
						cgrp->freezer.frozen_since_jiffies +
						msecs_to_jiffies(FREEZER_FILE_COLD_MIN_FROZEN_MS);

					due = time_after(next_cold, jiffies) ?
						next_cold : jiffies;
					requeue = true;
				} else {
					cgrp->freezer.file_cold_done = true;
					cgrp->freezer.reclaim_due_jiffies =
						jiffies +
						msecs_to_jiffies(FREEZER_RECLAIM_COOLDOWN_MS);
				}
			} else {
				due = reclaimed > 0 ? jiffies :
					jiffies + msecs_to_jiffies(1000);
				cgrp->freezer.reclaim_done = false;
				cgrp->freezer.reclaim_addr =
					nr_mms == 1 ? next_addr : 0;
				requeue = true;
			}
		} else if (run_file_cold) {
			if (all_completed) {
				cgrp->freezer.file_cold_done = true;
				cgrp->freezer.reclaim_due_jiffies =
					jiffies +
					msecs_to_jiffies(FREEZER_RECLAIM_COOLDOWN_MS);
			} else {
				due = jiffies + msecs_to_jiffies(1000);
				requeue = true;
			}
		} else if (!cgrp->freezer.file_cold_done) {
			unsigned long next_cold =
				cgrp->freezer.frozen_since_jiffies +
				msecs_to_jiffies(FREEZER_FILE_COLD_MIN_FROZEN_MS);

			due = time_after(next_cold, jiffies) ?
				next_cold : jiffies;
			requeue = true;
		}

		if (requeue) {
			cgrp->freezer.reclaim_due_jiffies = due;
			if (list_empty(&freezer_reclaim_list)) {
				WRITE_ONCE(freezer_reclaim_next_jiffies, due);
				/* Publish deadline before list becomes non-empty. */
				smp_wmb();
			}
			if (reclaimed > 0)
				list_add(&cgrp->freezer.reclaim_node,
					 &freezer_reclaim_list);
			else
				list_add_tail(&cgrp->freezer.reclaim_node,
					      &freezer_reclaim_list);
			freezer_reclaim_update_next_locked();
			cgrp = NULL;
		}
	}
	spin_unlock_irq(&freezer_reclaim_lock);

out_put:
	if (cgrp)
		css_put(&cgrp->self);

	return reclaimed;
}

bool cgroup_freezer_reclaim_has_pending(void)
{
	return !list_empty_careful(&freezer_reclaim_list);
}

bool cgroup_freezer_reclaim_ready(void)
{
	if (list_empty_careful(&freezer_reclaim_list))
		return false;

	/* Pair with smp_wmb() publishing freezer_reclaim_next_jiffies. */
	smp_rmb();
	return time_after_eq(jiffies, READ_ONCE(freezer_reclaim_next_jiffies));
}

unsigned long cgroup_freezer_reclaim_chunk(unsigned long max_pages,
					   bool (*should_abort)(void *priv),
					   void *priv)
{
	unsigned int scanned = 0;

	if (!max_pages || !oneplus_vbswap_reclaim_ok() ||
	    get_nr_swap_pages() < freezer_reclaim_min_swap())
		return 0;

	while (scanned++ < FREEZER_RECLAIM_MAX_SCAN_CGRPS) {
		struct cgroup *iter, *cgrp = NULL;
		unsigned long now = jiffies;
		bool caller_stopped = false;
		unsigned long reclaimed;

		if (should_abort && should_abort(priv))
			break;

		spin_lock_irq(&freezer_reclaim_lock);
		list_for_each_entry(iter, &freezer_reclaim_list,
				    freezer.reclaim_node) {
			if (time_after_eq(now,
					  iter->freezer.reclaim_due_jiffies)) {
				list_del_init(&iter->freezer.reclaim_node);
				freezer_reclaim_update_next_locked();
				cgrp = iter;
				break;
			}
		}
		spin_unlock_irq(&freezer_reclaim_lock);

		if (!cgrp)
			break;

		reclaimed = freezer_reclaim_cgroup_chunk(cgrp, max_pages,
							 should_abort, priv,
							 &caller_stopped);
		if (reclaimed || caller_stopped)
			return reclaimed;
	}

	return 0;
}
#endif /* CONFIG_SWAP */

/*
 * Update CGRP_FROZEN of cgroup.flag
 * Return true if flags is updated; false if flags has no change
 */
static bool cgroup_update_frozen_flag(struct cgroup *cgrp, bool frozen)
{
	lockdep_assert_held(&css_set_lock);

	/* Already there? */
	if (test_bit(CGRP_FROZEN, &cgrp->flags) == frozen)
		return false;

	if (frozen) {
		set_bit(CGRP_FROZEN, &cgrp->flags);
		freezer_reclaim_queue(cgrp);
	} else {
		clear_bit(CGRP_FROZEN, &cgrp->flags);
		cgroup_freezer_reclaim_cancel(cgrp);
	}

	cgroup_file_notify(&cgrp->events_file);
	TRACE_CGROUP_PATH(notify_frozen, cgrp, frozen);
	return true;
}

/*
 * Propagate the cgroup frozen state upwards by the cgroup tree.
 */
static void cgroup_propagate_frozen(struct cgroup *cgrp, bool frozen)
{
	int desc = 1;

	/*
	 * If the new state is frozen, some freezing ancestor cgroups may change
	 * their state too, depending on if all their descendants are frozen.
	 *
	 * Otherwise, all ancestor cgroups are forced into the non-frozen state.
	 */
	while ((cgrp = cgroup_parent(cgrp))) {
		if (frozen) {
			cgrp->freezer.nr_frozen_descendants += desc;
			if (!test_bit(CGRP_FREEZE, &cgrp->flags) ||
			    (cgrp->freezer.nr_frozen_descendants !=
			    cgrp->nr_descendants))
				continue;
		} else {
			cgrp->freezer.nr_frozen_descendants -= desc;
		}

		if (cgroup_update_frozen_flag(cgrp, frozen))
			desc++;
	}
}

/*
 * Revisit the cgroup frozen state.
 * Checks if the cgroup is really frozen and perform all state transitions.
 */
void cgroup_update_frozen(struct cgroup *cgrp)
{
	bool frozen;

	/*
	 * If the cgroup has to be frozen (CGRP_FREEZE bit set),
	 * and all tasks are frozen and/or stopped, let's consider
	 * the cgroup frozen. Otherwise it's not frozen.
	 */
	frozen = test_bit(CGRP_FREEZE, &cgrp->flags) &&
		cgrp->freezer.nr_frozen_tasks == __cgroup_task_count(cgrp);

	/* If flags is updated, update the state of ancestor cgroups. */
	if (cgroup_update_frozen_flag(cgrp, frozen))
		cgroup_propagate_frozen(cgrp, frozen);
}

/*
 * Increment cgroup's nr_frozen_tasks.
 */
static void cgroup_inc_frozen_cnt(struct cgroup *cgrp)
{
	cgrp->freezer.nr_frozen_tasks++;
}

/*
 * Decrement cgroup's nr_frozen_tasks.
 */
static void cgroup_dec_frozen_cnt(struct cgroup *cgrp)
{
	cgrp->freezer.nr_frozen_tasks--;
	WARN_ON_ONCE(cgrp->freezer.nr_frozen_tasks < 0);
}

/*
 * Enter frozen/stopped state, if not yet there. Update cgroup's counters,
 * and revisit the state of the cgroup, if necessary.
 */
void cgroup_enter_frozen(void)
{
	struct cgroup *cgrp;

	if (current->frozen)
		return;

	spin_lock_irq(&css_set_lock);
	current->frozen = true;
	cgrp = task_dfl_cgroup(current);
	cgroup_inc_frozen_cnt(cgrp);
	cgroup_update_frozen(cgrp);
	spin_unlock_irq(&css_set_lock);
}

/*
 * Conditionally leave frozen/stopped state. Update cgroup's counters,
 * and revisit the state of the cgroup, if necessary.
 *
 * If always_leave is not set, and the cgroup is freezing,
 * we're racing with the cgroup freezing. In this case, we don't
 * drop the frozen counter to avoid a transient switch to
 * the unfrozen state.
 */
void cgroup_leave_frozen(bool always_leave)
{
	struct cgroup *cgrp;

	spin_lock_irq(&css_set_lock);
	cgrp = task_dfl_cgroup(current);
	if (always_leave || !test_bit(CGRP_FREEZE, &cgrp->flags)) {
		cgroup_dec_frozen_cnt(cgrp);
		cgroup_update_frozen(cgrp);
		WARN_ON_ONCE(!current->frozen);
		current->frozen = false;
	} else if (!(current->jobctl & JOBCTL_TRAP_FREEZE)) {
		spin_lock(&current->sighand->siglock);
		current->jobctl |= JOBCTL_TRAP_FREEZE;
		set_thread_flag(TIF_SIGPENDING);
		spin_unlock(&current->sighand->siglock);
	}
	spin_unlock_irq(&css_set_lock);
}

/*
 * Freeze or unfreeze the task by setting or clearing the JOBCTL_TRAP_FREEZE
 * jobctl bit.
 */
static void cgroup_freeze_task(struct task_struct *task, bool freeze)
{
	unsigned long flags;

	/* If the task is about to die, don't bother with freezing it. */
	if (!lock_task_sighand(task, &flags))
		return;

	if (freeze) {
		task->jobctl |= JOBCTL_TRAP_FREEZE;
		signal_wake_up(task, false);
	} else {
		task->jobctl &= ~JOBCTL_TRAP_FREEZE;
		wake_up_process(task);
	}

	unlock_task_sighand(task, &flags);
}

/*
 * Freeze or unfreeze all tasks in the given cgroup.
 */
static void cgroup_do_freeze(struct cgroup *cgrp, bool freeze, u64 ts_nsec)
{
	struct css_task_iter it;
	struct task_struct *task;
	bool has_top_app = false;

	lockdep_assert_held(&cgroup_mutex);

	spin_lock_irq(&css_set_lock);
	write_seqcount_begin(&cgrp->freezer.freeze_seq);
	if (freeze) {
		set_bit(CGRP_FREEZE, &cgrp->flags);
		cgrp->freezer.freeze_start_nsec = ts_nsec;
	} else {
		clear_bit(CGRP_FREEZE, &cgrp->flags);
		cgrp->freezer.frozen_nsec += (ts_nsec -
			cgrp->freezer.freeze_start_nsec);
	}
	write_seqcount_end(&cgrp->freezer.freeze_seq);
	spin_unlock_irq(&css_set_lock);

	if (freeze)
		TRACE_CGROUP_PATH(freeze, cgrp);
	else
		TRACE_CGROUP_PATH(unfreeze, cgrp);

	css_task_iter_start(&cgrp->self, 0, &it);
	while ((task = css_task_iter_next(&it))) {
		/*
		 * Ignore kernel threads here. Freezing cgroups containing
		 * kthreads isn't supported.
		 */
		if (task->flags & PF_KTHREAD)
			continue;
		if (!freeze && !has_top_app && schedtune_compat_is_top_app(task))
			has_top_app = true;
		cgroup_freeze_task(task, freeze);
	}
	css_task_iter_end(&it);

	if (!freeze)
		schedtune_compat_note_cgroup_thaw(has_top_app);

	/*
	 * Cgroup state should be revisited here to cover empty leaf cgroups
	 * and cgroups which descendants are already in the desired state.
	 */
	spin_lock_irq(&css_set_lock);
	if (cgrp->nr_descendants == cgrp->freezer.nr_frozen_descendants)
		cgroup_update_frozen(cgrp);
	spin_unlock_irq(&css_set_lock);
}

/*
 * Adjust the task state (freeze or unfreeze) and revisit the state of
 * source and destination cgroups.
 */
void cgroup_freezer_migrate_task(struct task_struct *task,
				 struct cgroup *src, struct cgroup *dst)
{
	lockdep_assert_held(&css_set_lock);

	/*
	 * Kernel threads are not supposed to be frozen at all.
	 */
	if (task->flags & PF_KTHREAD)
		return;

	/*
	 * It's not necessary to do changes if both of the src and dst cgroups
	 * are not freezing and task is not frozen.
	 */
	if (!test_bit(CGRP_FREEZE, &src->flags) &&
	    !test_bit(CGRP_FREEZE, &dst->flags) &&
	    !task->frozen)
		return;

	/*
	 * Adjust counters of freezing and frozen tasks.
	 * Note, that if the task is frozen, but the destination cgroup is not
	 * frozen, we bump both counters to keep them balanced.
	 */
	if (task->frozen) {
		cgroup_inc_frozen_cnt(dst);
		cgroup_dec_frozen_cnt(src);
	}
	cgroup_update_frozen(dst);
	cgroup_update_frozen(src);

	/*
	 * Force the task to the desired state.
	 */
	cgroup_freeze_task(task, test_bit(CGRP_FREEZE, &dst->flags));
}

void cgroup_freeze(struct cgroup *cgrp, bool freeze)
{
	struct cgroup_subsys_state *css;
	struct cgroup *parent;
	struct cgroup *dsct;
	bool applied = false;
	u64 ts_nsec;
	bool old_e;

	lockdep_assert_held(&cgroup_mutex);

	/*
	 * Nothing changed? Just exit.
	 */
	if (cgrp->freezer.freeze == freeze)
		return;

	cgrp->freezer.freeze = freeze;
	ts_nsec = ktime_get_ns();

	/*
	 * Propagate changes downwards the cgroup tree.
	 */
	css_for_each_descendant_pre(css, &cgrp->self) {
		dsct = css->cgroup;

		if (cgroup_is_dead(dsct))
			continue;

		/*
		 * e_freeze is affected by parent's e_freeze and dst's freeze.
		 * If old e_freeze eq new e_freeze, no change, its children
		 * will not be affected. So do nothing and skip the subtree
		 */
		old_e = dsct->freezer.e_freeze;
		parent = cgroup_parent(dsct);
		dsct->freezer.e_freeze = (dsct->freezer.freeze ||
					  parent->freezer.e_freeze);
		if (dsct->freezer.e_freeze == old_e) {
			css = css_rightmost_descendant(css);
			continue;
		}

		/*
		 * Transition actual state unless a temporary kernel
		 * demand-thaw hold is keeping the cgroup unfrozen.
		 */
		if (!dsct->freezer.demand_thaw_cnt &&
		    test_bit(CGRP_FREEZE, &dsct->flags) !=
		    dsct->freezer.e_freeze) {
			cgroup_do_freeze(dsct, dsct->freezer.e_freeze, ts_nsec);
			applied = true;
		}
	}

	/*
	 * Even if the actual state hasn't changed, let's notify a user.
	 * The state can be enforced by an ancestor cgroup: the cgroup
	 * can already be in the desired state or it can be locked in the
	 * opposite state, so that the transition will never happen.
	 * In both cases it's better to notify a user, that there is
	 * nothing to wait for.
	 */
	if (!applied) {
		TRACE_CGROUP_PATH(notify_frozen, cgrp,
				  test_bit(CGRP_FROZEN, &cgrp->flags));
		cgroup_file_notify(&cgrp->events_file);
	}
}

struct cgroup *cgroup_freezer_demand_thaw_acquire(struct task_struct *tsk)
{
	struct cgroup *cgrp;

	if (!tsk)
		return NULL;

	cgroup_lock();
	spin_lock_irq(&css_set_lock);
	cgrp = task_dfl_cgroup(tsk);
	if (!cgrp || !cgroup_parent(cgrp) || cgroup_is_dead(cgrp) ||
	    !css_tryget(&cgrp->self))
		cgrp = NULL;
	spin_unlock_irq(&css_set_lock);

	if (cgrp && !cgrp->freezer.demand_thaw_cnt++ &&
	    test_bit(CGRP_FREEZE, &cgrp->flags))
		cgroup_do_freeze(cgrp, false, ktime_get_ns());
	cgroup_unlock();

	return cgrp;
}
EXPORT_SYMBOL_GPL(cgroup_freezer_demand_thaw_acquire);

static void cgroup_freezer_demand_thaw_put_locked(struct cgroup *cgrp)
{
	lockdep_assert_held(&cgroup_mutex);

	if (!WARN_ON_ONCE(!cgrp->freezer.demand_thaw_cnt)) {
		cgrp->freezer.demand_thaw_cnt--;
		if (!cgrp->freezer.demand_thaw_cnt &&
		    cgrp->freezer.e_freeze &&
		    !test_bit(CGRP_FREEZE, &cgrp->flags) &&
		    !cgroup_is_dead(cgrp))
			cgroup_do_freeze(cgrp, true, ktime_get_ns());
	}
}

void cgroup_freezer_demand_thaw_release(struct cgroup *cgrp)
{
	if (!cgrp)
		return;

	cgroup_lock();
	cgroup_freezer_demand_thaw_put_locked(cgrp);
	cgroup_unlock();

	css_put(&cgrp->self);
}
EXPORT_SYMBOL_GPL(cgroup_freezer_demand_thaw_release);

/*
 * Asynchronous demand-thaw kick for frozen ptrace tracers whose tracee just
 * entered EXIT_ZOMBIE. freezer_ptrace_lock is a leaf IRQ-safe spinlock that
 * protects ptrace_thaw_queued, ptrace_thaw_active, and ptrace_thaw_until;
 * neither cgroup_mutex nor css_put() is called under it. A single css
 * reference is held from css_tryget() across ptrace_thaw_work and
 * ptrace_thaw_release_work until teardown or final release.
 */
#define FREEZER_PTRACE_THAW_HOLD_MS	1500U

static DEFINE_SPINLOCK(freezer_ptrace_lock);

static void freezer_ptrace_thaw_release_work_fn(struct work_struct *work)
{
	struct cgroup *cgrp = container_of(to_delayed_work(work), struct cgroup,
					   freezer.ptrace_thaw_release_work);
	unsigned long flags, now, delay = 0;
	bool requeue_release = false;
	bool requeue_acquire = false;

	spin_lock_irqsave(&freezer_ptrace_lock, flags);
	now = jiffies;
	if (!cgroup_is_dead(cgrp) &&
	    time_before(now, cgrp->freezer.ptrace_thaw_until)) {
		delay = cgrp->freezer.ptrace_thaw_until - now;
		requeue_release = true;
	}
	spin_unlock_irqrestore(&freezer_ptrace_lock, flags);

	if (requeue_release) {
		queue_delayed_work(system_freezable_wq,
				   &cgrp->freezer.ptrace_thaw_release_work,
				   delay);
		return;
	}

	cgroup_lock();
	cgroup_freezer_demand_thaw_put_locked(cgrp);
	cgroup_unlock();

	spin_lock_irqsave(&freezer_ptrace_lock, flags);
	if (!cgroup_is_dead(cgrp) &&
	    time_before(jiffies, cgrp->freezer.ptrace_thaw_until)) {
		cgrp->freezer.ptrace_thaw_active = false;
		cgrp->freezer.ptrace_thaw_queued = true;
		requeue_acquire = true;
	} else {
		cgrp->freezer.ptrace_thaw_active = false;
	}
	spin_unlock_irqrestore(&freezer_ptrace_lock, flags);

	if (requeue_acquire) {
		queue_work(system_freezable_wq,
			   &cgrp->freezer.ptrace_thaw_work);
		return;
	}

	css_put(&cgrp->self);
}

static void freezer_ptrace_thaw_work_fn(struct work_struct *work)
{
	struct cgroup *cgrp = container_of(work, struct cgroup,
					   freezer.ptrace_thaw_work);
	unsigned long flags, now, delay;
	bool acquired = false;

	cgroup_lock();
	if (!cgroup_is_dead(cgrp) &&
	    (test_bit(CGRP_FREEZE, &cgrp->flags) || cgrp->freezer.e_freeze)) {
		if (!cgrp->freezer.demand_thaw_cnt++ &&
		    test_bit(CGRP_FREEZE, &cgrp->flags))
			cgroup_do_freeze(cgrp, false, ktime_get_ns());
		acquired = true;
	}
	cgroup_unlock();

	if (!acquired) {
		spin_lock_irqsave(&freezer_ptrace_lock, flags);
		cgrp->freezer.ptrace_thaw_queued = false;
		spin_unlock_irqrestore(&freezer_ptrace_lock, flags);
		css_put(&cgrp->self);
		return;
	}

	spin_lock_irqsave(&freezer_ptrace_lock, flags);
	now = jiffies;
	if (!cgroup_is_dead(cgrp) &&
	    time_after(cgrp->freezer.ptrace_thaw_until, now))
		delay = cgrp->freezer.ptrace_thaw_until - now;
	else
		delay = 0;
	cgrp->freezer.ptrace_thaw_queued = false;
	cgrp->freezer.ptrace_thaw_active = true;
	spin_unlock_irqrestore(&freezer_ptrace_lock, flags);

	queue_delayed_work(system_freezable_wq,
			   &cgrp->freezer.ptrace_thaw_release_work, delay);
}

void cgroup_freezer_init(struct cgroup *cgrp)
{
	INIT_LIST_HEAD(&cgrp->freezer.reclaim_node);
	INIT_WORK(&cgrp->freezer.ptrace_thaw_work,
		  freezer_ptrace_thaw_work_fn);
	INIT_DELAYED_WORK(&cgrp->freezer.ptrace_thaw_release_work,
			  freezer_ptrace_thaw_release_work_fn);
}

void cgroup_freezer_ptrace_thaw_cancel(struct cgroup *cgrp)
{
	unsigned long flags;
	bool drop_acquired = false;
	bool drop_queued = false;

	lockdep_assert_held(&cgroup_mutex);

	if (cancel_work(&cgrp->freezer.ptrace_thaw_work)) {
		spin_lock_irqsave(&freezer_ptrace_lock, flags);
		if (cgrp->freezer.ptrace_thaw_queued) {
			cgrp->freezer.ptrace_thaw_queued = false;
			drop_queued = true;
		}
		spin_unlock_irqrestore(&freezer_ptrace_lock, flags);
	}

	if (cancel_delayed_work(&cgrp->freezer.ptrace_thaw_release_work)) {
		spin_lock_irqsave(&freezer_ptrace_lock, flags);
		if (cgrp->freezer.ptrace_thaw_active) {
			cgrp->freezer.ptrace_thaw_active = false;
			drop_acquired = true;
		}
		spin_unlock_irqrestore(&freezer_ptrace_lock, flags);
	}

	if (drop_acquired) {
		cgroup_freezer_demand_thaw_put_locked(cgrp);
		css_put(&cgrp->self);
	}

	if (drop_queued)
		css_put(&cgrp->self);
}

void cgroup_freezer_destroy(struct cgroup *cgrp)
{
	cancel_work_sync(&cgrp->freezer.ptrace_thaw_work);
	cancel_delayed_work_sync(&cgrp->freezer.ptrace_thaw_release_work);
}

void cgroup_freezer_kick_ptrace_tracer(struct task_struct *tracer)
{
	struct cgroup *cgrp;
	unsigned long flags;
	bool queue_acquire = false;

	if (!tracer)
		return;

	rcu_read_lock();
	cgrp = task_dfl_cgroup(tracer);
	if (!cgrp || !cgroup_parent(cgrp) || cgroup_is_dead(cgrp) ||
	    (!test_bit(CGRP_FREEZE, &cgrp->flags) &&
	     !READ_ONCE(cgrp->freezer.e_freeze))) {
		rcu_read_unlock();
		return;
	}

	spin_lock_irqsave(&freezer_ptrace_lock, flags);
	if (cgrp->freezer.ptrace_thaw_queued ||
	    cgrp->freezer.ptrace_thaw_active) {
		cgrp->freezer.ptrace_thaw_until =
			jiffies + msecs_to_jiffies(FREEZER_PTRACE_THAW_HOLD_MS);
	} else if (!cgroup_is_dead(cgrp) && css_tryget(&cgrp->self)) {
		cgrp->freezer.ptrace_thaw_queued = true;
		cgrp->freezer.ptrace_thaw_until =
			jiffies + msecs_to_jiffies(FREEZER_PTRACE_THAW_HOLD_MS);
		queue_acquire = true;
	}
	spin_unlock_irqrestore(&freezer_ptrace_lock, flags);
	rcu_read_unlock();

	if (queue_acquire)
		queue_work(system_freezable_wq,
			   &cgrp->freezer.ptrace_thaw_work);
}
