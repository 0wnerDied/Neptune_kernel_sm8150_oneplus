// SPDX-License-Identifier: GPL-2.0
/*
 * Background anonymous memory reclaim daemon (zswapd).
 *
 * Tracks available memory via si_mem_available() and wakes asynchronously on
 * real memory pressure without accruing PSI_MEM_SOME stalls. Drains bounded
 * chunks from oldest-frozen cgroups first, then falls back gently to anon-only
 * MGLRU reclaim while skipping top-app and RT tasks.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/atomic.h>
#include <linux/cpumask.h>
#include <linux/freezer.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/kstrtox.h>
#include <linux/kthread.h>
#include <linux/mm.h>
#include <linux/mmzone.h>
#include <linux/oneplus/guacamole.h>
#include <linux/sched.h>
#include <linux/swap.h>
#include <linux/sysfs.h>
#include <linux/vmstat.h>
#include <linux/wait.h>
#include <linux/zswapd.h>

#define ZSWAPD_FREEZER_CHUNK_PAGES	8192UL	/* 32 MiB */
#define ZSWAPD_MAX_ROUND_PAGES		25600UL	/* 100 MiB */
#define ZSWAPD_MIN_BACKOFF_MS		20U
#define ZSWAPD_MAX_BACKOFF_MS		1000U
#define ZSWAPD_REFAULT_BACKOFF_MS	500U
#define ZSWAPD_INTERACT_BACKOFF_MS	100U
#define ZSWAPD_MAX_SWAPIN_RATE		4096UL	/* pages/s */
#define ZSWAPD_SWAPIN_SAMPLE_MIN_MS	50U
#define ZSWAPD_SWAPIN_WINDOW_MS		250U
#define ZSWAPD_SWAPIN_BURST_PAGES	512UL

static unsigned long zswapd_min_avail_mb = 750;
static unsigned long zswapd_target_avail_mb = 850;
static unsigned long zswapd_high_avail_mb = 950;

static atomic_long_t zswapd_reclaimed_pages = ATOMIC_LONG_INIT(0);
static atomic_long_t zswapd_wakeups = ATOMIC_LONG_INIT(0);
static atomic_long_t zswapd_next_wake_jiffies = ATOMIC_LONG_INIT(0);
static atomic_t zswapd_wake_pending = ATOMIC_INIT(0);

static DECLARE_WAIT_QUEUE_HEAD(zswapd_wait);
static struct task_struct *zswapd_tsk __read_mostly;

struct zswapd_refault_state {
	unsigned long last_pswpin;
	unsigned long last_jiffies;
	bool aborted;
};

struct zswapd_abort_ctx {
	struct zswapd_refault_state *refault;
	unsigned long min_mb;
	unsigned long high_mb;
	bool interact_paused;
};

static unsigned long zswapd_avail_mb(void)
{
	long avail = si_mem_available();

	return avail > 0 ? (unsigned long)avail >> (20 - PAGE_SHIFT) : 0;
}

static bool zswapd_swap_headroom_ok(void)
{
	long total_swap = READ_ONCE(total_swap_pages);

	if (total_swap <= 0)
		return false;

	return get_nr_swap_pages() > total_swap / 16;
}

static unsigned long zswapd_read_pswpin(void)
{
#ifdef CONFIG_VM_EVENT_COUNTERS
	unsigned long sum = 0;
	int cpu;

	for_each_online_cpu(cpu)
		sum += READ_ONCE(per_cpu(vm_event_states.event[PSWPIN], cpu));
	return sum;
#else
	return 0;
#endif
}

static bool zswapd_swapin_high(struct zswapd_refault_state *rs)
{
	unsigned long now;
	unsigned long cur;
	unsigned long delta;
	unsigned int dt_ms;

	if (rs->aborted)
		return true;

	now = jiffies;
	cur = zswapd_read_pswpin();
	delta = cur - rs->last_pswpin;
	dt_ms = jiffies_to_msecs(now - rs->last_jiffies);

	if (dt_ms < ZSWAPD_SWAPIN_SAMPLE_MIN_MS &&
	    delta < ZSWAPD_SWAPIN_BURST_PAGES)
		return false;

	if (!dt_ms)
		dt_ms = 1;

	if ((u64)delta * MSEC_PER_SEC >
	    (u64)ZSWAPD_MAX_SWAPIN_RATE * dt_ms) {
		rs->last_pswpin = cur;
		rs->last_jiffies = now;
		rs->aborted = true;
		return true;
	}

	if (dt_ms >= ZSWAPD_SWAPIN_WINDOW_MS) {
		rs->last_pswpin = cur;
		rs->last_jiffies = now;
	}

	return false;
}

static bool zswapd_should_abort(void *priv)
{
	struct zswapd_abort_ctx *ctx = priv;
	unsigned long avail_mb;

	if (ctx->refault->aborted || kthread_should_stop() || freezing(current))
		return true;

	if (!zswapd_swap_headroom_ok() || !guacamole_vbswap_reclaim_ok())
		return true;

	avail_mb = zswapd_avail_mb();
	if (avail_mb >= ctx->high_mb)
		return true;

	if (guacamole_interaction_active() && avail_mb >= ctx->min_mb / 2) {
		ctx->interact_paused = true;
		return true;
	}

	return zswapd_swapin_high(ctx->refault);
}

bool current_is_zswapd(void)
{
	struct task_struct *tsk = READ_ONCE(zswapd_tsk);

	return tsk && current == tsk;
}

void wake_all_zswapd(void)
{
	struct task_struct *tsk = READ_ONCE(zswapd_tsk);
	unsigned long now, next;

	if (!tsk || current == tsk || (current->flags & PF_MEMALLOC))
		return;

	/* Pairs with atomic_set_release() when zswapd returns to sleep. */
	if (atomic_read_acquire(&zswapd_wake_pending))
		return;

	now = jiffies;
	next = (unsigned long)atomic_long_read(&zswapd_next_wake_jiffies);
	if (time_before(now, next))
		return;

	if (!zswapd_swap_headroom_ok())
		return;

	{
		unsigned long min_mb = READ_ONCE(zswapd_min_avail_mb);
		unsigned long avail_mb = zswapd_avail_mb();

		if (avail_mb >= min_mb)
			return;
		if (guacamole_interaction_active() && avail_mb >= min_mb / 2)
			return;
	}

	if (atomic_cmpxchg(&zswapd_wake_pending, 0, 1) == 0) {
		atomic_long_inc(&zswapd_wakeups);
		wake_up_interruptible(&zswapd_wait);
	}
}

static int zswapd_fn(void *unused)
{
	struct zswapd_refault_state refault = {
		.last_pswpin = zswapd_read_pswpin(),
		.last_jiffies = jiffies,
	};
	unsigned int backoff_ms = ZSWAPD_MIN_BACKOFF_MS;

	set_freezable();

	while (!kthread_should_stop()) {
		unsigned long min_mb, target_mb, high_mb, avail_mb;
		unsigned long round_reclaimed = 0;
		unsigned int next_delay_ms;
		bool interact_paused = false;

		wait_event_freezable(zswapd_wait,
				     kthread_should_stop() ||
				     atomic_read(&zswapd_wake_pending));
		if (kthread_should_stop())
			break;

		min_mb = READ_ONCE(zswapd_min_avail_mb);
		target_mb = max(READ_ONCE(zswapd_target_avail_mb), min_mb);
		high_mb = max(READ_ONCE(zswapd_high_avail_mb), target_mb);

		if (!zswapd_swap_headroom_ok() ||
		    !guacamole_vbswap_reclaim_ok()) {
			next_delay_ms = backoff_ms;
			backoff_ms = min(backoff_ms * 2, ZSWAPD_MAX_BACKOFF_MS);
			goto sleep_again;
		}

		avail_mb = zswapd_avail_mb();
		if (avail_mb >= high_mb) {
			backoff_ms = ZSWAPD_MIN_BACKOFF_MS;
			next_delay_ms = ZSWAPD_MIN_BACKOFF_MS;
			goto sleep_again;
		}

		if (guacamole_interaction_active() && avail_mb >= min_mb / 2) {
			backoff_ms = ZSWAPD_MIN_BACKOFF_MS;
			next_delay_ms = ZSWAPD_INTERACT_BACKOFF_MS;
			goto sleep_again;
		}

		refault.aborted = false;
		if (time_after(jiffies,
			       refault.last_jiffies +
			       msecs_to_jiffies(2 * MSEC_PER_SEC))) {
			refault.last_pswpin = zswapd_read_pswpin();
			refault.last_jiffies = jiffies;
		} else if (zswapd_swapin_high(&refault)) {
			backoff_ms = ZSWAPD_MIN_BACKOFF_MS;
			next_delay_ms = ZSWAPD_REFAULT_BACKOFF_MS;
			goto sleep_again;
		}

		/* Phase 1: pressure-gated chunks from oldest-frozen cgroups. */
		while (!refault.aborted &&
		       avail_mb < high_mb &&
		       round_reclaimed < ZSWAPD_MAX_ROUND_PAGES &&
		       zswapd_swap_headroom_ok() &&
		       guacamole_vbswap_reclaim_ok() &&
		       !kthread_should_stop() && !freezing(current)) {
			struct zswapd_abort_ctx abort_ctx = {
				.refault = &refault,
				.min_mb = min_mb,
				.high_mb = high_mb,
			};
			unsigned long need_pages, chunk, reclaimed;

			if (guacamole_interaction_active() &&
			    avail_mb >= min_mb / 2) {
				interact_paused = true;
				break;
			}

			if (zswapd_swapin_high(&refault))
				break;

			need_pages = (high_mb - avail_mb) << (20 - PAGE_SHIFT);
			chunk = min_t(unsigned long, need_pages,
				      ZSWAPD_FREEZER_CHUNK_PAGES);
			chunk = min_t(unsigned long, chunk,
				      ZSWAPD_MAX_ROUND_PAGES - round_reclaimed);

			reclaimed = cgroup_freezer_reclaim_chunk(chunk,
								 zswapd_should_abort,
								 &abort_ctx);
			if (abort_ctx.interact_paused)
				interact_paused = true;
			if (!reclaimed || interact_paused)
				break;

			round_reclaimed += reclaimed;
			atomic_long_add(reclaimed, &zswapd_reclaimed_pages);
			avail_mb = zswapd_avail_mb();
			cond_resched();
		}

		/* Phase 2: gentle MGLRU anon-only fallback when still below target. */
		avail_mb = zswapd_avail_mb();
		if (!interact_paused && guacamole_interaction_active() &&
		    avail_mb >= min_mb / 2)
			interact_paused = true;
		if (!refault.aborted && !interact_paused &&
		    avail_mb < target_mb &&
		    round_reclaimed < ZSWAPD_MAX_ROUND_PAGES &&
		    zswapd_swap_headroom_ok() &&
		    guacamole_vbswap_reclaim_ok() &&
		    !kthread_should_stop() && !freezing(current) &&
		    !zswapd_swapin_high(&refault)) {
			unsigned long need_pages, chunk, reclaimed;

			need_pages = (target_mb - avail_mb) << (20 - PAGE_SHIFT);
			chunk = min_t(unsigned long, need_pages,
				      ZSWAPD_FREEZER_CHUNK_PAGES);
			chunk = min_t(unsigned long, chunk,
				      ZSWAPD_MAX_ROUND_PAGES - round_reclaimed);

			reclaimed = zswapd_reclaim_anon(chunk);
			if (reclaimed) {
				round_reclaimed += reclaimed;
				atomic_long_add(reclaimed,
						&zswapd_reclaimed_pages);
			}
		}

		if (refault.aborted) {
			backoff_ms = ZSWAPD_MIN_BACKOFF_MS;
			next_delay_ms = ZSWAPD_REFAULT_BACKOFF_MS;
		} else if (interact_paused) {
			backoff_ms = ZSWAPD_MIN_BACKOFF_MS;
			next_delay_ms = ZSWAPD_INTERACT_BACKOFF_MS;
		} else if (!round_reclaimed &&
			   zswapd_avail_mb() < target_mb) {
			next_delay_ms = backoff_ms;
			backoff_ms = min(backoff_ms * 2, ZSWAPD_MAX_BACKOFF_MS);
		} else {
			backoff_ms = ZSWAPD_MIN_BACKOFF_MS;
			next_delay_ms = ZSWAPD_MIN_BACKOFF_MS;
		}

sleep_again:
		atomic_long_set(&zswapd_next_wake_jiffies,
				jiffies + msecs_to_jiffies(next_delay_ms));
		/* Pairs with atomic_read_acquire() in wake_all_zswapd(). */
		atomic_set_release(&zswapd_wake_pending, 0);
	}

	return 0;
}

#ifdef CONFIG_SYSFS
static ssize_t min_avail_mb_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%lu\n", READ_ONCE(zswapd_min_avail_mb));
}

static ssize_t min_avail_mb_store(struct kobject *kobj,
				  struct kobj_attribute *attr,
				  const char *buf, size_t count)
{
	unsigned long val, max_mb;
	int err;

	err = kstrtoul(buf, 10, &val);
	if (err)
		return err;

	max_mb = totalram_pages() >> (20 - PAGE_SHIFT);
	if (val > max_mb)
		return -EINVAL;

	WRITE_ONCE(zswapd_min_avail_mb, val);
	return count;
}

static ssize_t target_avail_mb_show(struct kobject *kobj,
				    struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%lu\n", READ_ONCE(zswapd_target_avail_mb));
}

static ssize_t target_avail_mb_store(struct kobject *kobj,
				     struct kobj_attribute *attr,
				     const char *buf, size_t count)
{
	unsigned long val, max_mb;
	int err;

	err = kstrtoul(buf, 10, &val);
	if (err)
		return err;

	max_mb = totalram_pages() >> (20 - PAGE_SHIFT);
	if (val > max_mb)
		return -EINVAL;

	WRITE_ONCE(zswapd_target_avail_mb, val);
	return count;
}

static ssize_t high_avail_mb_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%lu\n", READ_ONCE(zswapd_high_avail_mb));
}

static ssize_t high_avail_mb_store(struct kobject *kobj,
				   struct kobj_attribute *attr,
				   const char *buf, size_t count)
{
	unsigned long val, max_mb;
	int err;

	err = kstrtoul(buf, 10, &val);
	if (err)
		return err;

	max_mb = totalram_pages() >> (20 - PAGE_SHIFT);
	if (val > max_mb)
		return -EINVAL;

	WRITE_ONCE(zswapd_high_avail_mb, val);
	return count;
}

static ssize_t reclaimed_pages_show(struct kobject *kobj,
				    struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%ld\n",
			  atomic_long_read(&zswapd_reclaimed_pages));
}

static ssize_t wakeups_show(struct kobject *kobj,
			    struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%ld\n", atomic_long_read(&zswapd_wakeups));
}

static struct kobj_attribute min_avail_mb_attr = __ATTR_RW(min_avail_mb);
static struct kobj_attribute target_avail_mb_attr = __ATTR_RW(target_avail_mb);
static struct kobj_attribute high_avail_mb_attr = __ATTR_RW(high_avail_mb);
static struct kobj_attribute reclaimed_pages_attr = __ATTR_RO(reclaimed_pages);
static struct kobj_attribute wakeups_attr = __ATTR_RO(wakeups);

static struct attribute *zswapd_attrs[] = {
	&min_avail_mb_attr.attr,
	&target_avail_mb_attr.attr,
	&high_avail_mb_attr.attr,
	&reclaimed_pages_attr.attr,
	&wakeups_attr.attr,
	NULL,
};

static const struct attribute_group zswapd_attr_group = {
	.attrs = zswapd_attrs,
};

static void __init zswapd_sysfs_init(void)
{
	struct kobject *kobj;

	if (!mm_kobj)
		return;

	kobj = kobject_create_and_add("zswapd", mm_kobj);
	if (!kobj)
		return;

	if (sysfs_create_group(kobj, &zswapd_attr_group))
		kobject_put(kobj);
}
#else
static inline void zswapd_sysfs_init(void)
{
}
#endif /* CONFIG_SYSFS */

static int __init zswapd_init(void)
{
	unsigned long ram_mb = totalram_pages() >> (20 - PAGE_SHIFT);
	struct task_struct *tsk;

	if (ram_mb < 6500) {
		zswapd_min_avail_mb = 600;
		zswapd_target_avail_mb = 700;
		zswapd_high_avail_mb = 800;
	} else if (ram_mb < 9500) {
		zswapd_min_avail_mb = 750;
		zswapd_target_avail_mb = 850;
		zswapd_high_avail_mb = 950;
	} else {
		zswapd_min_avail_mb = 950;
		zswapd_target_avail_mb = 1100;
		zswapd_high_avail_mb = 1250;
	}

	zswapd_sysfs_init();

	tsk = kthread_create(zswapd_fn, NULL, "zswapd");
	if (IS_ERR(tsk)) {
		pr_err("failed to create zswapd kthread (%ld)\n", PTR_ERR(tsk));
		return PTR_ERR(tsk);
	}

	if (cpumask_empty(cpu_lp_mask) ||
	    kthread_affine_preferred(tsk, cpu_lp_mask))
		set_cpus_allowed_ptr(tsk, cpu_possible_mask);
	set_user_nice(tsk, 5);

	WRITE_ONCE(zswapd_tsk, tsk);
	wake_up_process(tsk);
	return 0;
}
late_initcall(zswapd_init);
