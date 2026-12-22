// SPDX-License-Identifier: GPL-2.0
/*
 * Composite-buffer anonymous memory reclaim daemon (zswapd).
 *
 * Tracks composite available memory (free pages above reserve plus weighted
 * inactive/active file page cache) and wakes asynchronously on memory
 * pressure without accruing PSI_MEM_SOME stalls. Drains bounded chunks from
 * oldest-frozen cgroups first, then falls back gently to anon-only MGLRU
 * reclaim while skipping top-app and RT tasks.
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
#define ZSWAPD_MAX_SWAPIN_RATE		4096UL	/* pages/s */
#define ZSWAPD_SWAPIN_SAMPLE_MIN_MS	50U
#define ZSWAPD_SWAPIN_WINDOW_MS		250U
#define ZSWAPD_SWAPIN_BURST_PAGES	512UL

static unsigned long zswapd_min_avail_mb = 700;
static unsigned long zswapd_target_avail_mb = 800;
static unsigned long zswapd_high_avail_mb = 900;
static unsigned long zswapd_free_low_gap_mb = 64;
static unsigned long zswapd_free_high_gap_mb = 128;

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
	unsigned long high_mb;
	unsigned long free_high_mb;
};

static unsigned long zswapd_usable_free_pages(void)
{
	unsigned long free_pages = global_zone_page_state(NR_FREE_PAGES);
	unsigned long cma_pages = global_zone_page_state(NR_FREE_CMA_PAGES);

	return free_pages > cma_pages ? free_pages - cma_pages : 0;
}

static unsigned long zswapd_free_gap_pages(void)
{
	unsigned long usable_free = zswapd_usable_free_pages();

	return usable_free > totalreserve_pages ?
	       usable_free - totalreserve_pages : 0;
}

static unsigned long zswapd_free_gap_mb(void)
{
	return zswapd_free_gap_pages() >> (20 - PAGE_SHIFT);
}

static unsigned long zswapd_avail_pages(void)
{
	unsigned long inactive_file = global_node_page_state(NR_INACTIVE_FILE);
	unsigned long active_file = global_node_page_state(NR_ACTIVE_FILE);
	unsigned long mapped_file = global_node_page_state(NR_FILE_MAPPED);
	unsigned long total_file = inactive_file + active_file;
	unsigned long unmapped_file;
	unsigned long avail;

	unmapped_file = total_file > mapped_file ? total_file - mapped_file : 0;
	avail = zswapd_free_gap_pages();
	avail += (unmapped_file * 9) / 10 + min(inactive_file, mapped_file) / 4;

	return avail;
}

static unsigned long zswapd_avail_mb(void)
{
	return zswapd_avail_pages() >> (20 - PAGE_SHIFT);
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

	if (ctx->refault->aborted || kthread_should_stop() || freezing(current))
		return true;

	if (!zswapd_swap_headroom_ok() || !guacamole_vbswap_reclaim_ok())
		return true;

	if (zswapd_avail_mb() >= ctx->high_mb &&
	    zswapd_free_gap_mb() >= ctx->free_high_mb)
		return true;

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

	if (!((zswapd_free_gap_mb() < READ_ONCE(zswapd_free_low_gap_mb) &&
	       cgroup_freezer_reclaim_ready()) ||
	      zswapd_avail_mb() < READ_ONCE(zswapd_min_avail_mb)))
		return;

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
		unsigned long free_low_mb, free_high_mb, free_gap_mb;
		unsigned long round_reclaimed = 0;
		unsigned int next_delay_ms;

		wait_event_freezable(zswapd_wait,
				     kthread_should_stop() ||
				     atomic_read(&zswapd_wake_pending));
		if (kthread_should_stop())
			break;

		min_mb = READ_ONCE(zswapd_min_avail_mb);
		target_mb = max(READ_ONCE(zswapd_target_avail_mb), min_mb);
		high_mb = max(READ_ONCE(zswapd_high_avail_mb), target_mb);
		free_low_mb = READ_ONCE(zswapd_free_low_gap_mb);
		free_high_mb = max(READ_ONCE(zswapd_free_high_gap_mb),
				   free_low_mb);

		if (!zswapd_swap_headroom_ok() ||
		    !guacamole_vbswap_reclaim_ok()) {
			next_delay_ms = backoff_ms;
			backoff_ms = min(backoff_ms * 2, ZSWAPD_MAX_BACKOFF_MS);
			goto sleep_again;
		}

		avail_mb = zswapd_avail_mb();
		free_gap_mb = zswapd_free_gap_mb();
		if (avail_mb >= high_mb &&
		    (free_gap_mb >= free_high_mb ||
		     !cgroup_freezer_reclaim_ready())) {
			backoff_ms = ZSWAPD_MIN_BACKOFF_MS;
			next_delay_ms = ZSWAPD_MIN_BACKOFF_MS;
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
		       (free_gap_mb < free_high_mb || avail_mb < high_mb) &&
		       round_reclaimed < ZSWAPD_MAX_ROUND_PAGES &&
		       zswapd_swap_headroom_ok() &&
		       guacamole_vbswap_reclaim_ok() &&
		       !kthread_should_stop() && !freezing(current)) {
			struct zswapd_abort_ctx abort_ctx = {
				.refault = &refault,
				.high_mb = high_mb,
				.free_high_mb = free_high_mb,
			};
			unsigned long avail_need, free_need, need_pages;
			unsigned long chunk, reclaimed;

			if (zswapd_swapin_high(&refault))
				break;

			avail_need = avail_mb < high_mb ?
				(high_mb - avail_mb) << (20 - PAGE_SHIFT) : 0;
			free_need = free_gap_mb < free_high_mb ?
				(free_high_mb - free_gap_mb) << (20 - PAGE_SHIFT) : 0;
			need_pages = max(avail_need, free_need);
			chunk = min_t(unsigned long, need_pages,
				      ZSWAPD_FREEZER_CHUNK_PAGES);
			chunk = min_t(unsigned long, chunk,
				      ZSWAPD_MAX_ROUND_PAGES - round_reclaimed);

			reclaimed = cgroup_freezer_reclaim_chunk(chunk,
								 zswapd_should_abort,
								 &abort_ctx);
			if (!reclaimed)
				break;

			round_reclaimed += reclaimed;
			atomic_long_add(reclaimed, &zswapd_reclaimed_pages);
			avail_mb = zswapd_avail_mb();
			free_gap_mb = zswapd_free_gap_mb();
			cond_resched();
		}

		/* Phase 2: gentle MGLRU anon-only fallback when still below target. */
		avail_mb = zswapd_avail_mb();
		if (!refault.aborted && avail_mb < target_mb &&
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
		} else if (!round_reclaimed &&
			   (zswapd_avail_mb() < target_mb ||
			    (zswapd_free_gap_mb() < free_low_mb &&
			     cgroup_freezer_reclaim_ready()))) {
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
		zswapd_min_avail_mb = 550;
		zswapd_target_avail_mb = 650;
		zswapd_high_avail_mb = 750;
		zswapd_free_low_gap_mb = 48;
		zswapd_free_high_gap_mb = 96;
	} else if (ram_mb < 9500) {
		zswapd_min_avail_mb = 700;
		zswapd_target_avail_mb = 800;
		zswapd_high_avail_mb = 900;
		zswapd_free_low_gap_mb = 64;
		zswapd_free_high_gap_mb = 128;
	} else {
		zswapd_min_avail_mb = 900;
		zswapd_target_avail_mb = 1050;
		zswapd_high_avail_mb = 1200;
		zswapd_free_low_gap_mb = 96;
		zswapd_free_high_gap_mb = 192;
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
