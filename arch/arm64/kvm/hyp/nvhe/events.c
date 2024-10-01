/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2022 Google LLC.
 * Author: Quentin Perret <qperret@google.com>
 */

#include <nvhe/mm.h>
#include <nvhe/mem_protect.h>
#include <nvhe/trace/trace.h>

#include <asm/kvm_hypevents.h>

#include <nvhe/trace/define_events.h>

#include <nvhe/spinlock.h>

/*
 * The hyp_printk event is not declared with HYP_EVENT in kvm_hypevents.h,
 * so we manually add the boilerplate here.
 */
HYP_EVENT(hyp_printk, 0, 0, 0, 0);

#define MAX_MOD_EVENTS 16 /* Max number of modules with events */

static atomic_t num_hyp_event_mods = ATOMIC_INIT(0);
static DEFINE_HYP_SPINLOCK(hyp_mod_events_lock);
static struct {
	struct {
		struct hyp_event_id	*start;
		struct hyp_event_id	*end;
	} event_ids;
	struct {
		unsigned long		*start;
		unsigned long		*end;
		void			*tramp;
	} funcs;
} hyp_mod_events[MAX_MOD_EVENTS];

#ifdef CONFIG_PROTECTED_NVHE_FTRACE
int __pkvm_sync_ftrace(unsigned long host_funcs_pg)
{
	unsigned long *funcs_pg = (unsigned long *)kern_hyp_va(host_funcs_pg);
	int mod, nr_mods = atomic_read(&num_hyp_event_mods);
	u64 pfn = hyp_virt_to_pfn(funcs_pg);
	void *func;
	int ret;

	if (!is_protected_kvm_enabled())
		return -EOPNOTSUPP;

	ret = __pkvm_host_donate_hyp(pfn, 1);
	if (ret)
		return ret;

	/* Repurpose this lock to serialize syncs */
	hyp_spin_lock(&hyp_mod_events_lock);

	/* Look into core */
	func = hyp_ftrace_find_host_func(*funcs_pg, NULL, NULL);
	if (func)
		funcs_pg = hyp_ftrace_sync(funcs_pg, func, NULL, NULL);

	/* Look into modules */
	for (mod = 0; mod < nr_mods; mod++) {
		unsigned long *start = hyp_mod_events[mod].funcs.start;
		unsigned long *end = hyp_mod_events[mod].funcs.end;
		void *tramp = hyp_mod_events[mod].funcs.tramp;

		if (!funcs_pg)
			break;

		func = hyp_ftrace_find_host_func(*funcs_pg, start, end);
		if (func)
			funcs_pg = hyp_ftrace_sync(funcs_pg, func, end, tramp);
	}

	hyp_spin_unlock(&hyp_mod_events_lock);

	WARN_ON(__pkvm_hyp_donate_host(pfn, 1));

	return funcs_pg ? -EINVAL : 0;
}

int __pkvm_disable_ftrace(void)
{
	int mod, nr_mods = atomic_read(&num_hyp_event_mods);

	if (!is_protected_kvm_enabled())
		return -EOPNOTSUPP;

	hyp_ftrace_disable(NULL, NULL);

	for (mod = 0; mod < nr_mods; mod++)
		hyp_ftrace_disable(hyp_mod_events[mod].funcs.start,
				   hyp_mod_events[mod].funcs.end);

	return 0;
}
#endif

static void hyp_set_key(atomic_t *key, int val)
{
	atomic_t *__key = hyp_fixmap_map(pkvm_private_va_range_pa(key));

	atomic_set(__key, val);
	hyp_fixmap_unmap();
}

static bool __try_set_event(unsigned short id, bool enable,
			    struct hyp_event_id *event_id,
			    struct hyp_event_id *end)
{
	for (; event_id < end; event_id++) {
		if (event_id->id == id) {
			hyp_set_key(&event_id->enabled, enable);
			return true;
		}
	}

	return false;
}

static bool try_set_event(unsigned short id, bool enable)
{
	struct hyp_event_id *event_id = &__hyp_event_ids_start[id];

	if (event_id < __hyp_event_ids_end) {
		hyp_set_key(&event_id->enabled, enable);
		return true;
	}

	return false;
}

static bool try_set_mod_event(unsigned short id, bool enable)
{
	int i, nr_mods;

	/*
	 * Order access between num_hyp_event_mods and hyp_mod_events.
	 * Paired with register_hyp_mod_events()
	 */
	nr_mods = atomic_read_acquire(&num_hyp_event_mods);

	for (i = 0; i < nr_mods; i++) {
		if (__try_set_event(id, enable,
				    hyp_mod_events[i].event_ids.start,
				    hyp_mod_events[i].event_ids.end))
			return true;
	}

	return false;
}

int register_hyp_mod_events(void *event_ids, size_t nr_events,
			    void *funcs, void *funcs_end,
			    void *tramp, unsigned long hyp_kern_offset)
{
	size_t nr_funcs = funcs_end - funcs;
	int mod, ret = -ENOMEM;

	if (!nr_events && !nr_funcs)
		return 0;

	hyp_spin_lock(&hyp_mod_events_lock);

	mod = atomic_read(&num_hyp_event_mods);
	if (mod < MAX_MOD_EVENTS) {
		hyp_ftrace_setup(funcs, funcs_end, hyp_kern_offset, tramp);

		hyp_mod_events[mod].event_ids.start =
			(struct hyp_event_id *)event_ids;
		hyp_mod_events[mod].event_ids.end =
			(struct hyp_event_id *)event_ids + nr_events;
		hyp_mod_events[mod].funcs.start = funcs;
		hyp_mod_events[mod].funcs.end = funcs_end;
		hyp_mod_events[mod].funcs.tramp = tramp;

		/*
		 * Order access between num_hyp_event_mods and hyp_mod_events.
		 * Paired with try_set_mod_event() and __pkvm_disable_ftrace().
		 */
		atomic_set_release(&num_hyp_event_mods, mod + 1);
		ret = 0;
	}

	hyp_spin_unlock(&hyp_mod_events_lock);

	return ret;
}

int __tracing_enable_event(unsigned short id, bool enable)
{
	if (try_set_event(id, enable))
		return 0;

	if (try_set_mod_event(id, enable))
		return 0;

	return -EINVAL;
}
