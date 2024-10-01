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

#define MAX_EVENT_ID_MOD 128

static atomic_t num_event_id_mod = ATOMIC_INIT(0);
static DEFINE_HYP_SPINLOCK(event_id_mod_lock);
static struct {
	struct hyp_event_id	*start;
	struct hyp_event_id	*end;
} event_id_mod[MAX_EVENT_ID_MOD];

#ifdef CONFIG_PROTECTED_NVHE_FTRACE
int __pkvm_sync_ftrace(unsigned long host_funcs_pg)
{
	unsigned long *funcs_pg = (unsigned long *)kern_hyp_va(host_funcs_pg);
	u64 pfn = hyp_virt_to_pfn(funcs_pg);
	int ret;

	if (!is_protected_kvm_enabled())
		return -EOPNOTSUPP;

	ret = __pkvm_host_donate_hyp(pfn, 1);
	if (ret)
		return ret;

	funcs_pg = hyp_ftrace_sync(funcs_pg, NULL, NULL, NULL);

	WARN_ON(__pkvm_hyp_donate_host(pfn, 1));

	return funcs_pg ? -EINVAL : 0;
}

int __pkvm_disable_ftrace(void)
{
	if (!is_protected_kvm_enabled())
		return -EOPNOTSUPP;

	hyp_ftrace_disable(NULL, NULL);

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
	int i, nr_mod;

	/*
	 * Order access between num_event_id_mod and event_id_mod.
	 * Paired with register_hyp_event_ids()
	 */
	nr_mod = atomic_read_acquire(&num_event_id_mod);

	for (i = 0; i < nr_mod; i++) {
		if (__try_set_event(id, enable, event_id_mod[i].start,
				    event_id_mod[i].end))
			return true;
	}

	return false;
}

int register_hyp_event_ids(void *event_ids, size_t nr_events)
{
	int mod, ret = -ENOMEM;

	hyp_spin_lock(&event_id_mod_lock);

	mod = atomic_read(&num_event_id_mod);
	if (mod < MAX_EVENT_ID_MOD) {
		event_id_mod[mod].start = (struct hyp_event_id *)event_ids;
		event_id_mod[mod].end = (struct hyp_event_id *)event_ids + nr_events;
		/*
		 * Order access between num_event_id_mod and event_id_mod.
		 * Paired with try_set_mod_event()
		 */
		atomic_set_release(&num_event_id_mod, mod + 1);
		ret = 0;
	}

	hyp_spin_unlock(&event_id_mod_lock);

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
