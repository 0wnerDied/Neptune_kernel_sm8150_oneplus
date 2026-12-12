// SPDX-License-Identifier: GPL-2.0-only
/*
 * Android per-UID CPU frequency accounting derived from cpufreq_times.c.
 * Copyright (C) 2018 Google, Inc.
 */
#include <linux/cpufreq.h>
#include <linux/cred.h>
#include <linux/hashtable.h>
#include <linux/jiffies.h>
#include <linux/percpu.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/user_namespace.h>

struct uid_freq_policy {
	struct list_head node;
	unsigned int first_cpu;
	unsigned int offset;
	unsigned int count;
	unsigned int index;
	unsigned int frequencies[];
};

struct uid_freq_entry {
	struct hlist_node node;
	uid_t uid;
	unsigned int count;
	u64 time[];
};

struct uid_freq_view {
	unsigned int count;
	bool initialized;
};

static DEFINE_RAW_SPINLOCK(uid_freq_lock);
static LIST_HEAD(uid_freq_policies);
static DEFINE_PER_CPU(struct uid_freq_policy *, uid_freq_cpu_policy);
static DEFINE_HASHTABLE(uid_freq_entries, 10);
static unsigned int uid_freq_count;

static unsigned int uid_freq_index(const struct uid_freq_policy *policy,
				   unsigned int frequency)
{
	unsigned int i;

	for (i = 0; i < policy->count; i++)
		if (policy->frequencies[i] == frequency)
			break;

	return i;
}

void cpufreq_uid_times_create_policy(struct cpufreq_policy *policy)
{
	const unsigned int first_cpu = cpumask_first(policy->related_cpus);
	struct cpufreq_frequency_table *pos;
	struct uid_freq_policy *record, *other;
	unsigned int count, cpu, i = 0;
	unsigned long flags;

	/* Synchronize lockless per-CPU uid_freq_cpu_policy publication */
	record = smp_load_acquire(&per_cpu(uid_freq_cpu_policy, first_cpu));
	if (record) {
		cpufreq_uid_times_transition(policy, policy->cur);
		return;
	}

	count = cpufreq_table_count_valid_entries(policy);
	if (!count)
		return;

	record = kzalloc_flex(*record, frequencies, count);
	if (!record)
		return;

	record->first_cpu = first_cpu;
	record->count = count;
	cpufreq_for_each_valid_entry(pos, policy->freq_table)
		record->frequencies[i++] = pos->frequency;
	record->index = uid_freq_index(record, policy->cur);

	raw_spin_lock_irqsave(&uid_freq_lock, flags);
	record->offset = uid_freq_count;
	WRITE_ONCE(uid_freq_count, uid_freq_count + count);

	/*
	 * Keep the policy and its column order after its last CPU goes offline.
	 * Insert by first CPU so the order also covers later policy discovery.
	 */
	list_for_each_entry(other, &uid_freq_policies, node)
		if (other->first_cpu > first_cpu)
			break;
	list_add_tail(&record->node, &other->node);

	for_each_cpu(cpu, policy->related_cpus)
		/* Synchronize lockless per-CPU uid_freq_cpu_policy publication */
		smp_store_release(&per_cpu(uid_freq_cpu_policy, cpu), record);
	raw_spin_unlock_irqrestore(&uid_freq_lock, flags);
}

void cpufreq_uid_times_transition(struct cpufreq_policy *policy,
				  unsigned int frequency)
{
	struct uid_freq_policy *record;
	unsigned int index;

	/* Synchronize lockless per-CPU uid_freq_cpu_policy publication */
	record = smp_load_acquire(&per_cpu(uid_freq_cpu_policy, policy->cpu));
	if (!record)
		return;

	index = uid_freq_index(record, frequency);
	WRITE_ONCE(record->index, index);
}

static struct uid_freq_entry *uid_freq_get_entry(uid_t uid, unsigned int state)
{
	struct uid_freq_entry *entry, *resized;
	unsigned int count = uid_freq_count;
	unsigned int previous;

	hash_for_each_possible(uid_freq_entries, entry, node, uid) {
		if (entry->uid != uid)
			continue;
		if (state < entry->count)
			return entry;

		previous = entry->count;
		resized = kzalloc_flex(*resized, time, count, GFP_ATOMIC);
		if (!resized)
			return NULL;
		memcpy(resized->time, entry->time, array_size(previous, sizeof(u64)));
		hash_del(&entry->node);
		kfree(entry);
		goto insert;
	}

	resized = kzalloc_flex(*resized, time, count, GFP_ATOMIC);
	if (!resized)
		return NULL;

insert:
	resized->uid = uid;
	resized->count = count;
	hash_add(uid_freq_entries, &resized->node, uid);
	return resized;
}

void cpufreq_account_uid_time(struct task_struct *task, u64 delta)
{
	struct uid_freq_policy *policy;
	struct uid_freq_entry *entry;
	unsigned long flags;
	unsigned int index;
	uid_t uid;

	if (!delta || (task->flags & (PF_IDLE | PF_EXITING)))
		return;

	/* Synchronize lockless per-CPU uid_freq_cpu_policy publication */
	policy = smp_load_acquire(&per_cpu(uid_freq_cpu_policy, task_cpu(task)));
	if (!policy)
		return;

	index = READ_ONCE(policy->index);
	if (index >= policy->count)
		return;

	uid = from_kuid_munged(&init_user_ns, task_uid(task));
	index += policy->offset;
	raw_spin_lock_irqsave(&uid_freq_lock, flags);
	entry = uid_freq_get_entry(uid, index);
	if (entry)
		entry->time[index] += delta;
	raw_spin_unlock_irqrestore(&uid_freq_lock, flags);
}

void cpufreq_remove_uid_times(uid_t start, uid_t end)
{
	struct uid_freq_entry *entry;
	struct hlist_node *tmp;
	unsigned long flags;
	unsigned int bucket = 0, limit = HASH_SIZE(uid_freq_entries);

	/* A single UID can only occur in the bucket used by hash_add(). */
	if (start == end) {
		bucket = hash_min(start, HASH_BITS(uid_freq_entries));
		limit = bucket + 1;
	}

	for (; bucket < limit; bucket++) {
		raw_spin_lock_irqsave(&uid_freq_lock, flags);
		hlist_for_each_entry_safe(entry, tmp, &uid_freq_entries[bucket], node) {
			if (entry->uid >= start && entry->uid <= end) {
				hash_del(&entry->node);
				kfree(entry);
			}
		}
		raw_spin_unlock_irqrestore(&uid_freq_lock, flags);
	}
}

static void *uid_freq_seq_start(struct seq_file *seq, loff_t *pos)
{
	struct uid_freq_view *view = seq->private;

	if (current_user_ns() != &init_user_ns)
		return ERR_PTR(-EACCES);

	if (!view->initialized) {
		view->count = READ_ONCE(uid_freq_count);
		view->initialized = true;
	}

	if (*pos >= HASH_SIZE(uid_freq_entries))
		return NULL;

	return &uid_freq_entries[*pos];
}

static void *uid_freq_seq_next(struct seq_file *seq, void *entry, loff_t *pos)
{
	++*pos;
	return uid_freq_seq_start(seq, pos);
}

static void uid_freq_seq_stop(struct seq_file *seq, void *entry)
{
}

static int uid_freq_seq_show(struct seq_file *seq, void *bucket)
{
	const struct uid_freq_view *view = seq->private;
	struct uid_freq_policy *policy;
	struct uid_freq_entry *entry;
	unsigned long flags;
	unsigned int i, state;

	raw_spin_lock_irqsave(&uid_freq_lock, flags);
	if (bucket == uid_freq_entries) {
		seq_puts(seq, "uid:");
		list_for_each_entry(policy, &uid_freq_policies, node)
			if (policy->offset < view->count)
				for (i = 0; i < policy->count; i++)
					seq_put_decimal_ull(seq, " ", policy->frequencies[i]);
		seq_putc(seq, '\n');
	}

	hlist_for_each_entry(entry, (struct hlist_head *)bucket, node) {
		seq_put_decimal_ull(seq, "", entry->uid);
		seq_putc(seq, ':');
		list_for_each_entry(policy, &uid_freq_policies, node) {
			if (policy->offset >= view->count)
				continue;
			for (i = 0; i < policy->count; i++) {
				state = policy->offset + i;
				seq_put_decimal_ull(seq, " ", state < entry->count ?
						    nsec_to_clock_t(entry->time[state]) : 0);
			}
		}
		seq_putc(seq, '\n');
	}
	raw_spin_unlock_irqrestore(&uid_freq_lock, flags);
	return 0;
}

static const struct seq_operations uid_freq_seq_ops = {
	.start = uid_freq_seq_start,
	.next = uid_freq_seq_next,
	.stop = uid_freq_seq_stop,
	.show = uid_freq_seq_show,
};

static int __init uid_freq_init(void)
{
	return proc_create_seq_private("uid_time_in_state", 0444, NULL,
				       &uid_freq_seq_ops, sizeof(struct uid_freq_view),
				       NULL) ? 0 : -ENOMEM;
}
early_initcall(uid_freq_init);
