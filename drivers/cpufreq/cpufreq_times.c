/* drivers/cpufreq/cpufreq_times.c
 *
 * Copyright (C) 2018 Google, Inc.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#include <linux/bsearch.h>
#include <linux/cpufreq.h>
#include <linux/cpufreq_times.h>
#include <linux/jiffies.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/threads.h>
#include <linux/u64_stats_sync.h>

/* Only serializes rare cold-path reallocations of task->time_in_state. */
static DEFINE_SPINLOCK(cpufreq_times_realloc_lock);

struct task_time_in_state {
	struct rcu_head rcu;
	struct u64_stats_sync sync;
	unsigned int max_state;
	u64 time[] __counted_by(max_state);
};

/**
 * struct cpu_freqs - per-cpu frequency information
 * @offset: start of these freqs' stats in task time_in_state array
 * @max_state: number of entries in freq_table
 * @last_index: index in freq_table of last frequency switched to
 * @ascending: valid frequency entries are in increasing order
 * @freq_table: list of available frequencies
 */
struct cpu_freqs {
	unsigned int offset;
	unsigned int max_state;
	unsigned int last_index;
	bool ascending;
	unsigned int freq_table[];
};

static struct cpu_freqs *all_freqs[NR_CPUS];

static unsigned int next_offset;

static inline struct task_time_in_state *to_task_tis(u64 *time)
{
	return container_of_const(time, struct task_time_in_state, time[0]);
}

static struct task_time_in_state *alloc_task_tis(unsigned int max_state,
						 gfp_t gfp)
{
	struct task_time_in_state *tis;

	tis = kzalloc_flex(*tis, time, max_state, gfp);
	if (tis) {
		tis->max_state = max_state;
		u64_stats_init(&tis->sync);
	}
	return tis;
}

void cpufreq_task_times_init(struct task_struct *p)
{
	p->time_in_state = NULL;
	p->max_state = 0;
}

void cpufreq_task_times_alloc(struct task_struct *p)
{
	struct task_time_in_state *tis;
	unsigned int max_state = READ_ONCE(next_offset);

	if (!max_state)
		return;

	/* Policies discovered after fork can extend the array on demand. */
	tis = alloc_task_tis(max_state, GFP_KERNEL);
	if (!tis)
		return;

	WRITE_ONCE(p->max_state, max_state);
	/* Synchronize lockless time_in_state and all_freqs publication */
	smp_store_release(&p->time_in_state, tis->time);
}

static noinline u64 *cpufreq_task_times_realloc(struct task_struct *p,
						unsigned int state)
{
	unsigned long flags;
	struct task_time_in_state *old_tis = NULL, *new_tis;
	unsigned int max_state;
	u64 *old_time;

	spin_lock_irqsave(&cpufreq_times_realloc_lock, flags);
	/* Synchronize lockless time_in_state and all_freqs publication */
	old_time = smp_load_acquire(&p->time_in_state);
	if (old_time) {
		old_tis = to_task_tis(old_time);
		if (state < old_tis->max_state) {
			spin_unlock_irqrestore(&cpufreq_times_realloc_lock,
					       flags);
			return old_time;
		}
	}

	max_state = max(READ_ONCE(next_offset), state + 1);
	new_tis = alloc_task_tis(max_state, GFP_ATOMIC);
	if (!new_tis) {
		spin_unlock_irqrestore(&cpufreq_times_realloc_lock, flags);
		return NULL;
	}

	if (old_tis)
		memcpy(new_tis->time, old_tis->time,
		       old_tis->max_state * sizeof(u64));

	WRITE_ONCE(p->max_state, max_state);
	/* Synchronize lockless time_in_state and all_freqs publication */
	smp_store_release(&p->time_in_state, new_tis->time);
	spin_unlock_irqrestore(&cpufreq_times_realloc_lock, flags);

	if (old_tis)
		kfree_rcu(old_tis, rcu);

	return new_tis->time;
}

void cpufreq_task_times_exit(struct task_struct *p)
{
	u64 *time = p->time_in_state;

	if (!time)
		return;

	p->time_in_state = NULL;
	p->max_state = 0;
	kfree(to_task_tis(time));
}

int proc_time_in_state_show(struct seq_file *m, struct pid_namespace *ns,
	struct pid *pid, struct task_struct *p)
{
	unsigned int cpu, i;
	struct task_time_in_state *tis;
	unsigned int start;
	u64 cputime;
	u64 *time;
	struct cpu_freqs *freqs;
	struct cpu_freqs *last_freqs = NULL;

	rcu_read_lock();
	/* Synchronize lockless time_in_state and all_freqs publication */
	time = smp_load_acquire(&p->time_in_state);
	tis = time ? to_task_tis(time) : NULL;

	for_each_possible_cpu(cpu) {
		/* Synchronize lockless time_in_state and all_freqs publication */
		freqs = smp_load_acquire(&all_freqs[cpu]);
		if (!freqs || freqs == last_freqs)
			continue;
		last_freqs = freqs;

		seq_printf(m, "cpu%u\n", cpu);
		for (i = 0; i < freqs->max_state; i++) {
			cputime = 0;
			if (tis && freqs->offset + i < tis->max_state) {
				do {
					start = u64_stats_fetch_begin(&tis->sync);
					cputime = READ_ONCE(time[freqs->offset + i]);
				} while (u64_stats_fetch_retry(&tis->sync, start));
			}
			seq_printf(m, "%u %lu\n", freqs->freq_table[i],
				   (unsigned long)nsec_to_clock_t(cputime));
		}
	}
	rcu_read_unlock();
	return 0;
}

void cpufreq_acct_update_power(struct task_struct *p, u64 cputime)
{
	unsigned int state;
	/* Synchronize lockless time_in_state and all_freqs publication */
	struct cpu_freqs *freqs = smp_load_acquire(&all_freqs[task_cpu(p)]);
	u64 *time;

	if (!freqs || is_idle_task(p) || (p->flags & PF_EXITING))
		return;

	state = freqs->offset + READ_ONCE(freqs->last_index);
	/* Synchronize lockless time_in_state and all_freqs publication */
	time = smp_load_acquire(&p->time_in_state);
	if (unlikely(!time || state >= to_task_tis(time)->max_state)) {
		time = cpufreq_task_times_realloc(p, state);
		if (!time)
			return;
	}

	/* CPU time accounting serializes writers for each task. */
	u64_stats_update_begin(&to_task_tis(time)->sync);
	WRITE_ONCE(time[state], READ_ONCE(time[state]) + cputime);
	u64_stats_update_end(&to_task_tis(time)->sync);
}

static int compare_freq(const void *key, const void *item)
{
	unsigned int freq = *(const unsigned int *)key;
	unsigned int entry = *(const unsigned int *)item;

	return (freq > entry) - (freq < entry);
}

static int cpufreq_times_get_index(struct cpu_freqs *freqs, unsigned int freq)
{
	unsigned int index;
	unsigned int *table = freqs->freq_table;
	unsigned int *match;

	if (freqs->ascending) {
		match = __inline_bsearch(&freq, table, freqs->max_state,
					 sizeof(*table), compare_freq);
		return match ? match - table : -1;
	}

	for (index = 0; index < freqs->max_state; index++)
		if (table[index] == freq)
			return index;
	return -1;
}

void cpufreq_times_create_policy(struct cpufreq_policy *policy)
{
	int cpu, index = 0;
	unsigned int count = 0;
	struct cpufreq_frequency_table *pos, *table;
	struct cpu_freqs *freqs;
	void *tmp;

	if (READ_ONCE(all_freqs[policy->cpu]))
		return;

	table = policy->freq_table;
	if (!table)
		return;

	cpufreq_for_each_valid_entry(pos, table)
		count++;
	if (!count)
		return;

	tmp = kzalloc(struct_size(freqs, freq_table, count), GFP_KERNEL);
	if (!tmp)
		return;

	freqs = tmp;
	freqs->max_state = count;
	freqs->ascending = policy->freq_table_sorted == CPUFREQ_TABLE_SORTED_ASCENDING;

	cpufreq_for_each_valid_entry(pos, table)
		freqs->freq_table[index++] = pos->frequency;

	index = cpufreq_times_get_index(freqs, policy->cur);
	if (index >= 0)
		WRITE_ONCE(freqs->last_index, index);

	freqs->offset = next_offset;
	WRITE_ONCE(next_offset, freqs->offset + count);
	for_each_cpu(cpu, policy->related_cpus)
		/* Synchronize lockless time_in_state and all_freqs publication */
		smp_store_release(&all_freqs[cpu], freqs);
}

void cpufreq_times_record_transition(struct cpufreq_policy *policy,
	unsigned int new_freq)
{
	int index;
	/* Synchronize lockless time_in_state and all_freqs publication */
	struct cpu_freqs *freqs = smp_load_acquire(&all_freqs[policy->cpu]);

	if (!freqs)
		return;

	index = cpufreq_times_get_index(freqs, new_freq);
	if (index >= 0)
		WRITE_ONCE(freqs->last_index, index);
}
