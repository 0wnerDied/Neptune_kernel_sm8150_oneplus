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

#include <linux/cpufreq.h>
#include <linux/cpufreq_times.h>
#include <linux/jiffies.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/threads.h>

#define CPUFREQ_MIN_STATES 64

/* Only serializes rare cold-path reallocations of task->time_in_state. */
static DEFINE_SPINLOCK(cpufreq_times_realloc_lock);

struct task_time_in_state {
	struct rcu_head rcu;
	unsigned int max_state;
	u64 time[];
};

/**
 * struct cpu_freqs - per-cpu frequency information
 * @offset: start of these freqs' stats in task time_in_state array
 * @max_state: number of entries in freq_table
 * @last_index: index in freq_table of last frequency switched to
 * @sorted: true if freq_table is strictly ascending
 * @freq_table: list of available frequencies
 */
struct cpu_freqs {
	unsigned int offset;
	unsigned int max_state;
	unsigned int last_index;
	bool sorted;
	unsigned int freq_table[];
};

static struct cpu_freqs *all_freqs[NR_CPUS];

static unsigned int next_offset;

static inline struct task_time_in_state *to_task_tis(u64 *time)
{
	return (struct task_time_in_state *)
		((char *)time - offsetof(struct task_time_in_state, time));
}

static struct task_time_in_state *alloc_task_tis(unsigned int max_state,
						 gfp_t gfp)
{
	struct task_time_in_state *tis;

	tis = kzalloc(struct_size(tis, time, max_state), gfp);
	if (tis)
		tis->max_state = max_state;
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
	unsigned int max_state;

	max_state = max_t(unsigned int, READ_ONCE(next_offset),
			  CPUFREQ_MIN_STATES);
	/* We use one array to avoid multiple allocs per task */
	tis = alloc_task_tis(max_state, GFP_KERNEL);
	if (!tis)
		return;

	WRITE_ONCE(p->max_state, max_state);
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
	old_time = smp_load_acquire(&p->time_in_state);
	if (old_time) {
		old_tis = to_task_tis(old_time);
		if (state < old_tis->max_state) {
			spin_unlock_irqrestore(&cpufreq_times_realloc_lock,
					       flags);
			return old_time;
		}
	}

	max_state = max_t(unsigned int, READ_ONCE(next_offset),
			  max(state + 1, (unsigned int)CPUFREQ_MIN_STATES));
	new_tis = alloc_task_tis(max_state, GFP_ATOMIC);
	if (!new_tis) {
		spin_unlock_irqrestore(&cpufreq_times_realloc_lock, flags);
		return NULL;
	}

	if (old_tis)
		memcpy(new_tis->time, old_tis->time,
		       old_tis->max_state * sizeof(u64));

	WRITE_ONCE(p->max_state, max_state);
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
	unsigned int max_state = 0;
	u64 cputime;
	u64 *time;
	struct cpu_freqs *freqs;
	struct cpu_freqs *last_freqs = NULL;

	rcu_read_lock();
	time = smp_load_acquire(&p->time_in_state);
	if (time)
		max_state = to_task_tis(time)->max_state;

	for_each_possible_cpu(cpu) {
		freqs = smp_load_acquire(&all_freqs[cpu]);
		if (!freqs || freqs == last_freqs)
			continue;
		last_freqs = freqs;

		seq_printf(m, "cpu%u\n", cpu);
		for (i = 0; i < freqs->max_state; i++) {
			cputime = 0;
			if (time && freqs->offset + i < max_state)
				cputime = READ_ONCE(time[freqs->offset + i]);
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
	struct cpu_freqs *freqs = smp_load_acquire(&all_freqs[task_cpu(p)]);
	u64 *time;

	if (!freqs || is_idle_task(p) || (p->flags & PF_EXITING))
		return;

	state = freqs->offset + READ_ONCE(freqs->last_index);
	time = smp_load_acquire(&p->time_in_state);
	if (unlikely(!time || state >= to_task_tis(time)->max_state)) {
		time = cpufreq_task_times_realloc(p, state);
		if (!time)
			return;
	}

	WRITE_ONCE(time[state], READ_ONCE(time[state]) + cputime);
}

static int cpufreq_times_get_index(struct cpu_freqs *freqs, unsigned int freq)
{
	unsigned int last = READ_ONCE(freqs->last_index);
	unsigned int max_state = freqs->max_state;
	unsigned int lo, hi, mid;

	if (likely(last < max_state && freqs->freq_table[last] == freq))
		return last;

	if (likely(freqs->sorted)) {
		lo = 0;
		hi = max_state;
		while (lo < hi) {
			mid = lo + ((hi - lo) >> 1);
			if (freqs->freq_table[mid] == freq)
				return mid;
			if (freqs->freq_table[mid] < freq)
				lo = mid + 1;
			else
				hi = mid;
		}
		return -1;
	}

	for (lo = 0; lo < max_state; ++lo) {
		if (freqs->freq_table[lo] == freq)
			return lo;
	}
	return -1;
}

void cpufreq_times_create_policy(struct cpufreq_policy *policy)
{
	int cpu, index = 0;
	unsigned int i, count = 0;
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

	tmp = kzalloc(struct_size(freqs, freq_table, count), GFP_KERNEL);
	if (!tmp)
		return;

	freqs = tmp;
	freqs->max_state = count;

	cpufreq_for_each_valid_entry(pos, table)
		freqs->freq_table[index++] = pos->frequency;

	freqs->sorted = true;
	for (i = 1; i < count; i++) {
		if (freqs->freq_table[i] <= freqs->freq_table[i - 1]) {
			freqs->sorted = false;
			break;
		}
	}

	index = cpufreq_times_get_index(freqs, policy->cur);
	if (index >= 0)
		WRITE_ONCE(freqs->last_index, index);

	freqs->offset = next_offset;
	WRITE_ONCE(next_offset, freqs->offset + count);
	for_each_cpu(cpu, policy->related_cpus)
		smp_store_release(&all_freqs[cpu], freqs);
}

void cpufreq_times_record_transition(struct cpufreq_policy *policy,
	unsigned int new_freq)
{
	int index;
	struct cpu_freqs *freqs = smp_load_acquire(&all_freqs[policy->cpu]);

	if (!freqs)
		return;

	index = cpufreq_times_get_index(freqs, new_freq);
	if (index >= 0)
		WRITE_ONCE(freqs->last_index, index);
}
