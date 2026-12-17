/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _GOVERNOR_MEMLAT_H
#define _GOVERNOR_MEMLAT_H

#include <linux/cpumask.h>
#include <linux/devfreq-governor.h>
#include <linux/list.h>

#define MEMLAT_GOVERNOR	"mem_latency"
#define COMPUTE_GOVERNOR	"compute"

struct memlat_sample {
	u64 instructions;
	u64 misses;
	u64 cycles;
	s64 usec;
};

struct memlat_entry {
	u32 cpu_khz;
	u32 target;
};

struct memlat_monitor {
	struct devfreq *df;
	struct list_head node;
	cpumask_t cpus;
	void (*sample)(struct memlat_monitor *mon, int cpu,
		       struct memlat_sample *sample);
	struct memlat_entry *map;
	unsigned int count;
	unsigned int ratio_ceil;
	bool compute;
	bool idle;
	bool reset;
	bool suspended;
};

extern const struct attribute_group *memlat_groups[];
extern const struct attribute_group *compute_groups[];

#endif
