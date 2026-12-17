// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015-2019, The Linux Foundation. All rights reserved.
 */

#include <linux/cpu.h>
#include <linux/module.h>

#include "governor_memlat.h"

#define MEMLAT_MIN_MISSES		32ULL
#define MEMLAT_MIN_MISSES_PER_MS	4ULL

static unsigned long memlat_target(struct memlat_monitor *mon, u64 mhz)
{
	u64 khz = mhz * 1000;
	unsigned int i;

	if (!khz)
		return 0;

	for (i = 0; i < mon->count; i++) {
		if (khz <= mon->map[i].cpu_khz)
			return mon->map[i].target;
	}
	return mon->map[mon->count - 1].target;
}

static int memlat_get_freq(struct devfreq *df, unsigned long *freq)
{
	struct memlat_monitor *mon = df->data;
	u64 mhz = 0;
	int cpu;

	if (!df->stop_polling) {
		guard(cpus_read_lock)();
		for_each_cpu_and(cpu, &mon->cpus, cpu_online_mask) {
			struct memlat_sample s = {};

			mon->sample(mon, cpu, &s);
			if (s.usec <= 0)
				continue;
			if (!mon->compute &&
			    (s.misses < MEMLAT_MIN_MISSES ||
			     s.misses * USEC_PER_MSEC <
			     (u64)s.usec * MEMLAT_MIN_MISSES_PER_MS ||
			     div64_u64(s.instructions, s.misses) > mon->ratio_ceil))
				continue;
			mhz = max(mhz, div64_u64(s.cycles, s.usec));
		}
		mon->reset = false;
	}
	*freq = memlat_target(mon, mhz);
	mon->idle = !*freq;
	return 0;
}

static int memlat_event(struct devfreq *df, unsigned int event, void *data)
{
	struct memlat_monitor *mon = df->data;
	unsigned int delay;

	switch (event) {
	case DEVFREQ_GOV_START:
		devfreq_monitor_start(df);
		break;
	case DEVFREQ_GOV_STOP:
		devfreq_monitor_stop(df);
		break;
	case DEVFREQ_GOV_SUSPEND: {
		devfreq_monitor_suspend(df);
		guard(mutex)(&df->lock);
		mon->reset = true;
		return update_devfreq(df);
	}
	case DEVFREQ_GOV_RESUME:
		devfreq_monitor_resume(df);
		break;
	case DEVFREQ_GOV_UPDATE_INTERVAL:
		delay = clamp(*(unsigned int *)data, 10U, 500U);
		devfreq_update_interval(df, &delay);
		break;
	}

	return 0;
}

static ssize_t ratio_ceil_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct devfreq *df = to_devfreq(dev);
	struct memlat_monitor *mon = df->data;

	guard(mutex)(&df->lock);
	return sysfs_emit(buf, "%u\n", mon->ratio_ceil);
}

static ssize_t ratio_ceil_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct devfreq *df = to_devfreq(dev);
	struct memlat_monitor *mon = df->data;
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 10, &val);
	if (ret)
		return ret;

	guard(mutex)(&df->lock);
	mon->ratio_ceil = clamp(val, 1U, 20000U);
	return count;
}
static DEVICE_ATTR_RW(ratio_ceil);

static ssize_t freq_map_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct devfreq *df = to_devfreq(dev);
	struct memlat_monitor *mon = df->data;
	unsigned int i;
	ssize_t len;

	len = sysfs_emit(buf, "CPU (kHz)\tTarget (%s)\n",
			 df->profile->is_bandwidth ? "MiB/s" : "Hz");
	for (i = 0; i < mon->count; i++)
		len += sysfs_emit_at(buf, len, "%u\t%u\n", mon->map[i].cpu_khz,
				     mon->map[i].target);

	return len;
}
static DEVICE_ATTR_RO(freq_map);

static struct attribute *memlat_attrs[] = {
	&dev_attr_ratio_ceil.attr,
	&dev_attr_freq_map.attr,
	NULL,
};

static const struct attribute_group memlat_group = {
	.name = MEMLAT_GOVERNOR,
	.attrs = memlat_attrs,
};

const struct attribute_group *memlat_groups[] = {
	&memlat_group,
	NULL,
};

static struct attribute *compute_attrs[] = {
	&dev_attr_freq_map.attr,
	NULL,
};

static const struct attribute_group compute_group = {
	.name = COMPUTE_GOVERNOR,
	.attrs = compute_attrs,
};

const struct attribute_group *compute_groups[] = {
	&compute_group,
	NULL,
};

static struct devfreq_governor memlat_governor = {
	.name = MEMLAT_GOVERNOR,
	.attrs = DEVFREQ_GOV_ATTR_POLLING_INTERVAL,
	.flags = DEVFREQ_GOV_FLAG_IMMUTABLE,
	.get_target_freq = memlat_get_freq,
	.event_handler = memlat_event,
};

static struct devfreq_governor compute_governor = {
	.name = COMPUTE_GOVERNOR,
	.attrs = DEVFREQ_GOV_ATTR_POLLING_INTERVAL,
	.flags = DEVFREQ_GOV_FLAG_IMMUTABLE,
	.get_target_freq = memlat_get_freq,
	.event_handler = memlat_event,
};

static int __init memlat_init(void)
{
	int ret;

	ret = devfreq_add_governor(&memlat_governor);
	if (ret)
		return ret;

	ret = devfreq_add_governor(&compute_governor);
	if (ret)
		devfreq_remove_governor(&memlat_governor);
	return ret;
}
subsys_initcall(memlat_init);
