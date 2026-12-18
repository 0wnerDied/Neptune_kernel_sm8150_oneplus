// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015-2019, The Linux Foundation. All rights reserved.
 */

#include <drm/panel-samsung-oneplus.h>
#include <linux/atomic.h>
#include <linux/cpu.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/oneplus/guacamole.h>
#include <linux/workqueue.h>

#include "governor_memlat.h"

#define MEMLAT_MIN_MISSES		32ULL
#define MEMLAT_MIN_MISSES_PER_MS	4ULL
#define MEMLAT_IDLE_MIN_MISSES_PER_MS	24ULL
#define MEMLAT_IDLE_RATIO_CEIL_MAX	800U
#define MEMLAT_POLL_INTERACTIVE_MS	16U
#define MEMLAT_POLL_NORMAL_MS		32U
#define MEMLAT_POLL_DOZE_MS		60U

static DEFINE_MUTEX(memlat_list_lock);
static LIST_HEAD(memlat_monitors);
static atomic_t memlat_panel_state = ATOMIC_INIT(MSM_DPU_PANEL_ON);

static bool memlat_is_quiescent(enum msm_dpu_panel_power_state state)
{
	return state != MSM_DPU_PANEL_ON && !guacamole_interaction_active();
}

static unsigned int memlat_poll_interval_ms(enum msm_dpu_panel_power_state state)
{
	if (guacamole_interaction_active())
		return MEMLAT_POLL_INTERACTIVE_MS;
	if (state == MSM_DPU_PANEL_ON)
		return MEMLAT_POLL_NORMAL_MS;
	return MEMLAT_POLL_DOZE_MS;
}

static void memlat_poll_work_fn(struct work_struct *work);
static DECLARE_DEFERRABLE_WORK(memlat_poll_work, memlat_poll_work_fn);

static void memlat_poll_work_fn(struct work_struct *work)
{
	enum msm_dpu_panel_power_state state = atomic_read(&memlat_panel_state);
	bool quiescent = memlat_is_quiescent(state);
	unsigned int interval_ms = memlat_poll_interval_ms(state);
	struct memlat_monitor *mon;
	bool has_active = false;

	scoped_guard(mutex, &memlat_list_lock) {
		list_for_each_entry(mon, &memlat_monitors, node) {
			if (mon->suspended || !mon->df)
				continue;
			has_active = true;
			scoped_guard(mutex, &mon->df->lock) {
				if (mon->df->stop_polling)
					continue;
				if (quiescent)
					mon->reset = true;
				else
					WRITE_ONCE(mon->df->profile->polling_ms, interval_ms);
				update_devfreq(mon->df);
			}
		}
	}

	if (has_active && !quiescent &&
	    !memlat_is_quiescent(atomic_read(&memlat_panel_state)))
		queue_delayed_work(system_freezable_power_efficient_wq,
				   &memlat_poll_work,
				   msecs_to_jiffies(interval_ms));
}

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
	bool quiescent = memlat_is_quiescent(atomic_read(&memlat_panel_state));
	u64 mhz = 0;
	int cpu;

	if (!df->stop_polling && !quiescent) {
		bool interactive = guacamole_interaction_active();
		u64 min_misses_per_ms = interactive ? MEMLAT_MIN_MISSES_PER_MS :
						      MEMLAT_IDLE_MIN_MISSES_PER_MS;
		unsigned int ratio_ceil = interactive ? mon->ratio_ceil :
					  min(mon->ratio_ceil,
					      MEMLAT_IDLE_RATIO_CEIL_MAX);

		guard(cpus_read_lock)();
		for_each_cpu_and(cpu, &mon->cpus, cpu_online_mask) {
			struct memlat_sample s = {};

			mon->sample(mon, cpu, &s);
			if (s.usec <= 0)
				continue;
			if (!mon->compute &&
			    (s.misses < MEMLAT_MIN_MISSES ||
			     s.misses * USEC_PER_MSEC <
			     (u64)s.usec * min_misses_per_ms ||
			     div64_u64(s.instructions, s.misses) > ratio_ceil))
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
	enum msm_dpu_panel_power_state state;
	unsigned int delay;
	bool empty;

	switch (event) {
	case DEVFREQ_GOV_START:
		state = atomic_read(&memlat_panel_state);
		devfreq_monitor_start(df);
		scoped_guard(mutex, &memlat_list_lock) {
			mon->df = df;
			mon->suspended = false;
			mon->reset = true;
			if (list_empty(&mon->node))
				list_add_tail(&mon->node, &memlat_monitors);
		}
		if (!memlat_is_quiescent(state))
			mod_delayed_work(system_freezable_power_efficient_wq,
					 &memlat_poll_work,
					 msecs_to_jiffies(memlat_poll_interval_ms(state)));
		break;
	case DEVFREQ_GOV_STOP:
		scoped_guard(mutex, &memlat_list_lock) {
			mon->suspended = true;
			list_del_init(&mon->node);
			empty = list_empty(&memlat_monitors);
		}
		devfreq_monitor_stop(df);
		if (empty)
			cancel_delayed_work_sync(&memlat_poll_work);
		break;
	case DEVFREQ_GOV_SUSPEND: {
		scoped_guard(mutex, &memlat_list_lock)
			mon->suspended = true;
		devfreq_monitor_suspend(df);
		guard(mutex)(&df->lock);
		mon->reset = true;
		return update_devfreq(df);
	}
	case DEVFREQ_GOV_RESUME:
		state = atomic_read(&memlat_panel_state);
		devfreq_monitor_resume(df);
		scoped_guard(mutex, &memlat_list_lock) {
			mon->suspended = false;
			mon->reset = true;
		}
		if (!memlat_is_quiescent(state))
			mod_delayed_work(system_freezable_power_efficient_wq,
					 &memlat_poll_work,
					 msecs_to_jiffies(memlat_poll_interval_ms(state)));
		break;
	case DEVFREQ_GOV_UPDATE_INTERVAL:
		delay = clamp(*(unsigned int *)data, MEMLAT_POLL_INTERACTIVE_MS, 500U);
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
	.flags = DEVFREQ_GOV_FLAG_IMMUTABLE | DEVFREQ_GOV_FLAG_IRQ_DRIVEN,
	.get_target_freq = memlat_get_freq,
	.event_handler = memlat_event,
};

static struct devfreq_governor compute_governor = {
	.name = COMPUTE_GOVERNOR,
	.attrs = DEVFREQ_GOV_ATTR_POLLING_INTERVAL,
	.flags = DEVFREQ_GOV_FLAG_IMMUTABLE | DEVFREQ_GOV_FLAG_IRQ_DRIVEN,
	.get_target_freq = memlat_get_freq,
	.event_handler = memlat_event,
};

#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
static int memlat_panel_cb(struct notifier_block *nb,
			   unsigned long event, void *data)
{
	atomic_set(&memlat_panel_state, event);
	mod_delayed_work(system_freezable_power_efficient_wq,
			 &memlat_poll_work, 0);
	return NOTIFY_OK;
}

static struct notifier_block memlat_panel_nb = {
	.notifier_call = memlat_panel_cb,
};
#endif

static int __init memlat_init(void)
{
	int ret;

#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
	atomic_set(&memlat_panel_state, samsung_oneplus_panel_get_power_state());
	samsung_oneplus_panel_register_notifier(&memlat_panel_nb);
#endif

	ret = devfreq_add_governor(&memlat_governor);
	if (ret)
		goto err_unreg_panel;

	ret = devfreq_add_governor(&compute_governor);
	if (ret) {
		devfreq_remove_governor(&memlat_governor);
		goto err_unreg_panel;
	}
	return 0;

err_unreg_panel:
#if IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)
	samsung_oneplus_panel_unregister_notifier(&memlat_panel_nb);
#endif
	return ret;
}
subsys_initcall(memlat_init);
