// SPDX-License-Identifier: GPL-2.0-only
/* OnePlus 7 deferred sampling timer for msm_irqbalance. */

#include <linux/cpu.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/oneplus/guacamole.h>
#include <linux/workqueue.h>

static DEFINE_MUTEX(timer_lock);
static ktime_t started;

static void notify_irqbalance(struct work_struct *work)
{
	struct device *cpu = get_cpu_device(0);

	if (cpu)
		sysfs_notify(&cpu->kobj, "rq-stats", "def_timer_ms");
}
static DECLARE_DEFERRABLE_WORK(def_timer, notify_irqbalance);

static ssize_t def_timer_ms_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	guard(mutex)(&timer_lock);
	return sysfs_emit(buf, "%lld\n", ktime_ms_delta(ktime_get(), started));
}

static ssize_t def_timer_ms_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	unsigned int ms;
	int ret;

	ret = kstrtouint(buf, 0, &ms);
	if (ret)
		return ret;

	/* The daemon may rearm early after a socket or IRQ policy event. */
	guard(mutex)(&timer_lock);
	cancel_delayed_work_sync(&def_timer);
	started = ktime_get();
	queue_delayed_work(system_freezable_wq, &def_timer, msecs_to_jiffies(ms));
	return count;
}
static DEVICE_ATTR_ADMIN_RW(def_timer_ms);

static struct attribute *rq_stats_attrs[] = {
	&dev_attr_def_timer_ms.attr,
	NULL,
};

static const struct attribute_group rq_stats_group = {
	.name = "rq-stats",
	.attrs = rq_stats_attrs,
};

static int __init guacamole_rq_stats_init(void)
{
	struct device *cpu;

	if (!oneplus_sm8150_machine())
		return 0;

	cpu = get_cpu_device(0);
	if (!cpu)
		return -ENODEV;

	return device_add_group(cpu, &rq_stats_group);
}
late_initcall(guacamole_rq_stats_init);
