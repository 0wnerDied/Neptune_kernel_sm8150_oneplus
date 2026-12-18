// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2013-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/devfreq-governor.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <soc/qcom/bwmon.h>

#define MIN_MBPS	500
#define PEAK_TOLERANCE	60

struct bw_policy {
	struct qcom_bwmon_profile *hw;
	u32 zones[10];
	struct qcom_bwmon_config cfg;
	u32 decay_rate;
	u32 up_thres;
	u32 hyst_trigger_count;
	u32 io_percent;
	u32 bw_step;
	u32 use_ab;
	u32 up_scale;
	u32 down_thres;
	u32 guard_band_mbps;
	u32 idle_mbps;
	u32 hist_memory;
	u32 hyst_length;

	u32 history;
	u32 history_left;
	u32 peak;
	u32 peaks;
	u32 window;
	u32 hold;
	u32 high;
	u32 previous;
	u32 average;
	unsigned long last_jiffies;
};

static u32 bw_predict(struct bw_policy *p, u32 measured, u32 limit)
{
	u32 vote = measured;
	unsigned int i;

	if (!p->history_left || measured > p->history) {
		p->history = measured;
		p->history_left = p->hist_memory;
	} else if (measured >= p->history * PEAK_TOLERANCE / 100) {
		p->history_left = p->hist_memory;
	} else {
		p->history_left--;
	}

	/* Limit the rising-edge boost to the next configured bandwidth zone. */
	if (measured > p->high && measured > p->previous) {
		for (i = 0; i < ARRAY_SIZE(p->zones) && p->zones[i]; i++) {
			if (p->zones[i] >= measured * 100 / p->io_percent) {
				limit = p->zones[i];
				break;
			}
		}

		vote += (measured - p->previous) * p->up_scale / 100;
		if (measured < p->history)
			vote = min(vote, p->history);
		vote = min(vote, max(measured, limit * p->io_percent / 100));
	}

	if (measured > MIN_MBPS && measured > p->peak) {
		p->peak = measured;
		p->peaks = 0;
		p->window = p->hyst_length;
	}
	if (measured > MIN_MBPS && measured >= p->peak * PEAK_TOLERANCE / 100) {
		if (++p->peaks >= p->hyst_trigger_count || p->hold)
			p->hold = p->hyst_length;
	}
	if (p->window)
		p->window--;
	if (p->hold)
		p->hold--;
	if (!p->window && !p->hold)
		p->peak = 0;
	if (p->hold && measured > p->idle_mbps)
		vote = max(vote, p->peak);

	p->previous = vote;
	p->high = max(vote, MIN_MBPS) * (100 + p->up_thres) / 100;
	vote += p->guard_band_mbps;
	if (vote < p->average)
		vote = (vote * p->decay_rate + p->average * (100 - p->decay_rate)) / 100;
	p->average = vote;
	return vote * 100 / p->io_percent;
}

static void bw_decay_idle(struct bw_policy *p, unsigned int polling_ms)
{
	unsigned long now = jiffies;
	unsigned int elapsed_ms, step_ms, steps;

	if (!p->last_jiffies) {
		p->last_jiffies = now;
		return;
	}

	step_ms = max(polling_ms, 10U);
	elapsed_ms = jiffies_to_msecs(now - p->last_jiffies);
	p->last_jiffies = now;

	if (elapsed_ms < 2 * step_ms)
		return;

	steps = min_t(unsigned int, elapsed_ms / step_ms - 1, 8U);
	while (steps--) {
		if (p->history_left)
			p->history_left--;
		if (p->window)
			p->window--;
		if (p->hold)
			p->hold--;
		if (!p->window && !p->hold)
			p->peak = 0;
		p->average = p->average * (100 - p->decay_rate) / 100;
	}
}

static int bw_get_target(struct devfreq *df, unsigned long *freq)
{
	struct bw_policy *p = df->data;
	u32 measured, low;
	int ret;

	if (df->stop_polling) {
		*freq = df->previous_freq;
		return 0;
	}

	ret = p->hw->read_peak(df->dev.parent, &measured);
	if (ret == -EAGAIN) {
		*freq = p->average * 100 / p->io_percent;
	} else if (ret) {
		return ret;
	} else {
		u32 eff;

		bw_decay_idle(p, READ_ONCE(df->profile->polling_ms));
		*freq = bw_predict(p, measured, df->scaling_max_freq);
		if (measured < MIN_MBPS && *freq <= df->scaling_min_freq) {
			p->average = 0;
			low = 0;
		} else {
			eff = max(measured, p->average);
			low = max(1U, eff * p->down_thres / 100);
		}
		p->hw->arm(df->dev.parent, &p->cfg, p->high, low);
	}
	p->hw->average_mbps = p->use_ab ? roundup(p->average, p->bw_step) : 0;
	return 0;
}

static int bw_event(struct devfreq *df, unsigned int event, void *data)
{
	struct bw_policy *p = df->data;
	unsigned int delay;

	switch (event) {
	case DEVFREQ_GOV_START:
		p->last_jiffies = jiffies;
		devfreq_monitor_start(df);
		break;
	case DEVFREQ_GOV_STOP:
		devfreq_monitor_stop(df);
		break;
	case DEVFREQ_GOV_SUSPEND:
		devfreq_monitor_suspend(df);
		scoped_guard(mutex, &df->lock)
			p->hw->arm(df->dev.parent, NULL, 0, 0);
		break;
	case DEVFREQ_GOV_RESUME:
		scoped_guard(mutex, &df->lock) {
			p->last_jiffies = jiffies;
			p->hw->arm(df->dev.parent, &p->cfg, max(p->high, MIN_MBPS), 0);
		}
		devfreq_monitor_resume(df);
		break;
	case DEVFREQ_GOV_UPDATE_INTERVAL:
		delay = clamp(*(unsigned int *)data, 10U, 500U);
		if (delay < READ_ONCE(p->cfg.sample_ms))
			return -EINVAL;
		devfreq_update_interval(df, &delay);
		break;
	}
	return 0;
}

struct bw_attribute {
	struct device_attribute attr;
	unsigned int offset;
	u32 min;
	u32 max;
};

static ssize_t bw_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct bw_attribute *a = container_of(attr, struct bw_attribute, attr);
	struct bw_policy *p = to_devfreq(dev)->data;
	u32 *value = (void *)p + a->offset;

	return sysfs_emit(buf, "%u\n", READ_ONCE(*value));
}

static ssize_t bw_store(struct device *dev, struct device_attribute *attr,
			const char *buf, size_t count)
{
	struct bw_attribute *a = container_of(attr, struct bw_attribute, attr);
	struct devfreq *df = to_devfreq(dev);
	struct bw_policy *p = df->data;
	u32 *value = (void *)p + a->offset;
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	if (value == &p->cfg.throttle_adj) {
		if (!p->hw->has_throttle)
			return -EPERM;
		if (val > a->max)
			return -EINVAL;
	}
	val = clamp(val, a->min, a->max);

	guard(mutex)(&df->lock);
	if (value == &p->cfg.sample_ms && val > df->profile->polling_ms)
		return -EINVAL;
	WRITE_ONCE(*value, val);
	return count;
}

#define BW_FIELD(_field, _member, _min, _max) \
	static struct bw_attribute bw_##_field = { \
		.attr = __ATTR(_field, 0644, bw_show, bw_store), \
		.offset = offsetof(struct bw_policy, _member), \
		.min = (_min), .max = (_max), \
	}

#define BW_ATTR(_field, _min, _max) BW_FIELD(_field, _field, _min, _max)

BW_FIELD(sample_ms, cfg.sample_ms, 1U, 50U);
BW_FIELD(down_count, cfg.down_count, 0U, 90U);
BW_FIELD(throttle_adj, cfg.throttle_adj, 0U, 31U);
BW_ATTR(decay_rate, 0U, 100U);
BW_ATTR(up_thres, 1U, 100U);
BW_ATTR(hyst_trigger_count, 0U, 90U);
BW_ATTR(bw_step, 50U, 1000U);
BW_ATTR(use_ab, 0U, 1U);
BW_ATTR(io_percent, 1U, 100U);
BW_ATTR(up_scale, 0U, 500U);
BW_ATTR(down_thres, 0U, 90U);
BW_ATTR(hist_memory, 0U, 90U);
BW_ATTR(hyst_length, 0U, 90U);
BW_ATTR(guard_band_mbps, 0U, 2000U);
BW_ATTR(idle_mbps, 0U, 2000U);

static ssize_t mbps_zones_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct devfreq *df = to_devfreq(dev);
	struct bw_policy *p = df->data;
	unsigned int i, len = 0;

	guard(mutex)(&df->lock);
	for (i = 0; i < ARRAY_SIZE(p->zones) && p->zones[i]; i++)
		len += sysfs_emit_at(buf, len, "%s%u", i ? " " : "", p->zones[i]);
	return len + sysfs_emit_at(buf, len, "\n");
}

static ssize_t mbps_zones_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct devfreq *df = to_devfreq(dev);
	struct bw_policy *p = df->data;
	u32 zones[ARRAY_SIZE(p->zones)] = {};
	unsigned int i = 0;
	char *token, *cursor;

	char *copy __free(kfree) = kstrndup(buf, count, GFP_KERNEL);

	if (!copy)
		return -ENOMEM;
	cursor = strim(copy);
	while ((token = strsep(&cursor, " \t"))) {
		if (!*token)
			continue;
		if (i == ARRAY_SIZE(zones) || kstrtou32(token, 10, &zones[i]) ||
		    (i && zones[i] <= zones[i - 1]) || zones[i] > U16_MAX)
			return -EINVAL;
		i++;
	}
	if (!i || (!zones[0] && i > 1))
		return -EINVAL;

	guard(mutex)(&df->lock);
	memcpy(p->zones, zones, sizeof(zones));
	return count;
}
static DEVICE_ATTR_RW(mbps_zones);

static struct attribute *bw_attrs[] = {
	&bw_sample_ms.attr.attr,
	&bw_down_count.attr.attr,
	&bw_throttle_adj.attr.attr,
	&bw_decay_rate.attr.attr,
	&bw_up_thres.attr.attr,
	&bw_hyst_trigger_count.attr.attr,
	&bw_bw_step.attr.attr,
	&bw_use_ab.attr.attr,
	&bw_io_percent.attr.attr,
	&bw_up_scale.attr.attr,
	&bw_down_thres.attr.attr,
	&bw_hist_memory.attr.attr,
	&bw_hyst_length.attr.attr,
	&bw_guard_band_mbps.attr.attr,
	&bw_idle_mbps.attr.attr,
	&dev_attr_mbps_zones.attr,
	NULL
};

static const struct attribute_group bw_group = {
	.name = "bw_hwmon",
	.attrs = bw_attrs,
};
__ATTRIBUTE_GROUPS(bw);

static struct devfreq_governor bw_governor = {
	.name = "bw_hwmon",
	.attrs = DEVFREQ_GOV_ATTR_POLLING_INTERVAL,
	.flags = DEVFREQ_GOV_FLAG_IMMUTABLE,
	.get_target_freq = bw_get_target,
	.event_handler = bw_event,
};

struct devfreq *devm_qcom_bwmon_add(struct device *dev, struct qcom_bwmon_profile *hw,
				    u32 io_percent)
{
	struct bw_policy *p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);

	if (!p)
		return ERR_PTR(-ENOMEM);
	p->hw = hw;
	p->cfg.sample_ms = 4;
	p->cfg.down_count = 3;
	p->decay_rate = 90;
	p->up_thres = 10;
	p->hyst_trigger_count = 3;
	p->io_percent = io_percent;
	p->bw_step = 190;
	p->use_ab = 1;
	p->idle_mbps = 400;
	hw->profile.polling_ms = 40;
	hw->profile.dev_groups = bw_groups;
	return devm_devfreq_add_device(dev, &hw->profile, bw_governor.name, p);
}
EXPORT_SYMBOL_GPL(devm_qcom_bwmon_add);

static int __init bw_init(void)
{
	return devfreq_add_governor(&bw_governor);
}
subsys_initcall(bw_init);
