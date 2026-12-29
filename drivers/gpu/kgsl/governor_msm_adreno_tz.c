// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2010-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */
#include <linux/devfreq.h>
#include <linux/devfreq-governor.h>
#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/oneplus/sm8150.h>
#include <linux/pm_qos.h>
#include <linux/spinlock.h>

#include <drm/panel-samsung-oneplus.h>
#include "msm_adreno_devfreq.h"

static DEFINE_SPINLOCK(sample_lock);
static DEFINE_SPINLOCK(suspend_lock);
/*
 * Sample across one full display frame (~11.1ms at 90Hz, ~16.7ms at 60Hz)
 * so intra-frame bursts do not alias to inflated utilization.
 */
#define FLOOR_90HZ_INTERACTIVE	5000
#define FLOOR_60HZ_INTERACTIVE	10000
#define FLOOR_90HZ		10000
#define FLOOR_60HZ		15000
/*
 * MIN_BUSY is 1 msec for the sample to be evaluated.
 */
#define MIN_BUSY		1000

/*
 * CEILING is 50msec, larger than any standard
 * frame length, but less than the idle timer.
 */
#define CEILING			50000

#define TAG "msm_adreno_tz: "

static u64 suspend_time;
static u64 suspend_start;
static unsigned long acc_total, acc_relative_busy;

/*
 * Returns GPU suspend time in millisecond.
 */
static u64 suspend_time_ms(void)
{
	u64 suspend_sampling_time;
	u64 time_diff = 0;

	if (suspend_start == 0)
		return 0;

	suspend_sampling_time = (u64)ktime_to_ms(ktime_get());
	time_diff = suspend_sampling_time - suspend_start;
	/* Update the suspend_start sample again */
	suspend_start = suspend_sampling_time;
	return time_diff;
}

static ssize_t gpu_load_show(struct device *dev,
		struct device_attribute *attr,
		char *buf)
{
	unsigned long sysfs_busy_perc = 0;
	/*
	 * Average out the samples taken since last read
	 * This will keep the average value in sync with
	 * the client sampling duration.
	 */
	spin_lock(&sample_lock);
	if (acc_total)
		sysfs_busy_perc = (acc_relative_busy * 100) / acc_total;

	/* Reset the parameters */
	acc_total = 0;
	acc_relative_busy = 0;
	spin_unlock(&sample_lock);
	return snprintf(buf, PAGE_SIZE, "%lu\n", sysfs_busy_perc);
}

/*
 * Returns the time in ms for which gpu was in suspend state
 * since last time the entry is read.
 */
static ssize_t suspend_time_show(struct device *dev,
	struct device_attribute *attr,
	char *buf)
{
	u64 time_diff = 0;

	spin_lock(&suspend_lock);
	time_diff = suspend_time_ms();
	/*
	 * Adding the previous suspend time also as the gpu
	 * can go and come out of suspend states in between
	 * reads also and we should have the total suspend
	 * since last read.
	 */
	time_diff += suspend_time;
	suspend_time = 0;
	spin_unlock(&suspend_lock);

	return snprintf(buf, PAGE_SIZE, "%llu\n", time_diff);
}

static ssize_t mod_percent_store(struct device *dev,
			struct device_attribute *attr,
			const char *buf, size_t count)
{
	int ret;
	unsigned int val;
	struct devfreq *devfreq = to_devfreq(dev);
	struct devfreq_msm_adreno_tz_data *priv = devfreq->data;

	ret = kstrtou32(buf, 0, &val);
	if (ret)
		return ret;

	priv->mod_percent = clamp_t(u32, val, 10, 1000);

	return count;
}

static ssize_t mod_percent_show(struct device *dev,
			struct device_attribute *attr, char *buf)
{
	struct devfreq *devfreq = to_devfreq(dev);
	struct devfreq_msm_adreno_tz_data *priv = devfreq->data;

	return scnprintf(buf, PAGE_SIZE, "%u\n", priv->mod_percent);
}

static DEVICE_ATTR_RO(gpu_load);

static DEVICE_ATTR_RO(suspend_time);
static DEVICE_ATTR_RW(mod_percent);

static const struct device_attribute *adreno_tz_attr_list[] = {
		&dev_attr_gpu_load,
		&dev_attr_suspend_time,
		&dev_attr_mod_percent,
		NULL
};

static void compute_work_load(struct devfreq_dev_status *stats,
			      struct devfreq *devfreq)
{
	u64 busy;

	spin_lock(&sample_lock);
	/*
	 * Keep collecting the stats till the client
	 * reads it. Average of all samples and reset
	 * is done when the entry is read
	 */
	acc_total += stats->total_time;
	busy = (u64)stats->busy_time * stats->current_frequency;
	do_div(busy, devfreq->profile->freq_table[0]);
	acc_relative_busy += busy;

	spin_unlock(&sample_lock);
}

static inline int devfreq_get_freq_level(struct devfreq *devfreq,
	unsigned long freq)
{
	int lev;

	for (lev = 0; lev < devfreq->profile->max_state; lev++)
		if (freq == devfreq->profile->freq_table[lev])
			return lev;

	return -EINVAL;
}

static int tz_get_target_freq(struct devfreq *devfreq, unsigned long *freq)
{
	int result = 0;
	struct devfreq_msm_adreno_tz_data *priv = devfreq->data;
	struct devfreq_dev_status *stats = &devfreq->last_status;
	const unsigned long *table = devfreq->profile->freq_table;
	int level, new_level, max_level;
	int context_count = 0;
	unsigned long cur_freq;
	bool high_refresh, interactive;
	int down_thres;
	u64 total_time, busy_time, raw_permil, floor_us;
	u32 eff, ewma, target, up, urgent;

	if (!priv)
		return 0;

	/* keeps stats.private_data == NULL */
	result = devfreq_update_stats(devfreq);
	if (result) {
		pr_err(TAG "get_status failed %d\n", result);
		return result;
	}

	cur_freq = stats->current_frequency;
	*freq = cur_freq;

	/* Compute gpu_load on raw unmodified busy_time for 90Hz accuracy */
	compute_work_load(stats, devfreq);

	priv->bin.total_time += stats->total_time;
	priv->bin.busy_time += min_t(u64, stats->busy_time, stats->total_time);

	if (stats->private_data)
		context_count = *((int *)stats->private_data);

	high_refresh = oneplus_panel_get_refresh_rate() >= 90;
	interactive = sm8150_interaction_active();
	if (interactive)
		floor_us = high_refresh ? FLOOR_90HZ_INTERACTIVE :
					  FLOOR_60HZ_INTERACTIVE;
	else
		floor_us = high_refresh ? FLOOR_90HZ : FLOOR_60HZ;

	/*
	 * Wait for one full display frame before evaluating utilization, and
	 * skip idle-floor samples only when already at the lowest OPP so high
	 * OPPs can still decay promptly under light UI updates.
	 */
	if (stats->total_time == 0 ||
	    priv->bin.total_time < floor_us ||
	    devfreq->profile->max_state <= 1)
		return 0;

	level = devfreq_get_freq_level(devfreq, cur_freq);
	if (level < 0) {
		pr_err(TAG "bad freq %ld\n", cur_freq);
		return level;
	}

	max_level = devfreq->profile->max_state - 1;
	if (level >= max_level &&
	    (u64)priv->bin.busy_time < MIN_BUSY &&
	    priv->bin.total_time < CEILING)
		return 0;

	total_time = priv->bin.total_time;
	busy_time = priv->bin.busy_time;
	priv->bin.total_time = 0;
	priv->bin.busy_time = 0;

	raw_permil = min_t(u64, div64_u64(busy_time * 1000ULL, total_time),
			   1000ULL);
	eff = min_t(u32, (u32)div_u64(raw_permil * priv->mod_percent, 100),
		    1000U);

	/* Fast-attack / slow-decay EWMA */
	ewma = priv->gov.ewma_util_permil;
	if (eff > ewma)
		ewma = (eff * 3 + ewma) >> 2;
	else
		ewma = (eff + ewma * 3) >> 2;
	priv->gov.ewma_util_permil = ewma;

	if (interactive && high_refresh) {
		target = 360;
		up = 440;
		urgent = 600;
		down_thres = 4;
	} else if (interactive) {
		target = 560;
		up = 660;
		urgent = 840;
		down_thres = 3;
	} else if (high_refresh) {
		target = 520;
		up = 640;
		urgent = 800;
		down_thres = 2;
	} else {
		target = 720;
		up = 820;
		urgent = 920;
		down_thres = 2;
	}

	new_level = level;

	if (!priv->disable_busy_time_burst && busy_time > CEILING) {
		new_level = 0;
		priv->gov.down_stay_cnt = 0;
	} else if (eff >= urgent) {
		if (interactive || ewma >= target) {
			u64 req_freq = div_u64((u64)cur_freq * max(eff, ewma),
					       target);
			int cap_level = level;

			while (cap_level > 0 && table[cap_level] < req_freq)
				cap_level--;
			new_level = min(max(level - 2, 0), cap_level);
		} else {
			new_level = max(level - 1, 0);
		}
		priv->gov.down_stay_cnt = 0;
	} else if ((eff >= up && (interactive || ewma >= target)) ||
		   (interactive && ewma >= up)) {
		u64 req_freq = div_u64((u64)cur_freq * max(eff, ewma), target);
		int cap_level = level;

		while (cap_level > 0 && table[cap_level] < req_freq)
			cap_level--;
		new_level = min(max(level - 1, 0), cap_level);
		priv->gov.down_stay_cnt = 0;
	} else if (eff < target && ewma < target) {
		int eff_down_thres = eff < 180 ? 1 : down_thres;

		if (++priv->gov.down_stay_cnt >= eff_down_thres) {
			int cand;
			int limit = min(level + 2, max_level);

			priv->gov.down_stay_cnt = 0;
			for (cand = limit; cand > level; cand--) {
				unsigned long cand_freq = table[cand];

				if (cand_freq &&
				    div_u64((u64)cur_freq * ewma, cand_freq) <=
				    target - 80) {
					new_level = cand;
					break;
				}
			}
		}
	} else {
		priv->gov.down_stay_cnt = 0;
	}

	if (priv->ctxt_aware_enable && context_count > 1 &&
	    busy_time >= priv->bin.ctxt_aware_busy_penalty) {
		int ca_level = clamp_t(int, priv->bin.ctxt_aware_target_pwrlevel,
				       0, max_level);

		if (new_level > ca_level) {
			new_level = ca_level;
			priv->gov.down_stay_cnt = 0;
		}
	}

	if (interactive && busy_time >= MIN_BUSY && max_level > 0)
		new_level = min(new_level, max_level - 1);

	new_level = clamp_t(int, new_level, 0, max_level);
	if (new_level != level && table[new_level])
		priv->gov.ewma_util_permil =
			min_t(u32, (u32)div_u64((u64)ewma * cur_freq,
						table[new_level]), 1000U);
	*freq = table[new_level];
	return 0;
}

static int __tz_init(struct devfreq *devfreq)
{
	struct msm_adreno_extended_profile *gpu_profile =
		container_of(devfreq->profile, struct msm_adreno_extended_profile,
			     profile);
	struct devfreq_msm_adreno_tz_data *priv = gpu_profile->private_data;

	if (!devfreq->profile->max_state)
		return -EINVAL;

	priv->bin.total_time = 0;
	priv->bin.busy_time = 0;
	priv->gov.ewma_util_permil = 0;
	priv->gov.down_stay_cnt = 0;
	devfreq->data = priv;
	return 0;
}

static int tz_start(struct devfreq *devfreq)
{
	int i, ret;

	ret = __tz_init(devfreq);
	if (ret)
		return ret;

	for (i = 0; adreno_tz_attr_list[i]; i++) {
		ret = device_create_file(&devfreq->dev, adreno_tz_attr_list[i]);
		if (ret)
			goto remove_files;
	}

	return 0;

remove_files:
	while (i--)
		device_remove_file(&devfreq->dev, adreno_tz_attr_list[i]);
	devfreq->data = NULL;
	return ret;
}

static int tz_stop(struct devfreq *devfreq)
{
	int i;

	for (i = 0; adreno_tz_attr_list[i]; i++)
		device_remove_file(&devfreq->dev, adreno_tz_attr_list[i]);

	devfreq->data = NULL;
	return 0;
}

static int tz_suspend(struct devfreq *devfreq)
{
	struct devfreq_msm_adreno_tz_data *priv = devfreq->data;
	unsigned long min_freq;

	if (!priv)
		return 0;

	mutex_lock(&devfreq->lock);
	priv->bin.total_time = 0;
	priv->bin.busy_time = 0;
	priv->gov.ewma_util_permil = 0;
	priv->gov.down_stay_cnt = 0;
	min_freq = devfreq->scaling_min_freq;
	if (min_freq &&
	    dev_pm_qos_read_value(devfreq->dev.parent,
				  DEV_PM_QOS_MIN_FREQUENCY) <= 0 &&
	    devfreq->previous_freq > min_freq) {
		unsigned long freq = min_freq;

		if (!devfreq->profile->target(devfreq->dev.parent, &freq, 0)) {
			devfreq_update_status(devfreq, freq);
			devfreq->previous_freq = freq;
		}
	}
	mutex_unlock(&devfreq->lock);
	return 0;
}

static int tz_handler(struct devfreq *devfreq, unsigned int event, void *data)
{
	int result;
	struct device_node *node = devfreq->dev.parent->of_node;

	if (!(of_device_is_compatible(node, "qcom,kgsl-3d0") ||
		of_device_is_compatible(node, "qcom,kgsl") ||
		of_device_is_compatible(node, "qcom,adreno")))
		return -EINVAL;

	switch (event) {
	case DEVFREQ_GOV_START:
		result = tz_start(devfreq);
		break;

	case DEVFREQ_GOV_STOP:
		spin_lock(&suspend_lock);
		suspend_start = 0;
		spin_unlock(&suspend_lock);
		result = tz_stop(devfreq);
		break;

	case DEVFREQ_GOV_SUSPEND:
		result = tz_suspend(devfreq);
		if (!result) {
			spin_lock(&suspend_lock);
			/* Collect the start sample for suspend time */
			suspend_start = (u64)ktime_to_ms(ktime_get());
			spin_unlock(&suspend_lock);
		}
		break;

	case DEVFREQ_GOV_RESUME:
		spin_lock(&suspend_lock);
		suspend_time += suspend_time_ms();
		/* Reset the suspend_start when gpu resumes */
		suspend_start = 0;
		spin_unlock(&suspend_lock);
		fallthrough;
	case DEVFREQ_GOV_UPDATE_INTERVAL:
		/* This governor doesn't use polling */
		fallthrough;
	default:
		result = 0;
		break;
	}

	return result;
}

static struct devfreq_governor msm_adreno_tz = {
	.name = "msm-adreno-tz",
	.get_target_freq = tz_get_target_freq,
	.event_handler = tz_handler,
	.flags = DEVFREQ_GOV_FLAG_IMMUTABLE,
};

int msm_adreno_tz_reinit(struct devfreq *devfreq)
{
	return 0;
}

int msm_adreno_tz_init(void)
{
	return devfreq_add_governor(&msm_adreno_tz);
}

void msm_adreno_tz_exit(void)
{
	int ret = devfreq_remove_governor(&msm_adreno_tz);

	if (ret)
		pr_err(TAG "failed to remove governor %d\n", ret);
}
