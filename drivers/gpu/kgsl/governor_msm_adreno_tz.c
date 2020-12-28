// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2010-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */
#include <linux/devfreq.h>
#include <linux/devfreq-governor.h>
#include <linux/errno.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/spinlock.h>

#include <drm/panel-samsung-oneplus.h>
#include "msm_adreno_devfreq.h"

static DEFINE_SPINLOCK(sample_lock);
static DEFINE_SPINLOCK(suspend_lock);
/*
 * FLOOR is 5msec to capture up to 3 re-draws
 * per frame for 60fps content.
 */
#define FLOOR		        5000
/*
 * MIN_BUSY is 1 msec for the sample to be sent
 */
#define MIN_BUSY		1000
#define MAX_TZ_VERSION		0

/*
 * CEILING is 50msec, larger than any standard
 * frame length, but less than the idle timer.
 */
#define CEILING			50000
/* SM8150 firmware takes a count followed by ten frequency slots. */
#define TZ_PWRLEVELS		10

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
	int val, level = 0;
	int context_count = 0;
	u64 busy_time;

	if (!priv)
		return 0;

	/* keeps stats.private_data == NULL   */
	result = devfreq_update_stats(devfreq);
	if (result) {
		pr_err(TAG "get_status failed %d\n", result);
		return result;
	}

	*freq = stats->current_frequency;
	priv->bin.total_time += stats->total_time;

	/* Update gpu busy time as per mod_percent and panel refresh rate */
	busy_time = mult_frac((u64)stats->busy_time * priv->mod_percent,
			      oneplus_panel_get_refresh_rate(), 6000);

	/* busy_time should not go over total_time */
	stats->busy_time = min_t(u64, busy_time, stats->total_time);

	priv->bin.busy_time += stats->busy_time;

	if (stats->private_data)
		context_count =  *((int *)stats->private_data);

	/* Update the GPU load statistics */
	compute_work_load(stats, devfreq);
	/*
	 * Do not waste CPU cycles running this algorithm if
	 * the GPU just started, or if less than FLOOR time
	 * has passed since the last run or the gpu hasn't been
	 * busier than MIN_BUSY or there is only 1 power level
	 */
	if ((stats->total_time == 0) ||
		(priv->bin.total_time < FLOOR) ||
		(unsigned int) priv->bin.busy_time < MIN_BUSY ||
		devfreq->profile->max_state == 1) {
		return 0;
	}

	level = devfreq_get_freq_level(devfreq, stats->current_frequency);
	if (level < 0) {
		pr_err(TAG "bad freq %ld\n", stats->current_frequency);
		return level;
	}

	if (!priv->disable_busy_time_burst &&
	    priv->bin.busy_time > CEILING) {
		val = -level;
	} else if (priv->ctxt_aware_enable) {
		result = qcom_scm_dcvs_update_ca_v2(level,
						    priv->bin.total_time, priv->bin.busy_time,
						    context_count, &val);
	} else {
		result = qcom_scm_dcvs_update_v2(level, priv->bin.total_time,
						 priv->bin.busy_time, &val);
	}
	priv->bin.total_time = 0;
	priv->bin.busy_time = 0;
	if (result)
		return result;

	/* The firmware returns a signed power-level delta. */
	level = clamp_t(s64, (s64)level + val, 0,
			devfreq->profile->max_state - 1);

	*freq = devfreq->profile->freq_table[level];
	return 0;
}

static int __tz_init(struct devfreq *devfreq)
{
	struct msm_adreno_extended_profile *gpu_profile =
		container_of(devfreq->profile, struct msm_adreno_extended_profile,
			     profile);
	struct devfreq_msm_adreno_tz_data *priv = gpu_profile->private_data;
	const struct devfreq_dev_profile *profile = devfreq->profile;
	u32 levels[TZ_PWRLEVELS + 1] = { profile->max_state };
	u32 version;
	int i, ret;

	if (!profile->max_state || profile->max_state > TZ_PWRLEVELS)
		return -EINVAL;

	for (i = 0; i < profile->max_state; i++)
		levels[i + 1] = profile->freq_table[i];

	ret = qcom_scm_dcvs_init_v2(levels, sizeof(levels), &version);
	if (ret)
		return ret;
	if (version > MAX_TZ_VERSION)
		return -EPROTONOSUPPORT;

	if (priv->ctxt_aware_enable) {
		const u32 params[] = { priv->bin.ctxt_aware_target_pwrlevel,
				       priv->bin.ctxt_aware_busy_penalty };

		ret = -EOPNOTSUPP;
		if (qcom_scm_dcvs_ca_available())
			ret = qcom_scm_dcvs_init_ca_v2(params, sizeof(params));
		if (ret) {
			dev_warn(&devfreq->dev, "context-aware DCVS failed: %d\n",
				 ret);
			priv->ctxt_aware_enable = false;
		}
	}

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
	int ret;

	if (!priv)
		return 0;

	mutex_lock(&devfreq->lock);
	ret = qcom_scm_dcvs_reset();
	if (ret)
		dev_warn_ratelimited(&devfreq->dev, "DCVS reset failed: %d\n",
				     ret);

	priv->bin.total_time = 0;
	priv->bin.busy_time = 0;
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
	return __tz_init(devfreq);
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
