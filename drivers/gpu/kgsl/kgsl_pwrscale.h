/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2010-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __KGSL_PWRSCALE_H
#define __KGSL_PWRSCALE_H

#include "kgsl_pwrctrl.h"
#include "msm_adreno_devfreq.h"

/* devfreq governor call window in usec */
#define KGSL_GOVERNOR_CALL_INTERVAL 5000

struct kgsl_power_stats {
	u64 busy_time;
	u64 ram_time;
	u64 ram_wait;
};

/**
 * struct kgsl_pwrscale - Power scaling settings for a KGSL device
 * @devfreqptr - Pointer to the devfreq device
 * @gpu_ro_df - Pointer to the msm-adreno-ro devfreq device
 * @gpu_profile - GPU profile data for the devfreq device
 * @bus_profile - Bus specific data for the bus devfreq device
 * @freq_table - GPU frequencies for the DCVS algorithm
 * @accum_stats - Accumulated statistics for various frequency calculations
 * @enabled - Whether or not power scaling is enabled
 * @tz_governor - Whether the GPU uses firmware DCVS
 * @time - Last submitted sample timestamp
 * @devfreq_state_work - Coalesced devfreq suspend/resume kthread work
 * @devfreq_want_active - Desired devfreq active state (1=resumed, 0=suspended)
 * @devfreq_is_active - Current devfreq active state owned by notify worker
 * @next_governor_call - Timestamp after which the governor may be notified of
 * a new sample
 * @ctxt_aware_enable - Whether or not ctxt aware DCVS feature is enabled
 * @ctxt_aware_busy_penalty - The time in microseconds required to trigger
 * ctxt aware power level jump
 * @ctxt_aware_target_pwrlevel - pwrlevel to jump on in case of ctxt aware
 * power level jump
 */
struct kgsl_pwrscale {
	struct devfreq *devfreqptr;
	struct devfreq *gpu_ro_df;
	struct msm_adreno_extended_profile gpu_profile;
	struct msm_busmon_extended_profile bus_profile;
	unsigned long freq_table[KGSL_MAX_PWRLEVELS];
	struct kgsl_power_stats accum_stats;
	bool enabled;
	bool tz_governor;
	ktime_t time;
	/** @devfreq_notify_worker: kthread worker to handle devfreq events */
	struct kthread_worker *devfreq_notify_worker;
	/** @devfreq_notify_work: work struct to update devfreq as per request */
	struct kthread_work devfreq_notify_work;
	struct kthread_work devfreq_state_work;
	atomic_t devfreq_want_active;
	bool devfreq_is_active;
	ktime_t next_governor_call;
	bool ctxt_aware_enable;
	unsigned int ctxt_aware_target_pwrlevel;
	unsigned int ctxt_aware_busy_penalty;
	/** @busmondev: A child device for the busmon  governor */
	struct device *busmondev;
	/** @bus_devfreq: Pointer to the bus devfreq device */
	struct devfreq *bus_devfreq;
	/** @devfreq_enabled: Whether or not devfreq is enabled */
	bool devfreq_enabled;
};

/**
 * kgsl_pwrscale_init - Initialize the pwrscale subsystem
 * @device: Pointer to KGSL device
 * @pdev: Pointer to the GPU platform device
 */
int kgsl_pwrscale_init(struct kgsl_device *device, struct platform_device *pdev);

/**
 * kgsl_pwrscale_close - Clean up registered governor
 * @device: Pointer to KGSL device
 */
void kgsl_pwrscale_close(struct kgsl_device *device);
void kgsl_pwrscale_update(struct kgsl_device *device);
void kgsl_pwrscale_update_stats(struct kgsl_device *device);
void kgsl_pwrscale_sleep(struct kgsl_device *device);
void kgsl_pwrscale_wake(struct kgsl_device *device);
void kgsl_pwrscale_governor_enable(struct kgsl_device *device);
void kgsl_pwrscale_governor_disable(struct kgsl_device *device, bool turbo);
void kgsl_pwrscale_fast_bus_hint(bool on);

bool kgsl_is_msm_adreno_tz_governor(struct kgsl_device *device);

#endif
