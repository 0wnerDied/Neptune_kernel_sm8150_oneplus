/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SOC_QCOM_BWMON_H
#define _SOC_QCOM_BWMON_H

#include <linux/devfreq.h>

struct qcom_bwmon_profile {
	struct devfreq_dev_profile profile;
	u32 average_mbps;
	int (*read_peak)(struct device *dev, u32 *mibps);
	void (*arm)(struct device *dev, u32 sample_ms, u32 high, u32 low);
};

struct devfreq *devm_qcom_bwmon_add(struct device *dev, struct qcom_bwmon_profile *hw,
				    u32 io_percent);

struct icc_bwmon;

#if IS_REACHABLE(CONFIG_QCOM_ICC_BWMON) && IS_ENABLED(CONFIG_DEVFREQ_GOV_QCOM_BW_HWMON)
struct icc_bwmon *qcom_npu_bwmon_get(struct device *dev);
void qcom_npu_bwmon_set_power(struct icc_bwmon *bwmon, bool enable);
#else
static inline struct icc_bwmon *qcom_npu_bwmon_get(struct device *dev)
{
	return NULL;
}

static inline void qcom_npu_bwmon_set_power(struct icc_bwmon *bwmon, bool enable)
{
}
#endif

#endif
