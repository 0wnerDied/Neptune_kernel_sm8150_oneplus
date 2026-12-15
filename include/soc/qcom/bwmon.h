/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SOC_QCOM_BWMON_H
#define _SOC_QCOM_BWMON_H

#include <linux/devfreq.h>

struct qcom_bwmon_profile {
	struct devfreq_dev_profile profile;
	int (*read_peak)(struct device *dev, u32 *mibps);
	void (*arm)(struct device *dev, u32 sample_ms, u32 high, u32 low);
};

struct devfreq *devm_qcom_bwmon_add(struct device *dev, struct qcom_bwmon_profile *hw,
				    u32 io_percent);

#endif
