/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_SOC_QCOM_KGSL_H
#define _LINUX_SOC_QCOM_KGSL_H

#include <linux/of.h>
#include <linux/oneplus/guacamole.h>

#define QCOM_KGSL_GPU_COMPATIBLE	"qcom,adreno-640.1"
#define QCOM_KGSL_GMU_COMPATIBLE	"qcom,adreno-gmu-640.1"

static inline bool qcom_kgsl_enabled_for_board(void)
{
	return IS_ENABLED(CONFIG_QCOM_KGSL) && oneplus_sm8150_machine();
}

static inline bool qcom_kgsl_handles_gpu(const struct device_node *node)
{
	return qcom_kgsl_enabled_for_board() &&
	       of_device_is_compatible(node, QCOM_KGSL_GPU_COMPATIBLE);
}

#endif
