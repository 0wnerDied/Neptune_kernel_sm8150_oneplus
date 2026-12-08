/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_LEDS_QCOM_FLASH_H
#define _LINUX_LEDS_QCOM_FLASH_H

#include <linux/types.h>

struct led_classdev_flash;

struct qcom_flash_pair {
	struct led_classdev_flash *leds[2];
};

/* Keep the validated pair and both LED references live until release. */
int qcom_flash_pair_get_limits(const struct qcom_flash_pair *pair, u32 torch_ma[2]);
int qcom_flash_pair_acquire(const struct qcom_flash_pair *pair);
int qcom_flash_pair_release(const struct qcom_flash_pair *pair);
int qcom_flash_pair_available(const struct qcom_flash_pair *pair, u32 *current_ua);
int qcom_flash_pair_set(const struct qcom_flash_pair *pair, bool flash, const u32 current_ma[2]);

#endif
