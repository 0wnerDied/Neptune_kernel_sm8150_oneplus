/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QCOM_CAM_FLASH_H
#define _UAPI_LINUX_QCOM_CAM_FLASH_H

#include <linux/types.h>

#define CAM_FLASH_MAX_LED_TRIGGERS	3

struct cam_flash_query_cap_info {
	__u32 slot_info;
	__u32 max_current_flash[CAM_FLASH_MAX_LED_TRIGGERS];
	__u32 max_duration_flash[CAM_FLASH_MAX_LED_TRIGGERS];
	__u32 max_current_torch[CAM_FLASH_MAX_LED_TRIGGERS];
};

#endif
