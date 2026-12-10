/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ONEPLUS_BOOT_MODE_H
#define _LINUX_ONEPLUS_BOOT_MODE_H

#include <linux/types.h>

enum oem_boot_mode {
	MSM_BOOT_MODE__NORMAL,
	MSM_BOOT_MODE__FASTBOOT,
	MSM_BOOT_MODE__RECOVERY,
	MSM_BOOT_MODE__AGING,
	MSM_BOOT_MODE__FACTORY,
	MSM_BOOT_MODE__RF,
	MSM_BOOT_MODE__WLAN,
	MSM_BOOT_MODE__MOS,
	MSM_BOOT_MODE__CHARGE,
};

enum oem_project_id {
	OEM_PROJECT_18821 = 18821,
	OEM_PROJECT_18827 = 18827,
	OEM_PROJECT_11811 = 11811,
};

enum oem_boot_mode get_boot_mode(void);
int get_oem_project(void);
int get_second_board_absent(void);
bool oneplus_is_ftm_boot(void);

#endif
