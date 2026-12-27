/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __KSU_H_KSUD
#define __KSU_H_KSUD

#include <linux/types.h>

#define KSUD_PATH "/data/adb/ksud"

void ksu_ksud_init(void);
void ksu_ksud_exit(void);

void ksu_execve_hook_ksud_manual(const char *path,
				 const void __user *argv_user);
void ksu_stop_ksud_execve_hook(void);
void ksu_stop_input_hook_runtime(void);

#endif
