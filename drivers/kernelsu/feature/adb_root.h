/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __KSU_H_ADB_ROOT
#define __KSU_H_ADB_ROOT

#include <linux/types.h>

long ksu_adb_root_handle_execve_manual(const char *path,
				       const char __user *const __user **envp_user);
void ksu_adb_root_init(void);
void ksu_adb_root_exit(void);

#endif
