/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __KSU_H_SUCOMPAT
#define __KSU_H_SUCOMPAT

#include <linux/fs.h>
#include <linux/stat.h>
#include <linux/types.h>

extern bool ksu_su_compat_enabled;

void ksu_sucompat_init(void);
void ksu_sucompat_exit(void);

bool ksu_sucompat_faccessat(int dfd, const char __user *filename_user, int mode,
			    int flags, int *out_ret);
bool ksu_sucompat_statx(int dfd, struct filename *filename, int flags,
			struct kstat *stat, u32 request_mask, int *out_ret);
int ksu_sucompat_execve_pre(int *fd, struct filename **filename_ptr,
			    const void __user *argv_user,
			    int *flags, struct filename **ksu_owned_fn,
			    int *ksu_tmp_fd, bool *ksu_is_su_exec);

#endif
