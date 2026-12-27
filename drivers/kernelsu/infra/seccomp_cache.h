/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __KSU_H_KERNEL_COMPAT
#define __KSU_H_KERNEL_COMPAT

#include <linux/fs.h>

void ksu_seccomp_clear_cache(struct seccomp_filter *filter, int nr);
void ksu_seccomp_allow_cache(struct seccomp_filter *filter, int nr);

#endif
