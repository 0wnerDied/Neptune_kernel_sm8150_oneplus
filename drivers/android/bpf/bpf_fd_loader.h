/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2026 Google LLC
 */

#ifndef _ANDROID_BPF_FD_LOADER_H
#define _ANDROID_BPF_FD_LOADER_H

#include <linux/bpf.h>
#include <linux/capability.h>
#include <linux/elf.h>
#include <linux/kernel_read_file.h>
#include <uapi/linux/android/bpf_fd_loader.h>

/*
 * Kernel-internal mirror of libbpf's struct bpf_loader_ctx from
 * tools/lib/bpf/skel_internal.h (not Linux UAPI). Only parsed from userspace
 * when ANDROID_BPF_FD_LOADER_F_LOADER_CTX is set in
 * android_bpf_fd_loader_arg.flags.
 */
struct bpf_loader_ctx {
	__u32 sz;
	__u32 flags;
	__u32 log_level;
	__u32 log_size;
	__u64 log_buf;
};

/*
 * Defined in kernel/bpf/syscall.c and exported in the BPF_INTERNAL namespace.
 */
int kern_sys_bpf(int cmd, union bpf_attr *attr, unsigned int size);

#endif /* _ANDROID_BPF_FD_LOADER_H */
