/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Copyright (C) 2026 Google LLC
 */

#ifndef _UAPI_LINUX_ANDROID_BPF_FD_LOADER_H
#define _UAPI_LINUX_ANDROID_BPF_FD_LOADER_H

#include <linux/types.h>
#include <linux/ioctl.h>

#define ANDROID_BPF_FD_LOADER_MAGIC 0xBF

/* Size of the initial version of struct android_bpf_fd_loader_arg. */
#define ANDROID_BPF_FD_LOADER_ARG_SIZE_VER0 24

/*
 * Parse the leading 24-byte libbpf struct bpf_loader_ctx header from @ctx
 * (for verifier logging) while keeping trailing bytes zero-initialized.
 * When unset (default), @ctx is treated as an opaque output-only buffer and
 * zero-initialized in kernel space prior to running the loader program.
 */
#define ANDROID_BPF_FD_LOADER_F_LOADER_CTX (1U << 0)

/**
 * struct android_bpf_fd_loader_arg - argument for ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD
 * @loader_fd:   Open file descriptor to a 64-bit EM_BPF ET_REL ELF image
 *               containing "__loader.prog", "__loader.map", and "license"
 *               sections.
 * @flags:       Option flags (0 or ANDROID_BPF_FD_LOADER_F_LOADER_CTX).
 *               Unknown flags are rejected with -EINVAL.
 * @ctx_size:    Size in bytes of the context buffer pointed to by @ctx
 *               (must be >= 1 and <= 65535, and >= 24 when
 *               ANDROID_BPF_FD_LOADER_F_LOADER_CTX is set).
 * @prog_retval: Output field receiving the signed return value of the loader
 *               program (>= 0 on success or 0 if the loader program did not
 *               run, or negative errno if the loader program failed).
 * @ctx:         Userspace pointer to the loader context buffer.
 *               By default (@flags == 0), the kernel does not read from @ctx:
 *               it zero-initializes a @ctx_size-byte buffer, runs the loader
 *               program, and copies the buffer back to userspace with the
 *               allocated map/program FDs.
 *               When ANDROID_BPF_FD_LOADER_F_LOADER_CTX is set in @flags, the
 *               leading 24-byte `struct bpf_loader_ctx` header (`sz`, `flags`,
 *               `log_level`, `log_size`, `log_buf`) is read from userspace
 *               (`flags` must be 0; `sz` must equal @ctx_size), the trailing
 *               region is zero-initialized prior to running the loader program,
 *               and the buffer is copied back to userspace on completion.
 *
 * This struct is append-only and versioned via _IOC_SIZE() using
 * copy_struct_from_user() / copy_struct_to_user() semantics: sizes smaller
 * than ANDROID_BPF_FD_LOADER_ARG_SIZE_VER0 fail with -EINVAL, sizes larger
 * than the kernel struct require zeroed trailing bytes (or fail with -E2BIG),
 * and sizes smaller than the kernel struct are zero-extended on input and
 * truncated to the caller's size on output.
 */
struct android_bpf_fd_loader_arg {
	__s32		loader_fd;
	__u32		flags;
	__u32		ctx_size;
	__s32		prog_retval;
	__aligned_u64	ctx;
};

/*
 * Load and execute a BPF loader program from @loader_fd.
 *
 * Requires (CAP_BPF and CAP_PERFMON) or CAP_SYS_ADMIN (BPF_FUNC_sys_bpf in
 * BPF_PROG_TYPE_SYSCALL programs requires CAP_PERFMON or CAP_SYS_ADMIN).
 *
 * The caller's file descriptor table (current->files) must not be shared with
 * any other thread or process (returns -EBUSY otherwise); multithreaded
 * callers can satisfy this via unshare(CLONE_FILES) or a fork() helper.
 * -EBUSY may also be returned transiently if an external observer concurrently
 * inspects the caller's file descriptors or BPF object IDs during setup;
 * callers may retry in that case.
 */
#define ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD \
	_IOWR(ANDROID_BPF_FD_LOADER_MAGIC, 1, struct android_bpf_fd_loader_arg)

#endif /* _UAPI_LINUX_ANDROID_BPF_FD_LOADER_H */
