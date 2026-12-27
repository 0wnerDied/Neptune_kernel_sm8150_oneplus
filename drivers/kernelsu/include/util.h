/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __KSU_H_UTIL
#define __KSU_H_UTIL

#include "linux/fdtable.h" // IWYU pragma: keep
#include <linux/syscalls.h>
#include <linux/namei.h>
#include <linux/fs.h>
#include <linux/err.h>
#include <linux/cred.h>
#include <linux/ptrace.h>
#include <linux/uaccess.h>

#include "arch.h"
#include "avc.h"

#if defined(__aarch64__)
long __arm64_sys_setns(const struct pt_regs *regs);
long __arm64_sys_unshare(const struct pt_regs *regs);

static inline long ksu_sys_setns(int fd, int flags)
{
	struct pt_regs regs = { 0 };

	PT_REGS_PARM1(&regs) = (unsigned long)fd;
	PT_REGS_PARM2(&regs) = (unsigned long)flags;
	return __arm64_sys_setns(&regs);
}

static inline long ksu_sys_unshare(unsigned long flags)
{
	struct pt_regs regs = { 0 };

	PT_REGS_PARM1(&regs) = flags;
	return __arm64_sys_unshare(&regs);
}
#else
long sys_setns(const struct pt_regs *regs);
long sys_unshare(const struct pt_regs *regs);

static inline long ksu_sys_setns(int fd, int flags)
{
	struct pt_regs regs = { 0 };

	PT_REGS_PARM1(&regs) = (unsigned long)fd;
	PT_REGS_PARM2(&regs) = (unsigned long)flags;
	return sys_setns(&regs);
}

static inline long ksu_sys_unshare(unsigned long flags)
{
	struct pt_regs regs = { 0 };

	PT_REGS_PARM1(&regs) = flags;
	return sys_unshare(&regs);
}
#endif

static inline void __user *userspace_stack_buffer(const void *d, size_t len)
{
	// To avoid having to mmap a page in userspace, just write below the stack
	// pointer.
	char __user *p = (void __user *)current_user_stack_pointer() - len;

	return copy_to_user(p, d, len) ? NULL : p;
}

#define ksu_close_fd(fd) close_fd(fd)

static inline struct file *ksu_filp_open_nonotify(const char *path, int flags)
{
	struct path p;
	struct file *f;
	int ret;

	ret = kern_path(path, (flags & O_NOFOLLOW) ? 0 : LOOKUP_FOLLOW, &p);
	if (ret)
		return ERR_PTR(ret);

	f = dentry_open_nonotify(&p, flags, current_cred());

	path_put(&p);
	return f;
}

#define ksu_avc_has_perm_compat(...) avc_has_perm(__VA_ARGS__)

#endif
