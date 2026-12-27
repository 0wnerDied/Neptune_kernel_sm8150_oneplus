// SPDX-License-Identifier: GPL-2.0-only
#include <asm/current.h>
#include <linux/cred.h>
#include <linux/err.h>
#include <linux/fcntl.h>
#include <linux/fdtable.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/ksu_hook.h>
#include <linux/mm.h>
#include <linux/mount.h>
#include <linux/namei.h>
#include <linux/printk.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#include "policy/allowlist.h"
#include "policy/app_profile.h"
#include "policy/feature.h"
#include "klog.h"
#include "runtime/ksud.h"
#include "feature/sucompat.h"
#include "supercall/supercall.h"
#include "sulog/event.h"
#include "ksu.h"
#include "util.h"

#define SU_PATH "/system/bin/su"

bool ksu_su_compat_enabled __read_mostly = true;
static const char su_path[] = SU_PATH;

static int su_compat_feature_get(u64 *value)
{
	*value = ksu_su_compat_enabled ? 1 : 0;
	return 0;
}

static int su_compat_feature_set(u64 value)
{
	ksu_su_compat_enabled = (value != 0);
	pr_info("su_compat: set to %d\n", ksu_su_compat_enabled);
	return 0;
}

static const struct ksu_feature_handler su_compat_handler = {
	.feature_id = KSU_FEATURE_SU_COMPAT,
	.name = "su_compat",
	.get_handler = su_compat_feature_get,
	.set_handler = su_compat_feature_set,
};

bool ksu_sucompat_faccessat(int dfd, const char __user *filename_user, int mode,
			    int flags, int *out_ret)
{
	char path[sizeof(su_path) + 1] = { 0 };
	const char __user *fn;
	const struct cred *old_cred;
	struct path kpath;
	int err;

	(void)dfd;
	(void)flags;
	if (!filename_user)
		return false;

	fn = (const char __user *)untagged_addr((unsigned long)filename_user);
	if (strncpy_from_user(path, fn, sizeof(path)) < 0)
		return false;

	if (likely(memcmp(path, su_path, sizeof(su_path)) != 0))
		return false;

	old_cred = override_creds(ksu_cred);
	err = kern_path(KSUD_PATH, LOOKUP_FOLLOW, &kpath);
	if (!err) {
		if (mode != 0)
			err = inode_permission(mnt_idmap(kpath.mnt),
					       d_inode(kpath.dentry),
					       mode | MAY_ACCESS);
		path_put(&kpath);
		revert_creds(old_cred);
		*out_ret = err;
		return true;
	}
	revert_creds(old_cred);
	return false;
}

bool ksu_sucompat_statx(int dfd, struct filename *filename, int flags,
			struct kstat *stat, u32 request_mask, int *out_ret)
{
	const struct cred *old_cred;
	struct path kpath;
	int err;

	(void)dfd;
	if (!filename || likely(strcmp(filename->name, SU_PATH) != 0))
		return false;

	old_cred = override_creds(ksu_cred);
	err = kern_path(KSUD_PATH, LOOKUP_FOLLOW, &kpath);
	if (!err) {
		err = vfs_getattr(&kpath, stat, request_mask, flags);
		path_put(&kpath);
		revert_creds(old_cred);
		*out_ret = err;
		return true;
	}
	revert_creds(old_cred);
	return false;
}

int ksu_sucompat_execve_pre(int *fd, struct filename **filename_ptr,
			    const void __user *argv_user,
			    int *flags, struct filename **ksu_owned_fn,
			    int *ksu_tmp_fd, bool *ksu_is_su_exec)
{
	struct filename *filename = *filename_ptr;
	struct filename *empty_fn;
	struct file *ksud_file;
	const struct cred *old_cred;
	struct ksu_sulog_pending_event *pending_sucompat = NULL;
	int tmp_fd;
	int ret;

	if (!filename || (*fd != AT_FDCWD) || (*flags != 0))
		return 0;

	if (likely(strcmp(filename->name, SU_PATH) != 0))
		return 0;

	if (!ksu_is_allow_uid_for_current(current_uid().val))
		return 0;

	pr_info("execve sucompat: /system/bin/su -> " KSUD_PATH " for uid=%u\n",
		current_uid().val);

	tmp_fd = get_unused_fd_flags(O_CLOEXEC);
	if (tmp_fd < 0)
		return 0;

	old_cred = override_creds(ksu_cred);
	ksud_file = filp_open(KSUD_PATH, O_PATH, 0);
	revert_creds(old_cred);
	if (IS_ERR(ksud_file)) {
		put_unused_fd(tmp_fd);
		return 0;
	}

	empty_fn = getname_kernel("");
	if (IS_ERR(empty_fn)) {
		fput(ksud_file);
		put_unused_fd(tmp_fd);
		return 0;
	}

	fd_install(tmp_fd, ksud_file);
	pending_sucompat = ksu_sulog_capture_sucompat(filename->name,
						      argv_user, GFP_KERNEL);

	ret = escape_with_root_profile();
	if (ret)
		pr_err("escape_with_root_profile failed: %d\n", ret);
	ksu_sulog_emit_pending(pending_sucompat, ret, GFP_KERNEL);

	*fd = tmp_fd;
	*flags = AT_EMPTY_PATH;
	*filename_ptr = empty_fn;
	*ksu_owned_fn = empty_fn;
	*ksu_tmp_fd = tmp_fd;
	*ksu_is_su_exec = true;
	return 0;
}

void __init ksu_sucompat_init(void)
{
	if (ksu_register_feature_handler(&su_compat_handler))
		pr_err("Failed to register su_compat feature handler\n");
}

void __exit ksu_sucompat_exit(void)
{
	ksu_unregister_feature_handler(KSU_FEATURE_SU_COMPAT);
}
