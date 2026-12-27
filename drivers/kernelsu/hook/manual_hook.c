// SPDX-License-Identifier: GPL-2.0-only
#include <linux/cred.h>
#include <linux/fdtable.h>
#include <linux/fs.h>
#include <linux/ksu_hook.h>
#include <linux/printk.h>
#include <linux/sched.h>
#include <linux/string.h>

#include "feature/adb_root.h"
#include "feature/sucompat.h"
#include "hook/tp_marker.h"
#include "klog.h"
#include "policy/allowlist.h"
#include "policy/app_profile.h"
#include "runtime/ksud.h"
#include "selinux/selinux.h"
#include "sulog/event.h"
#include "supercall/supercall.h"
#include "util.h"

static void ksu_handle_init_child_exec(const char *path)
{
	if (!path)
		return;

	if (unlikely(strcmp(path, KSUD_PATH) == 0)) {
		escape_to_root_for_init();
	} else if (likely(!strstr(path, "/app_process") &&
			  !strstr(path, "/adbd") &&
			  !strstr(path, "/stub_zygote"))) {
		ksu_unmark_current();
	}
}

bool ksu_handle_faccessat_hook(int dfd, const char __user *filename_user,
			       int mode, int flags, int *out_ret)
{
	if (!ksu_su_compat_enabled)
		return false;
	if (!ksu_is_allow_uid_for_current(current_uid().val))
		return false;
	return ksu_sucompat_faccessat(dfd, filename_user, mode, flags, out_ret);
}

bool ksu_handle_statx_hook(int dfd, struct filename *filename, int flags,
			   struct kstat *stat, u32 request_mask, int *out_ret)
{
	if (!ksu_su_compat_enabled)
		return false;
	if (!ksu_is_allow_uid_for_current(current_uid().val))
		return false;
	return ksu_sucompat_statx(dfd, filename, flags, stat, request_mask,
				  out_ret);
}

int ksu_handle_execveat_pre(int *fd, struct filename **filename_ptr,
			    const void __user *argv_user,
			    const void __user *envp_user,
			    const void __user **new_envp_user, int *flags,
			    struct filename **ksu_owned_fn, int *ksu_tmp_fd,
			    bool *ksu_is_su_exec,
			    struct ksu_sulog_pending_event **sulog_pending)
{
	const char __user *const __user *envp_native = envp_user;
	struct filename *filename = *filename_ptr;
	const char *path = filename ? filename->name : NULL;
	bool current_is_init = is_init(current_cred());

	*new_envp_user = NULL;
	*ksu_owned_fn = NULL;
	*ksu_tmp_fd = -1;
	*ksu_is_su_exec = false;
	*sulog_pending = NULL;

	if (!path)
		return 0;

	ksu_execve_hook_ksud_manual(path, argv_user);

	if (current_euid().val == 0)
		*sulog_pending = ksu_sulog_capture_root_execve(path, argv_user,
							       GFP_KERNEL);

	if (current->pid != 1 && current_is_init) {
		const char __user *const __user *orig_envp = envp_native;
		long ret;

		ksu_handle_init_child_exec(path);
		ret = ksu_adb_root_handle_execve_manual(path, &envp_native);
		if (ret)
			pr_err("adb root failed: %ld\n", ret);
		else if (envp_native != orig_envp)
			*new_envp_user = envp_native;
	} else if (ksu_su_compat_enabled) {
		return ksu_sucompat_execve_pre(fd, filename_ptr, argv_user,
					       flags, ksu_owned_fn, ksu_tmp_fd,
					       ksu_is_su_exec);
	}

	return 0;
}

void ksu_handle_execveat_post(int retval, struct filename *ksu_owned_fn,
			      int ksu_tmp_fd, bool ksu_is_su_exec,
			      struct ksu_sulog_pending_event *sulog_pending)
{
	if (sulog_pending)
		ksu_sulog_emit_pending(sulog_pending, retval, GFP_KERNEL);

	if (ksu_owned_fn)
		putname(ksu_owned_fn);

	if (ksu_is_su_exec) {
		if (retval < 0) {
			if (ksu_tmp_fd >= 0)
				ksu_close_fd(ksu_tmp_fd);
		} else {
			int su_fd = ksu_install_su_fd();

			if (su_fd < 0)
				pr_warn("install su session fd failed: %d\n",
					su_fd);
		}
	}
}
