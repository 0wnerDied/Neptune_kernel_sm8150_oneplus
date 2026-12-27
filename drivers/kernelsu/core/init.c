// SPDX-License-Identifier: GPL-2.0-only
#include <linux/export.h>
#include <linux/fs.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/workqueue.h>

#include "policy/allowlist.h"
#include "policy/app_profile.h"
#include "policy/feature.h"
#include "klog.h"
#include "manager/manager_observer.h"
#include "manager/throne_tracker.h"
#include "hook/setuid_hook.h"
#include "hook/tp_marker.h"
#include "runtime/ksud.h"
#include "runtime/ksud_boot.h"
#include "feature/sulog.h"
#include "feature/sucompat.h"
#include "supercall/supercall.h"
#include "ksu.h"
#include "infra/file_wrapper.h"
#include "selinux/selinux.h"
#include "feature/adb_root.h"
#include "feature/shell_su_adb_only.h"

struct cred *ksu_cred;
bool ksu_late_loaded;

#ifdef CONFIG_KSU_DEBUG
bool allow_shell = true;
#else
bool allow_shell;
#endif
module_param(allow_shell, bool, 0);

bool ksu_no_custom_rc;
module_param_named(norc, ksu_no_custom_rc, bool, 0);

static int __init kernelsu_init(void)
{
	int ret;

	pr_info("welcome to KernelSU version %d, package name %s\n",
		KERNEL_SU_VERSION, KSU_PACKAGE_NAME);

	ksu_late_loaded = false;

#ifdef CONFIG_KSU_DEBUG
	pr_alert("KernelSU is running in DEBUG mode\n");
#endif
	if (allow_shell)
		pr_info("shell is allowed at init!\n");

	ksu_cred = prepare_creds();
	if (!ksu_cred) {
		pr_err("prepare cred failed!\n");
		return -ENOMEM;
	}

	ret = ksu_selinux_inode_init();
	if (ret) {
		put_cred(ksu_cred);
		ksu_cred = NULL;
		return ret;
	}

	ksu_feature_init();
	ksu_sulog_init();
	ksu_adb_root_init();
	ksu_shell_su_adb_only_init();

	ksu_supercalls_init();
	ksu_app_profile_init();

	ksu_setuid_hook_init();
	ksu_sucompat_init();
	ksu_mark_running_process();

	ksu_allowlist_init();
	ksu_throne_tracker_init();
	ksu_ksud_init();
	ksu_file_wrapper_init();

	return 0;
}

static void __exit kernelsu_exit(void)
{
	ksu_supercalls_exit();
	ksu_ksud_exit();
	synchronize_rcu();

	ksu_observer_exit();
	ksu_throne_tracker_exit();
	ksu_allowlist_exit();

	ksu_sucompat_exit();
	ksu_setuid_hook_exit();
	ksu_shell_su_adb_only_exit();
	ksu_adb_root_exit();
	ksu_sulog_exit();
	ksu_feature_exit();

	put_cred(ksu_cred);
}

module_init(kernelsu_init);
module_exit(kernelsu_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("weishu");
MODULE_DESCRIPTION("Android KernelSU");
