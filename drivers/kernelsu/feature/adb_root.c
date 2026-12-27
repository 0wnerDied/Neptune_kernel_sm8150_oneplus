// SPDX-License-Identifier: GPL-2.0-only
#include <linux/mm.h>
#include <linux/namei.h>
#include <linux/path.h>
#include <linux/printk.h>
#include <linux/ptrace.h>
#include <linux/sched/task_stack.h>
#include <linux/slab.h>
#include <linux/static_key.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#include "feature/adb_root.h"
#include "policy/feature.h"
#include "selinux/selinux.h"
#include "klog.h"

static DEFINE_STATIC_KEY_FALSE(ksu_adb_root);

static bool is_exec_adbd_path(const char *path)
{
	static const char adbd_suffix[] = "/adbd";
	static const size_t adbd_len = sizeof(adbd_suffix) - 1;
	size_t len;

	if (!path)
		return false;
	len = strlen(path);
	return len >= adbd_len &&
	       memcmp(path + len - adbd_len, adbd_suffix, adbd_len + 1) == 0;
}

static long is_libadbroot_ok(void)
{
	static const char lib_adb_root[] = "/data/adb/ksu/lib/libadbroot.so";
	struct path path;
	long ret = kern_path(lib_adb_root, 0, &path);

	if (ret < 0) {
		if (ret == -ENOENT) {
			pr_err("libadbroot.so not exists, skip adb root. Please run `ksud install`\n");
			return 0;
		}
		pr_err("access libadbroot.so failed: %ld, skip adb root\n",
		       ret);
		return ret;
	}
	path_put(&path);
	return 1;
}

static long setup_ld_preload_envp(const char __user *const __user **envp_p)
{
	static const char ld_preload[] =
		"LD_PRELOAD=/data/adb/ksu/lib/libadbroot.so";
	static const char ld_library_path[] =
		"LD_LIBRARY_PATH=/data/adb/ksu/lib";
	static const size_t read_env_batch = 16;
	static const size_t ptr_size = sizeof(unsigned long);
	unsigned long stackp = current_user_stack_pointer();
	unsigned long envp_addr, ld_preload_p, ld_library_path_p;
	unsigned long *tmp_env_p = NULL, *tmp_env_p2 = NULL;
	size_t env_count = 0, total_size;
	long ret;

	if (!envp_p || !*envp_p)
		return 0;

	envp_addr = untagged_addr((unsigned long)*envp_p);

	stackp = ALIGN_DOWN(stackp - sizeof(ld_preload), 8);
	ld_preload_p = stackp;
	if (copy_to_user((void __user *)ld_preload_p, ld_preload,
			 sizeof(ld_preload)))
		return -EFAULT;

	stackp = ALIGN_DOWN(stackp - sizeof(ld_library_path), 8);
	ld_library_path_p = stackp;
	if (copy_to_user((void __user *)ld_library_path_p, ld_library_path,
			 sizeof(ld_library_path)))
		return -EFAULT;

	for (;;) {
		unsigned long copy_rem;
		size_t read_count, max_new_env_count, new_env_count = 0;
		bool meet_zero = false;

		tmp_env_p2 = krealloc(tmp_env_p,
				      (env_count + read_env_batch + 2) *
					      ptr_size,
				      GFP_KERNEL);
		if (!tmp_env_p2) {
			ret = -ENOMEM;
			goto out_release_env_p;
		}
		tmp_env_p = tmp_env_p2;

		copy_rem = copy_from_user(&tmp_env_p[env_count],
					  (const void __user *)(envp_addr +
								env_count *
								ptr_size),
					  read_env_batch * ptr_size);
		read_count = read_env_batch * ptr_size - copy_rem;
		max_new_env_count = read_count / ptr_size;

		for (; new_env_count < max_new_env_count; new_env_count++) {
			if (!tmp_env_p[new_env_count + env_count]) {
				meet_zero = true;
				break;
			}
		}
		if (!meet_zero &&
		    (read_count % ptr_size != 0 || copy_rem != 0)) {
			ret = -EFAULT;
			goto out_release_env_p;
		}
		env_count += new_env_count;
		if (meet_zero)
			break;
	}

	tmp_env_p[env_count++] = ld_preload_p;
	tmp_env_p[env_count++] = ld_library_path_p;
	tmp_env_p[env_count++] = 0;
	total_size = env_count * ptr_size;

	stackp = ALIGN_DOWN(stackp - total_size, 8);
	if (copy_to_user((void __user *)stackp, tmp_env_p, total_size)) {
		ret = -EFAULT;
		goto out_release_env_p;
	}

	*envp_p = (const char __user *const __user *)stackp;
	ret = 0;

out_release_env_p:
	kfree(tmp_env_p);
	return ret;
}

long ksu_adb_root_handle_execve_manual(const char *path,
				       const char __user *const __user **envp_user)
{
	long ret;

	if (!static_branch_unlikely(&ksu_adb_root))
		return 0;

	if (!is_exec_adbd_path(path))
		return 0;

	ret = is_libadbroot_ok();
	if (ret <= 0)
		return ret;

	ret = setup_ld_preload_envp(envp_user);
	if (ret)
		return ret;

	pr_info("escape to root for adb\n");
	escape_to_root_for_adb_root();
	return 0;
}

static int kernel_adb_root_feature_get(u64 *value)
{
	*value = static_key_enabled(&ksu_adb_root) ? 1 : 0;
	return 0;
}

static int kernel_adb_root_feature_set(u64 value)
{
	bool enable = value != 0;

	if (enable)
		static_key_enable(&ksu_adb_root.key);
	else
		static_key_disable(&ksu_adb_root.key);
	pr_info("adb_root: set to %d\n", enable);
	return 0;
}

static const struct ksu_feature_handler ksu_adb_root_handler = {
	.feature_id = KSU_FEATURE_ADB_ROOT,
	.name = "adb_root",
	.get_handler = kernel_adb_root_feature_get,
	.set_handler = kernel_adb_root_feature_set,
};

void __init ksu_adb_root_init(void)
{
	if (ksu_register_feature_handler(&ksu_adb_root_handler))
		pr_err("Failed to register adb_root feature handler\n");
}

void __exit ksu_adb_root_exit(void)
{
	ksu_unregister_feature_handler(KSU_FEATURE_ADB_ROOT);
}
