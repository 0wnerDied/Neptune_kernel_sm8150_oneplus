// SPDX-License-Identifier: GPL-2.0-only
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/namei.h>
#include <linux/printk.h>

#include "policy/allowlist.h"
#include "policy/feature.h"
#include "klog.h"
#include "runtime/ksud_boot.h"
#include "runtime/ksud.h"
#include "manager/manager_observer.h"
#include "manager/throne_tracker.h"

bool ksu_module_mounted __read_mostly;
bool ksu_boot_completed __read_mostly;

void on_post_fs_data(void)
{
	static bool done;

	if (done) {
		pr_info("%s already done\n", __func__);
		return;
	}

	done = true;
	pr_info("post-fs-data triggered\n");

	ksu_load_allow_list();
	ksu_observer_init();
	ksu_stop_input_hook_runtime();
	ksu_feature_apply_forced();
}

extern void ext4_unregister_sysfs(struct super_block *sb);

int nuke_ext4_sysfs(const char *mnt)
{
	struct path path;
	int err = kern_path(mnt, 0, &path);

	if (err) {
		pr_err("nuke path err: %d\n", err);
		return err;
	}

	if (strcmp(path.dentry->d_inode->i_sb->s_type->name, "ext4") != 0) {
		pr_info("nuke but module is not ext4\n");
		path_put(&path);
		return -EINVAL;
	}

	ext4_unregister_sysfs(path.dentry->d_inode->i_sb);
	path_put(&path);
	return 0;
}

void on_module_mounted(void)
{
	pr_info("module mount complete\n");
	ksu_module_mounted = true;
}

void on_boot_completed(void)
{
	ksu_boot_completed = true;
	pr_info("boot completed\n");
	track_throne(true);
}
