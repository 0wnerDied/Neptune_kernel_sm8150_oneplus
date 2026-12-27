// SPDX-License-Identifier: GPL-2.0-only
#include <asm/current.h>
#include <linux/cred.h>
#include <linux/dcache.h>
#include <linux/err.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/input-event-codes.h>
#include <linux/jump_label.h>
#include <linux/ksu_hook.h>
#include <linux/mm.h>
#include <linux/namei.h>
#include <linux/printk.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include <linux/stat.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/uio.h>
#include <linux/workqueue.h>

#include "klog.h"
#include "ksu.h"
#include "runtime/ksud.h"
#include "runtime/ksud_boot.h"
#include "policy/feature.h"
#include "selinux/selinux.h"

DEFINE_STATIC_KEY_TRUE(ksu_input_hook_key);
DEFINE_STATIC_KEY_TRUE(ksu_init_rc_hook_key);
static DEFINE_STATIC_KEY_TRUE(ksud_execve_key);

static const char KERNEL_SU_RC[] =
	"\n"
	"on post-fs-data\n"
	"    start logd\n"
	"    exec u:r:" KERNEL_SU_DOMAIN ":s0 root -- " KSUD_PATH
	" post-fs-data\n"
	"\n"
	"on nonencrypted\n"
	"    exec u:r:" KERNEL_SU_DOMAIN ":s0 root -- " KSUD_PATH " services\n"
	"\n"
	"on property:vold.decrypt=trigger_restart_framework\n"
	"    exec u:r:" KERNEL_SU_DOMAIN ":s0 root -- " KSUD_PATH " services\n"
	"\n"
	"on property:sys.boot_completed=1\n"
	"    exec u:r:" KERNEL_SU_DOMAIN ":s0 root -- " KSUD_PATH
	" boot-completed\n"
	"\n"
	"\n";

static struct work_struct stop_input_hook_work;
static struct work_struct stop_init_rc_hook_work;
static struct work_struct stop_execve_hook_work;

static void do_stop_input_hook(struct work_struct *work)
{
	(void)work;
	static_branch_disable(&ksu_input_hook_key);
}

static void do_stop_init_rc_hook(struct work_struct *work)
{
	(void)work;
	static_branch_disable(&ksu_init_rc_hook_key);
	pr_info("disabled init_rc static key hook\n");
}

static void do_stop_execve_hook(struct work_struct *work)
{
	(void)work;
	static_branch_disable(&ksud_execve_key);
}

void ksu_stop_ksud_execve_hook(void)
{
	schedule_work(&stop_execve_hook_work);
}

static bool check_argv1(const char __user *const __user *argv_user,
			const char *expected, char *buf, size_t buf_len)
{
	const char __user *p0 = NULL;
	const char __user *p1 = NULL;

	if (!argv_user)
		return false;
	if (get_user(p0, argv_user + 0) || !p0)
		return false;
	if (get_user(p1, argv_user + 1) || !p1)
		return false;
	if (strncpy_from_user(buf,
			      (const char __user *)untagged_addr((unsigned long)p1),
			      buf_len) <= 0)
		return false;

	buf[buf_len - 1] = '\0';
	return strcmp(buf, expected) == 0;
}

void ksu_execve_hook_ksud_manual(const char *path,
				 const void __user *argv_user)
{
	const char __user *const __user *argv_native = argv_user;
	static const char app_process[] = "/system/bin/app_process";
	static const char system_bin_init[] = "/system/bin/init";
	static bool first_zygote = true;
	static bool init_second_stage_executed;
	char buf[16];

	if (!static_branch_unlikely(&ksud_execve_key) || !path)
		return;

	if (unlikely(!strcmp(path, system_bin_init) && argv_native)) {
		if (!init_second_stage_executed &&
		    check_argv1(argv_native, "second_stage", buf,
				sizeof(buf))) {
			pr_info("/system/bin/init second_stage executed\n");
			apply_kernelsu_rules();
			cache_sid();
			setup_ksu_cred();
			ksu_feature_apply_forced();
			init_second_stage_executed = true;
		}
	}

	if (unlikely(first_zygote &&
		     !strncmp(path, app_process, sizeof(app_process) - 1) &&
		     argv_native)) {
		if (check_argv1(argv_native, "-Xzygote", buf, sizeof(buf))) {
			pr_info("exec zygote, /data prepared, second_stage: %d\n",
				init_second_stage_executed);
			on_post_fs_data();
			first_zygote = false;
			ksu_stop_ksud_execve_hook();
		}
	}
}

static ssize_t (*orig_read)(struct file *, char __user *, size_t, loff_t *);
static ssize_t (*orig_read_iter)(struct kiocb *, struct iov_iter *);
static __typeof_unqual__(*(((struct file *)0)->f_op)) fops_proxy;
static ssize_t ksu_rc_pos;
static const size_t ksu_rc_len = sizeof(KERNEL_SU_RC) - 1;

#define MODULE_RC_PATH_VOLD "/metadata/vold/ksu/modules.rc"
#define MODULE_RC_PATH_WATCHDOG "/metadata/watchdog/ksu/modules.rc"
#define MODULE_RC_PATH_DEFAULT "/metadata/ksu/modules.rc"
static char *module_rc_buf;
static size_t module_rc_len;
static ssize_t module_rc_pos;

static struct file *open_module_rc(const char **chosen_path)
{
	struct file *f = filp_open(MODULE_RC_PATH_VOLD, O_RDONLY, 0);

	if (!IS_ERR(f)) {
		*chosen_path = MODULE_RC_PATH_VOLD;
		return f;
	}
	f = filp_open(MODULE_RC_PATH_WATCHDOG, O_RDONLY, 0);
	if (!IS_ERR(f)) {
		*chosen_path = MODULE_RC_PATH_WATCHDOG;
		return f;
	}
	f = filp_open(MODULE_RC_PATH_DEFAULT, O_RDONLY, 0);
	*chosen_path = MODULE_RC_PATH_DEFAULT;
	return f;
}

static void load_module_rc_once(void)
{
	static bool loaded;
	struct file *f;
	const char *path = NULL;
	loff_t pos = 0;
	ssize_t r;
	size_t fsize;
	const struct cred *old_cred;

	if (loaded)
		return;
	loaded = true;
	if (ksu_no_custom_rc)
		return;

	old_cred = override_creds(ksu_cred);
	f = open_module_rc(&path);
	if (IS_ERR(f))
		goto out_revert_creds;

	if (!S_ISREG(file_inode(f)->i_mode))
		goto out_close_file;

	fsize = i_size_read(file_inode(f));
	if (fsize == 0)
		goto out_close_file;

	module_rc_buf = kvmalloc(fsize, GFP_KERNEL);
	if (!module_rc_buf)
		goto out_close_file;

	r = kernel_read(f, module_rc_buf, fsize, &pos);
	if (r <= 0) {
		kvfree(module_rc_buf);
		module_rc_buf = NULL;
		goto out_close_file;
	}
	module_rc_len = (size_t)r;
	pr_info("module rc: loaded %zu bytes from %s\n", module_rc_len, path);

out_close_file:
	filp_close(f, NULL);
out_revert_creds:
	revert_creds(old_cred);
}

static void free_module_rc(void)
{
	kvfree(module_rc_buf);
	module_rc_buf = NULL;
	module_rc_len = 0;
}

static ssize_t read_proxy(struct file *file, char __user *buf, size_t count,
			  loff_t *pos)
{
	ssize_t ret = 0;
	size_t append_count;

	if (ksu_rc_pos && (size_t)ksu_rc_pos < ksu_rc_len)
		goto append_ksu_rc;
	if ((size_t)ksu_rc_pos >= ksu_rc_len &&
	    (size_t)module_rc_pos < module_rc_len)
		goto append_module_rc;

	ret = orig_read(file, buf, count, pos);
	if (ret != 0)
		return ret;
	if ((size_t)ksu_rc_pos >= ksu_rc_len &&
	    (size_t)module_rc_pos >= module_rc_len)
		return ret;

append_ksu_rc:
	if ((size_t)ksu_rc_pos < ksu_rc_len) {
		append_count = min_t(size_t, ksu_rc_len - (size_t)ksu_rc_pos,
				     count - (size_t)ret);
		if (copy_to_user(buf + ret, KERNEL_SU_RC + ksu_rc_pos,
				 append_count))
			return ret;
		ksu_rc_pos += append_count;
		ret += append_count;
	}

append_module_rc:
	if ((size_t)module_rc_pos < module_rc_len && (size_t)ret < count) {
		append_count = min_t(size_t,
				     module_rc_len - (size_t)module_rc_pos,
				     count - (size_t)ret);
		if (copy_to_user(buf + ret, module_rc_buf + module_rc_pos,
				 append_count))
			return ret;
		module_rc_pos += append_count;
		ret += append_count;
		if ((size_t)module_rc_pos == module_rc_len)
			free_module_rc();
	}
	return ret;
}

static ssize_t read_iter_proxy(struct kiocb *iocb, struct iov_iter *to)
{
	ssize_t ret = 0;
	size_t append_count;

	if (ksu_rc_pos && (size_t)ksu_rc_pos < ksu_rc_len)
		goto append_ksu_rc;
	if ((size_t)ksu_rc_pos >= ksu_rc_len &&
	    (size_t)module_rc_pos < module_rc_len)
		goto append_module_rc;

	ret = orig_read_iter(iocb, to);
	if (ret != 0)
		return ret;
	if ((size_t)ksu_rc_pos >= ksu_rc_len &&
	    (size_t)module_rc_pos >= module_rc_len)
		return ret;

append_ksu_rc:
	if ((size_t)ksu_rc_pos < ksu_rc_len) {
		append_count = copy_to_iter(KERNEL_SU_RC + ksu_rc_pos,
					    ksu_rc_len - (size_t)ksu_rc_pos,
					    to);
		if (!append_count)
			return ret;
		ksu_rc_pos += append_count;
		ret += append_count;
	}

append_module_rc:
	if ((size_t)module_rc_pos < module_rc_len) {
		append_count =
			copy_to_iter(module_rc_buf + module_rc_pos,
				     module_rc_len - (size_t)module_rc_pos, to);
		if (!append_count)
			return ret;
		module_rc_pos += append_count;
		ret += append_count;
		if ((size_t)module_rc_pos == module_rc_len)
			free_module_rc();
	}
	return ret;
}

static bool is_init_rc(struct file *fp)
{
	char path[256];
	char *dpath;

	if (strcmp(current->comm, "init") != 0)
		return false;
	if (!d_is_reg(fp->f_path.dentry))
		return false;

	dpath = d_path(&fp->f_path, path, sizeof(path));
	if (IS_ERR(dpath))
		return false;

	return strcmp(dpath, "/system/etc/init/hw/init.rc") == 0;
}

void ksu_handle_init_rc_stat(struct file *file, struct kstat *stat)
{
	if (!file || !stat || !is_init_rc(file))
		return;

	load_module_rc_once();
	stat->size += ksu_rc_len + module_rc_len;
	pr_info("stat init.rc: adjusted size to %lld (static=%zu module=%zu)\n",
		stat->size, ksu_rc_len, module_rc_len);
}

void ksu_install_rc_hook(struct file *file)
{
	static bool rc_hooked;

	if (!file || !is_init_rc(file) || rc_hooked)
		return;

	rc_hooked = true;
	schedule_work(&stop_init_rc_hook_work);
	load_module_rc_once();

	pr_info("read init.rc, comm: %s, rc_count: %zu, module_rc: %zu\n",
		current->comm, ksu_rc_len, module_rc_len);

	memcpy(&fops_proxy, file->f_op, sizeof(fops_proxy));
	orig_read = file->f_op->read;
	if (orig_read)
		fops_proxy.read = read_proxy;
	orig_read_iter = file->f_op->read_iter;
	if (orig_read_iter)
		fops_proxy.read_iter = read_iter_proxy;
	file->f_op = &fops_proxy;
}

static unsigned int volumedown_pressed_count;
static unsigned int volumeup_pressed_count;

int ksu_handle_input_handle_event(unsigned int *type, unsigned int *code,
				  int *value)
{
	if (*type == EV_KEY && *code == KEY_VOLUMEDOWN && *value) {
		volumedown_pressed_count++;
		if (volumedown_pressed_count >= 3)
			ksu_stop_input_hook_runtime();
	}
	if (*type == EV_KEY && *code == KEY_VOLUMEUP && *value) {
		volumeup_pressed_count++;
		if (volumeup_pressed_count >= 3)
			ksu_stop_input_hook_runtime();
	}
	return 0;
}

bool ksu_is_fastbootd_requested(void)
{
	return !ksu_boot_completed && volumeup_pressed_count >= 3;
}

bool ksu_is_safe_mode(void)
{
	static bool safe_mode;

	if (safe_mode)
		return true;
	if (ksu_late_loaded)
		return false;

	ksu_stop_input_hook_runtime();
	if (volumedown_pressed_count >= 3) {
		pr_info("KEY_VOLUMEDOWN pressed >= 3 times, safe mode detected!\n");
		safe_mode = true;
		return true;
	}
	return false;
}

void ksu_stop_input_hook_runtime(void)
{
	static bool input_hook_stopped;

	if (input_hook_stopped)
		return;
	input_hook_stopped = true;
	schedule_work(&stop_input_hook_work);
}

void __init ksu_ksud_init(void)
{
	INIT_WORK(&stop_input_hook_work, do_stop_input_hook);
	INIT_WORK(&stop_init_rc_hook_work, do_stop_init_rc_hook);
	INIT_WORK(&stop_execve_hook_work, do_stop_execve_hook);
}

void __exit ksu_ksud_exit(void)
{
	if (module_rc_buf)
		free_module_rc();
}
