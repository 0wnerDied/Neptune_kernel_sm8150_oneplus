// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus Houston and Control Center compatibility driver.
 */
#define pr_fmt(fmt) "oneplus-houston: " fmt

#include <linux/cleanup.h>
#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/ioctl.h>
#include <linux/kstrtox.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/miscdevice.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/proc_fs.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/sched/cputime.h>
#include <linux/sched/task.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>

#ifdef MODULE_PARAM_PREFIX
#undef MODULE_PARAM_PREFIX
#endif
#define MODULE_PARAM_PREFIX "houston."

#define HT_CTL_NODE		"ht_ctl"
#define CC_CTL_NODE		"cc_ctl"
#define CC_CTL_VERSION		"2.0"

#define HT_IOC_MAGIC		'k'
#define HT_IOC_SCHEDSTAT	_IOWR(HT_IOC_MAGIC, 1, u64)

#define CC_IOC_MAGIC		'c'

#define BRAIN_CONFIG_MAX	128

static int ais_enable;
module_param(ais_enable, int, 0664);

static int ht_enable;
module_param(ht_enable, int, 0664);

static int perf_ready = -1;
module_param(perf_ready, int, 0664);

static int sample_rate_ms = 3000;
module_param(sample_rate_ms, int, 0664);

static bool fps_boost_enable = true;
module_param(fps_boost_enable, bool, 0664);

static int log_lv = 1;
module_param(log_lv, int, 0664);

static bool cpuload_query;
module_param(cpuload_query, bool, 0664);

static bool bat_query;
module_param(bat_query, bool, 0664);

static bool cpufreq_hispeed_enable;
module_param(cpufreq_hispeed_enable, bool, 0664);

static bool ddrfreq_hispeed_enable;
module_param(ddrfreq_hispeed_enable, bool, 0664);

static int houston_noop_set(const char *val, const struct kernel_param *kp)
{
	return 0;
}

static int houston_zero_get(char *buffer, const struct kernel_param *kp)
{
	return sysfs_emit(buffer, "0\n");
}

static const struct kernel_param_ops houston_writeonly_ops = {
	.set = houston_noop_set,
};

static const struct kernel_param_ops houston_rw_zero_ops = {
	.set = houston_noop_set,
	.get = houston_zero_get,
};

static const struct kernel_param_ops houston_ro_zero_ops = {
	.get = houston_zero_get,
};

module_param_cb(fps_boost, &houston_writeonly_ops, NULL, 0220);
module_param_cb(fps_data_sync, &houston_writeonly_ops, NULL, 0220);
module_param_cb(reset, &houston_rw_zero_ops, NULL, 0664);
module_param_cb(ht_registed, &houston_ro_zero_ops, NULL, 0444);

static DEFINE_MUTEX(brain_lock);
static int brain_enable;
static char brain_config[BRAIN_CONFIG_MAX];

static int ht_ctl_show(struct seq_file *m, void *v)
{
	seq_puts(m, "\n");
	return 0;
}

static int ht_ctl_open(struct inode *inode, struct file *file)
{
	return single_open(file, ht_ctl_show, NULL);
}

static __poll_t ht_ctl_poll(struct file *file, poll_table *wait)
{
	return EPOLLIN | EPOLLRDNORM;
}

static long ht_ctl_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *argp = (void __user *)arg;

	if (cmd == HT_IOC_SCHEDSTAT) {
		struct task_struct *task;
		u64 pid_val;
		u64 exec_ns = 0;

		if (copy_from_user(&pid_val, argp, sizeof(pid_val)))
			return -EFAULT;

		if (pid_val <= INT_MAX) {
			rcu_read_lock();
			task = find_task_by_vpid((pid_t)pid_val);
			if (task) {
				get_task_struct(task);
				rcu_read_unlock();
				exec_ns = task_sched_runtime(task);
				put_task_struct(task);
			} else {
				rcu_read_unlock();
			}
		}

		if (copy_to_user(argp, &exec_ns, sizeof(exec_ns)))
			return -EFAULT;
		return 0;
	}

	if (_IOC_TYPE(cmd) != HT_IOC_MAGIC)
		return -ENOTTY;

	if ((_IOC_DIR(cmd) & _IOC_READ) && argp) {
		size_t size = _IOC_SIZE(cmd);

		if (size > 0 && size <= PAGE_SIZE && clear_user(argp, size))
			return -EFAULT;
	}

	return 0;
}

static const struct file_operations ht_ctl_fops = {
	.owner = THIS_MODULE,
	.open = ht_ctl_open,
	.release = single_release,
	.read = seq_read,
	.llseek = seq_lseek,
	.poll = ht_ctl_poll,
	.unlocked_ioctl = ht_ctl_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice ht_ctl_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = HT_CTL_NODE,
	.fops = &ht_ctl_fops,
};

static int cc_ctl_show(struct seq_file *m, void *v)
{
	seq_printf(m, "control center version: %s\n", CC_CTL_VERSION);
	return 0;
}

static int cc_ctl_open(struct inode *inode, struct file *file)
{
	return single_open(file, cc_ctl_show, NULL);
}

static long cc_ctl_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	if (_IOC_TYPE(cmd) != CC_IOC_MAGIC)
		return -ENOTTY;

	return 0;
}

static const struct file_operations cc_ctl_fops = {
	.owner = THIS_MODULE,
	.open = cc_ctl_open,
	.release = single_release,
	.read = seq_read,
	.llseek = seq_lseek,
	.unlocked_ioctl = cc_ctl_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice cc_ctl_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = CC_CTL_NODE,
	.fops = &cc_ctl_fops,
};

static int brain_enable_show(struct seq_file *m, void *v)
{
	guard(mutex)(&brain_lock);
	seq_printf(m, "%d\n", brain_enable);
	return 0;
}

static int brain_enable_open(struct inode *inode, struct file *file)
{
	return single_open(file, brain_enable_show, NULL);
}

static ssize_t brain_enable_write(struct file *file, const char __user *buf,
				  size_t count, loff_t *pos)
{
	int val;
	int ret;

	if (!count)
		return 0;

	ret = kstrtoint_from_user(buf, count, 0, &val);
	if (ret)
		return ret;

	guard(mutex)(&brain_lock);
	brain_enable = val ? 1 : 0;
	return count;
}

static const struct proc_ops brain_enable_proc_ops = {
	.proc_open = brain_enable_open,
	.proc_read = seq_read,
	.proc_write = brain_enable_write,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static int brain_config_show(struct seq_file *m, void *v)
{
	guard(mutex)(&brain_lock);
	seq_printf(m, "%s\n", brain_config);
	return 0;
}

static int brain_config_open(struct inode *inode, struct file *file)
{
	return single_open(file, brain_config_show, NULL);
}

static ssize_t brain_config_write(struct file *file, const char __user *buf,
				  size_t count, loff_t *pos)
{
	size_t len;

	if (!count)
		return 0;

	len = min_t(size_t, count, sizeof(brain_config) - 1);

	guard(mutex)(&brain_lock);
	if (copy_from_user(brain_config, buf, len))
		return -EFAULT;
	brain_config[len] = '\0';
	strim(brain_config);
	return count;
}

static const struct proc_ops brain_config_proc_ops = {
	.proc_open = brain_config_open,
	.proc_read = seq_read,
	.proc_write = brain_config_write,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static int brain_zero_show(struct seq_file *m, void *v)
{
	seq_puts(m, "0\n");
	return 0;
}

static int brain_stub_open(struct inode *inode, struct file *file)
{
	return single_open(file, brain_zero_show, NULL);
}

static ssize_t brain_stub_write(struct file *file, const char __user *buf,
				size_t count, loff_t *pos)
{
	return count;
}

static const struct proc_ops brain_stub_proc_ops = {
	.proc_open = brain_stub_open,
	.proc_read = seq_read,
	.proc_write = brain_stub_write,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static int cc_ctl_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, cc_ctl_show, NULL);
}

static const struct proc_ops cc_ctl_proc_ops = {
	.proc_open = cc_ctl_proc_open,
	.proc_read = seq_read,
	.proc_write = brain_stub_write,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static void __init oneplus_houston_init_procfs(void)
{
	struct proc_dir_entry *dir;

	dir = proc_mkdir("oneplus_brain_service", NULL);
	if (dir) {
		proc_create("enable", 0664, dir, &brain_enable_proc_ops);
		proc_create_single("status", 0444, dir, brain_zero_show);
		proc_create("config", 0664, dir, &brain_config_proc_ops);
		proc_create("fps_data", 0664, dir, &brain_stub_proc_ops);
		proc_create("notify", 0664, dir, &brain_stub_proc_ops);
	}

	proc_create_single("ht_report", 0444, NULL, ht_ctl_show);
	proc_create(CC_CTL_NODE, 0660, NULL, &cc_ctl_proc_ops);
}

static int __init oneplus_houston_init(void)
{
	int ret;

	ret = misc_register(&ht_ctl_miscdev);
	if (ret) {
		pr_err("failed to register %s: %d\n", HT_CTL_NODE, ret);
		return ret;
	}

	ret = misc_register(&cc_ctl_miscdev);
	if (ret) {
		pr_err("failed to register %s: %d\n", CC_CTL_NODE, ret);
		misc_deregister(&ht_ctl_miscdev);
		return ret;
	}

	oneplus_houston_init_procfs();
	return 0;
}
device_initcall(oneplus_houston_init);
