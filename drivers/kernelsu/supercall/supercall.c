// SPDX-License-Identifier: GPL-2.0-only
#include <linux/anon_inodes.h>
#include <linux/err.h>
#include <linux/fdtable.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/ksu_hook.h>
#include <linux/pid.h>
#include <linux/slab.h>
#include <linux/syscalls.h>
#include <linux/uaccess.h>

#include "ksu_uapi/supercall.h"
#include "supercall/supercall.h"
#include "supercall/internal.h"
#include "arch.h"
#include "util.h"
#include "klog.h"

#define KSU_DRIVER_PERMISSION_SU_SESSION BIT(0)

struct ksu_driver_context {
	unsigned long permissions;
};

static int anon_ksu_release(struct inode *inode, struct file *filp)
{
	kfree(filp->private_data);
	pr_info("ksu fd released\n");
	return 0;
}

static long anon_ksu_ioctl(struct file *filp, unsigned int cmd,
			   unsigned long arg)
{
	return ksu_supercall_handle_ioctl(filp, cmd, (void __user *)arg);
}

static const struct file_operations anon_ksu_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = anon_ksu_ioctl,
	.compat_ioctl = anon_ksu_ioctl,
	.release = anon_ksu_release,
};

static int ksu_install_fd_with_permissions(unsigned int fd_flags,
					   unsigned long permissions)
{
	struct ksu_driver_context *context;
	struct file *filp;
	const char *name;
	int fd;

	context = kzalloc_obj(*context, GFP_KERNEL);
	if (!context)
		return -ENOMEM;

	context->permissions = permissions;
	name = (permissions & KSU_DRIVER_PERMISSION_SU_SESSION) ?
		       "[ksu_driver_su]" :
		       "[ksu_driver]";

	fd = get_unused_fd_flags(fd_flags);
	if (fd < 0) {
		pr_err("ksu_install_fd: failed to get unused fd\n");
		kfree(context);
		return fd;
	}

	filp = anon_inode_getfile(name, &anon_ksu_fops, context, O_RDWR);
	if (IS_ERR(filp)) {
		pr_err("ksu_install_fd: failed to create anon inode file\n");
		put_unused_fd(fd);
		kfree(context);
		return PTR_ERR(filp);
	}

	fd_install(fd, filp);
	pr_info("ksu fd installed: %d for pid %d\n", fd, current->pid);
	return fd;
}

int ksu_install_fd(void)
{
	return ksu_install_fd_with_permissions(O_CLOEXEC, 0);
}

int ksu_install_su_fd(void)
{
	return ksu_install_fd_with_permissions(O_CLOEXEC,
					       KSU_DRIVER_PERMISSION_SU_SESSION);
}

bool ksu_is_su_session_fd(const struct file *filp)
{
	const struct ksu_driver_context *context = filp->private_data;

	return context &&
	       (context->permissions & KSU_DRIVER_PERMISSION_SU_SESSION);
}

bool ksu_handle_sys_reboot(int magic1, int magic2, unsigned int cmd,
			   void __user **arg)
{
	int fd;

	(void)cmd;
	if (magic1 != (int)KSU_INSTALL_MAGIC1 ||
	    magic2 != (int)KSU_INSTALL_MAGIC2)
		return false;

	if (!arg || !*arg)
		return true;

	fd = ksu_install_fd();
	pr_info("[%d] install ksu fd: %d\n", current->pid, fd);
	if (copy_to_user((int __user *)*arg, &fd, sizeof(fd))) {
		pr_err("install ksu fd reply err\n");
		if (fd >= 0)
			ksu_close_fd(fd);
	}
	return true;
}

void __init ksu_supercalls_init(void)
{
	ksu_supercall_dump_commands();
}

void __exit ksu_supercalls_exit(void)
{
	ksu_supercall_cleanup_state();
}
