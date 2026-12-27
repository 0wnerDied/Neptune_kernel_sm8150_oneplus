/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __KSU_H_SUPERCALL
#define __KSU_H_SUPERCALL

#include <linux/fs.h>
#include <linux/types.h>
#include <linux/uaccess.h>

typedef int (*ksu_ioctl_handler_t)(void __user *arg);
typedef bool (*ksu_perm_check_t)(void);

struct ksu_ioctl_cmd_map {
	unsigned int cmd;
	const char *name;
	ksu_ioctl_handler_t handler;
	ksu_perm_check_t perm_check;
	bool allow_su_session;
};

int ksu_install_fd(void);
int ksu_install_su_fd(void);
bool ksu_is_su_session_fd(const struct file *filp);
bool ksu_handle_sys_reboot(int magic1, int magic2, unsigned int cmd,
			   void __user **arg);

void ksu_supercalls_init(void);
void ksu_supercalls_exit(void);
#endif
