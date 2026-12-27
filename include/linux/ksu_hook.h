/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_KSU_HOOK_H
#define _LINUX_KSU_HOOK_H

#include <linux/fs.h>
#include <linux/jump_label.h>
#include <linux/stat.h>
#include <linux/types.h>

struct filename;
struct ksu_sulog_pending_event;

#ifdef CONFIG_KSU
extern struct static_key_true ksu_input_hook_key;
extern struct static_key_true ksu_init_rc_hook_key;
extern bool ksu_su_compat_enabled;

bool ksu_handle_sys_reboot(int magic1, int magic2, unsigned int cmd,
			   void __user **arg);
int ksu_handle_setresuid(uid_t old_uid, uid_t new_uid);
int ksu_handle_input_handle_event(unsigned int *type, unsigned int *code,
				  int *value);
void ksu_handle_init_rc_stat(struct file *file, struct kstat *stat);
void ksu_install_rc_hook(struct file *file);

bool ksu_handle_faccessat_hook(int dfd, const char __user *filename_user,
			       int mode, int flags, int *out_ret);
bool ksu_handle_statx_hook(int dfd, struct filename *filename, int flags,
			   struct kstat *stat, u32 request_mask, int *out_ret);
int ksu_handle_execveat_pre(int *fd, struct filename **filename_ptr,
			    const void __user *argv_user,
			    const void __user *envp_user,
			    const void __user **new_envp_user,
			    int *flags, struct filename **ksu_owned_fn,
			    int *ksu_tmp_fd, bool *ksu_is_su_exec,
			    struct ksu_sulog_pending_event **sulog_pending);
void ksu_handle_execveat_post(int retval, struct filename *ksu_owned_fn,
			      int ksu_tmp_fd, bool ksu_is_su_exec,
			      struct ksu_sulog_pending_event *sulog_pending);
#endif /* CONFIG_KSU */

#endif /* _LINUX_KSU_HOOK_H */
