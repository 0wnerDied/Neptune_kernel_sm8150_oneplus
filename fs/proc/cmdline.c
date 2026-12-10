// SPDX-License-Identifier: GPL-2.0
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <asm/setup.h>
#include "internal.h"

#if defined(CONFIG_INITRAMFS_IGNORE_SKIP_FLAG) || \
    defined(CONFIG_PROC_CMDLINE_APPEND_ANDROID_FORCE_NORMAL_BOOT)
#define INITRAMFS_STR_FIND "skip_initramf"
#endif

#ifdef CONFIG_INITRAMFS_IGNORE_SKIP_FLAG
#define INITRAMFS_STR_REPLACE "want_initramf"
#define INITRAMFS_STR_LEN (sizeof(INITRAMFS_STR_FIND) - 1)
#endif

#ifdef CONFIG_PROC_CMDLINE_APPEND_ANDROID_FORCE_NORMAL_BOOT
#define ANDROID_FORCE_NORMAL_BOOT_STR "androidboot.force_normal_boot=1"
#endif

static char proc_command_line[COMMAND_LINE_SIZE] __ro_after_init;

static void __init proc_command_line_init(void)
{
#ifdef CONFIG_INITRAMFS_IGNORE_SKIP_FLAG
	char *offset_addr;
#endif
#ifdef CONFIG_PROC_CMDLINE_APPEND_ANDROID_FORCE_NORMAL_BOOT
	char *proc_command_line_tail;
#endif

#ifdef CONFIG_INITRAMFS_IGNORE_SKIP_FLAG
	offset_addr = strstr(proc_command_line, INITRAMFS_STR_FIND);
	if (offset_addr)
		memcpy(offset_addr, INITRAMFS_STR_REPLACE, INITRAMFS_STR_LEN);
#endif

#ifdef CONFIG_PROC_CMDLINE_APPEND_ANDROID_FORCE_NORMAL_BOOT
	if (strstr(saved_command_line, INITRAMFS_STR_FIND) &&
	    !strstr(saved_command_line, "oplusboot.mode=recovery") &&
	    !strstr(saved_command_line, "androidboot.mode=recovery")) {
		size_t cur_len = strlen(proc_command_line);

		if (cur_len + 1 + sizeof(ANDROID_FORCE_NORMAL_BOOT_STR) <=
		    sizeof(proc_command_line)) {
			proc_command_line_tail = proc_command_line + cur_len;
			memcpy(proc_command_line_tail, " ", 1);
			memcpy(proc_command_line_tail + 1,
			       ANDROID_FORCE_NORMAL_BOOT_STR,
			       sizeof(ANDROID_FORCE_NORMAL_BOOT_STR));
		}
	}
#endif
}

static int cmdline_proc_show(struct seq_file *m, void *v)
{
	seq_puts(m, proc_command_line);
	seq_putc(m, '\n');
	return 0;
}

static int __init proc_cmdline_init(void)
{
	struct proc_dir_entry *pde;

	strscpy(proc_command_line, saved_command_line,
		sizeof(proc_command_line));
	proc_command_line_init();

	pde = proc_create_single("cmdline", 0, NULL, cmdline_proc_show);
	pde_make_permanent(pde);
	pde->size = strlen(proc_command_line) + 1;
	return 0;
}
fs_initcall(proc_cmdline_init);
