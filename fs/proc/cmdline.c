// SPDX-License-Identifier: GPL-2.0
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <asm/setup.h>
#include "internal.h"

static char proc_command_line[COMMAND_LINE_SIZE] __ro_after_init;

static void __init cmdline_patch_flag(char *cmd, size_t max_len,
				      const char *flag, const char *val)
{
	size_t flag_len, val_len, old_len, tail_len, cur_len;
	char *start, *end;

	start = strstr(cmd, flag);
	if (!start)
		return;

	flag_len = strlen(flag);
	val_len = strlen(val);
	end = start + flag_len + strcspn(start + flag_len, " ");
	old_len = end - (start + flag_len);
	tail_len = strlen(end);
	cur_len = strlen(cmd);

	if (cur_len - old_len + val_len >= max_len)
		return;

	memmove(start + flag_len + val_len, end, tail_len + 1);
	memcpy(start + flag_len, val, val_len);
}

static void __init cmdline_patch_verifiedboot(char *cmd, size_t max_len)
{
	cmdline_patch_flag(cmd, max_len, "androidboot.flash.locked=", "1");
	if (strstr(saved_command_line, "project_name=18857") ||
	    strstr(saved_command_line, "project_name=18821"))
		cmdline_patch_flag(cmd, max_len,
				   "androidboot.verifiedbootstate=", "green");
	cmdline_patch_flag(cmd, max_len, "androidboot.veritymode=", "enforcing");
	cmdline_patch_flag(cmd, max_len,
			   "androidboot.vbmeta.device_state=", "locked");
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
	cmdline_patch_verifiedboot(proc_command_line,
				   sizeof(proc_command_line));

	pde = proc_create_single("cmdline", 0, NULL, cmdline_proc_show);
	pde_make_permanent(pde);
	pde->size = strlen(proc_command_line) + 1;
	return 0;
}
fs_initcall(proc_cmdline_init);
