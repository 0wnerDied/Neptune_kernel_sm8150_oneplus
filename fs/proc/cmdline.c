// SPDX-License-Identifier: GPL-2.0
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/initrd.h>
#include <linux/moduleparam.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include "internal.h"

static const char *proc_command_line __ro_after_init;

static const char *__init android_command_line(void)
{
	static const char normal[] __initconst = " androidboot.force_normal_boot=1";
	bool force = IS_ENABLED(CONFIG_PROC_CMDLINE_APPEND_ANDROID_FORCE_NORMAL_BOOT);
	char *line __free(kfree) = NULL;
	char *arg, *name, *value;
	bool found = false;

#ifdef CONFIG_INITRAMFS_IGNORE_SKIP_FLAG
	if (initramfs_uses_android_root())
		return saved_command_line;
#endif
	if (IS_BUILTIN(CONFIG_ONEPLUS_BOOT_MODE) &&
	    get_boot_mode() == MSM_BOOT_MODE__RECOVERY)
		force = false;

	line = kmalloc(saved_command_line_len + sizeof(normal), GFP_KERNEL);
	if (!line)
		return saved_command_line;
	memcpy(line, saved_command_line, saved_command_line_len + 1);

	arg = skip_spaces(line);
	while (*arg) {
		char *next = next_arg(arg, &name, &value);
		bool stop = !value && !strcmp(name, "--");
		/* Keep the literal independent of boot image flag patches. */
		bool skip = !value && parameqn(name, "skip_", 5) &&
			    !strcmp(name + 5, "initramfs");

		if (parameq(name, "androidboot.force_normal_boot") ||
		    (value && !strcmp(value, "recovery") &&
		     (parameq(name, "androidboot.mode") || parameq(name, "oplusboot.mode"))))
			force = false;

		/* next_arg() terminates names, values and quoted arguments. */
		memcpy(arg, saved_command_line + (arg - line), next - arg);
		if (stop)
			break;
		if (skip) {
			found = true;
			if (IS_ENABLED(CONFIG_INITRAMFS_IGNORE_SKIP_FLAG))
				memcpy(name, "want", 4);
		}
		arg = next;
	}

	if (!found)
		return saved_command_line;
	if (force) {
		/* Keep the new kernel parameter before the init argument separator. */
		if (*arg)
			arg--;
		memmove(arg + sizeof(normal) - 1, arg, strlen(arg) + 1);
		memcpy(arg, normal, sizeof(normal) - 1);
	}
	return no_free_ptr(line);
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

	proc_command_line = saved_command_line;
	if (IS_ENABLED(CONFIG_INITRAMFS_IGNORE_SKIP_FLAG) ||
	    IS_ENABLED(CONFIG_PROC_CMDLINE_APPEND_ANDROID_FORCE_NORMAL_BOOT))
		proc_command_line = android_command_line();

	pde = proc_create_single("cmdline", 0, NULL, cmdline_proc_show);
	if (!pde) {
		if (proc_command_line != saved_command_line)
			kfree(proc_command_line);
		return -ENOMEM;
	}
	pde_make_permanent(pde);
	pde->size = strlen(proc_command_line) + 1;
	return 0;
}
fs_initcall(proc_cmdline_init);
