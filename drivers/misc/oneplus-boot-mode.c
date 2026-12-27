// SPDX-License-Identifier: GPL-2.0-only
#define pr_fmt(fmt) "oneplus-boot-mode: " fmt

#include <linux/array_size.h>
#include <linux/cache.h>
#include <linux/export.h>
#include <linux/init.h>
#include <linux/kstrtox.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/printk.h>
#include <linux/string.h>

static enum oem_boot_mode boot_mode __ro_after_init = MSM_BOOT_MODE__NORMAL;
static int oem_project __ro_after_init;
static int second_board_absent __ro_after_init;
static bool factory_mode_present __ro_after_init;

struct oneplus_factory_mode {
	const char *name;
	enum oem_boot_mode mode;
};

static const struct oneplus_factory_mode factory_modes[] __initconst = {
	{ "ftm_at", MSM_BOOT_MODE__FACTORY },
	{ "factory2", MSM_BOOT_MODE__FACTORY },
	{ "ftm_rf", MSM_BOOT_MODE__RF },
	{ "ftmrf", MSM_BOOT_MODE__RF },
	{ "ftm_wlan", MSM_BOOT_MODE__WLAN },
	{ "ftmwifi", MSM_BOOT_MODE__WLAN },
	{ "ftm_mos", MSM_BOOT_MODE__MOS },
	{ "ftmmos", MSM_BOOT_MODE__MOS },
	{ "ftm_recovery", MSM_BOOT_MODE__RECOVERY },
	{ "ftmrecovery", MSM_BOOT_MODE__RECOVERY },
	{ "ftm_aging", MSM_BOOT_MODE__AGING },
	{ "ftmaging", MSM_BOOT_MODE__AGING },
};

enum oem_boot_mode get_boot_mode(void)
{
	return boot_mode;
}
EXPORT_SYMBOL(get_boot_mode);

int get_oem_project(void)
{
	return oem_project;
}
EXPORT_SYMBOL(get_oem_project);

int get_second_board_absent(void)
{
	return second_board_absent;
}
EXPORT_SYMBOL(get_second_board_absent);

bool oneplus_is_ftm_boot(void)
{
	return factory_mode_present;
}

static int __init oneplus_factory_mode_setup(char *value)
{
	unsigned int i;

	if (!value || !*value || !strcmp(value, "normal") || !strcmp(value, "0"))
		return 1;

	for (i = 0; i < ARRAY_SIZE(factory_modes); i++) {
		if (strstarts(value, factory_modes[i].name)) {
			factory_mode_present = true;
			boot_mode = factory_modes[i].mode;
			break;
		}
	}

	return 1;
}
__setup("androidboot.ftm_mode=", oneplus_factory_mode_setup);

static int __init oneplus_oplus_factory_mode_setup(char *value)
{
	return oneplus_factory_mode_setup(value);
}
__setup("oplusboot.ftm_mode=", oneplus_oplus_factory_mode_setup);

static int __init oneplus_oplus_ftm_mode_setup(char *value)
{
	return oneplus_factory_mode_setup(value);
}
__setup("oplus_ftm_mode=", oneplus_oplus_ftm_mode_setup);

static int __init oneplus_boot_mode_setup(char *value)
{
	if (!factory_mode_present) {
		if (strstarts(value, "recovery"))
			boot_mode = MSM_BOOT_MODE__RECOVERY;
		else if (strstarts(value, "charger"))
			boot_mode = MSM_BOOT_MODE__CHARGE;
	}

	return 1;
}
__setup("androidboot.mode=", oneplus_boot_mode_setup);

static int __init oneplus_oplus_boot_mode_setup(char *value)
{
	return oneplus_boot_mode_setup(value);
}
__setup("oplusboot.mode=", oneplus_oplus_boot_mode_setup);

static int __init oneplus_project_setup(char *value)
{
	int id;

	if (!kstrtoint(value, 0, &id))
		oem_project = id;

	return 1;
}
__setup("androidboot.project_name=", oneplus_project_setup);

static int __init oneplus_prjname_setup(char *value)
{
	return oneplus_project_setup(value);
}
__setup("androidboot.prjname=", oneplus_prjname_setup);

static int __init oneplus_oplus_prjname_setup(char *value)
{
	return oneplus_project_setup(value);
}
__setup("oplusboot.prjname=", oneplus_oplus_prjname_setup);

static int __init oneplus_second_board_setup(char *value)
{
	int absent;

	if (!kstrtoint(value, 0, &absent))
		second_board_absent = absent;

	return 1;
}
__setup("androidboot.sec_bd_abs=", oneplus_second_board_setup);

static int __init oneplus_boot_mode_init(void)
{
	pr_info("mode=%u project=%d second_board_absent=%d\n",
		boot_mode, oem_project, second_board_absent);

	return 0;
}
arch_initcall(oneplus_boot_mode_init);
