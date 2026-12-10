// SPDX-License-Identifier: GPL-2.0-only

/*
 * Copyright (C) 2017 The Chromium OS Authors <chromium-os-dev@chromium.org>
 *
 * This file is released under the GPLv2.
 */

#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/device-mapper.h>
#include <linux/init.h>
#include <linux/list.h>
#include <linux/moduleparam.h>

#define DM_MSG_PREFIX "init"
#define DM_MAX_DEVICES 256
#define DM_MAX_TARGETS 256
#define DM_MAX_STR_SIZE 4096
#define DM_MAX_WAITFOR 256

static char *create;
static char android_dm_create[DM_MAX_STR_SIZE] __initdata;

static char *waitfor[DM_MAX_WAITFOR];

/*
 * Format: dm-mod.create=<name>,<uuid>,<minor>,<flags>,<table>[,<table>+][;<name>,<uuid>,<minor>,<flags>,<table>[,<table>+]+]
 * Table format: <start_sector> <num_sectors> <target_type> <target_args>
 * Block devices to wait for to become available before setting up tables:
 * dm-mod.waitfor=<device1>[,..,<deviceN>]
 *
 * See Documentation/admin-guide/device-mapper/dm-init.rst for dm-mod.create="..." format
 * details.
 */

struct dm_device {
	struct dm_ioctl dmi;
	struct dm_target_spec *table[DM_MAX_TARGETS];
	char *target_args_array[DM_MAX_TARGETS];
	struct list_head list;
};

static const char * const dm_allowed_targets[] __initconst = {
	"android-verity",
	"crypt",
	"default-key",
	"delay",
	"linear",
	"snapshot-origin",
	"striped",
	"verity",
};

static int __init dm_verify_target_type(const char *target)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dm_allowed_targets); i++) {
		if (!strcmp(dm_allowed_targets[i], target))
			return 0;
	}
	return -EINVAL;
}

static void __init dm_setup_cleanup(struct list_head *devices)
{
	struct dm_device *dev, *tmp;
	unsigned int i;

	list_for_each_entry_safe(dev, tmp, devices, list) {
		list_del(&dev->list);
		for (i = 0; i < dev->dmi.target_count; i++) {
			kfree(dev->table[i]);
			kfree(dev->target_args_array[i]);
		}
		kfree(dev);
	}
}

/**
 * str_field_delimit - delimit a string based on a separator char.
 * @str: the pointer to the string to delimit.
 * @separator: char that delimits the field
 *
 * Find a @separator and replace it by '\0'.
 * Remove leading and trailing spaces.
 * Return the remainder string after the @separator.
 */
static char __init *str_field_delimit(char **str, char separator)
{
	char *s;

	/* TODO: add support for escaped characters */
	*str = skip_spaces(*str);
	s = strchr(*str, separator);
	/* Delimit the field and remove trailing spaces */
	if (s)
		*s = '\0';
	*str = strim(*str);
	return s ? ++s : NULL;
}

/**
 * dm_parse_table_entry - parse a table entry
 * @dev: device to store the parsed information.
 * @str: the pointer to a string with the format:
 *	<start_sector> <num_sectors> <target_type> <target_args>[, ...]
 *
 * Return the remainder string after the table entry, i.e, after the comma which
 * delimits the entry or NULL if reached the end of the string.
 */
static char __init *dm_parse_table_entry(struct dm_device *dev, char *str)
{
	const unsigned int n = dev->dmi.target_count - 1;
	struct dm_target_spec *sp;
	unsigned int i;
	/* fields:  */
	char *field[4];
	char *next;

	field[0] = str;
	/* Delimit first 3 fields that are separated by space */
	for (i = 0; i < ARRAY_SIZE(field) - 1; i++) {
		field[i + 1] = str_field_delimit(&field[i], ' ');
		if (!field[i + 1])
			return ERR_PTR(-EINVAL);
	}
	/* Delimit last field that can be terminated by comma */
	next = str_field_delimit(&field[i], ',');

	sp = kzalloc_obj(*sp);
	if (!sp)
		return ERR_PTR(-ENOMEM);
	dev->table[n] = sp;

	/* start_sector */
	if (kstrtoull(field[0], 0, &sp->sector_start))
		return ERR_PTR(-EINVAL);
	/* num_sector */
	if (kstrtoull(field[1], 0, &sp->length))
		return ERR_PTR(-EINVAL);
	/* target_type */
	strscpy(sp->target_type, field[2], sizeof(sp->target_type));
	if (dm_verify_target_type(sp->target_type)) {
		DMERR("invalid type \"%s\"", sp->target_type);
		return ERR_PTR(-EINVAL);
	}
	/* target_args */
	dev->target_args_array[n] = kstrndup(field[3], DM_MAX_STR_SIZE,
					     GFP_KERNEL);
	if (!dev->target_args_array[n])
		return ERR_PTR(-ENOMEM);

	return next;
}

/**
 * dm_parse_table - parse "dm-mod.create=" table field
 * @dev: device to store the parsed information.
 * @str: the pointer to a string with the format:
 *	<table>[,<table>+]
 */
static int __init dm_parse_table(struct dm_device *dev, char *str)
{
	char *table_entry = str;

	while (table_entry) {
		DMDEBUG("parsing table \"%s\"", str);
		if (++dev->dmi.target_count > DM_MAX_TARGETS) {
			DMERR("too many targets %u > %d",
			      dev->dmi.target_count, DM_MAX_TARGETS);
			return -EINVAL;
		}
		table_entry = dm_parse_table_entry(dev, table_entry);
		if (IS_ERR(table_entry)) {
			DMERR("couldn't parse table");
			return PTR_ERR(table_entry);
		}
	}

	return 0;
}

/**
 * dm_parse_device_entry - parse a device entry
 * @dev: device to store the parsed information.
 * @str: the pointer to a string with the format:
 *	name,uuid,minor,flags,table[; ...]
 *
 * Return the remainder string after the table entry, i.e, after the semi-colon
 * which delimits the entry or NULL if reached the end of the string.
 */
static char __init *dm_parse_device_entry(struct dm_device *dev, char *str)
{
	/* There are 5 fields: name,uuid,minor,flags,table; */
	char *field[5];
	unsigned int i;
	char *next;

	field[0] = str;
	/* Delimit first 4 fields that are separated by comma */
	for (i = 0; i < ARRAY_SIZE(field) - 1; i++) {
		field[i+1] = str_field_delimit(&field[i], ',');
		if (!field[i+1])
			return ERR_PTR(-EINVAL);
	}
	/* Delimit last field that can be delimited by semi-colon */
	next = str_field_delimit(&field[i], ';');

	/* name */
	strscpy(dev->dmi.name, field[0], sizeof(dev->dmi.name));
	/* uuid */
	strscpy(dev->dmi.uuid, field[1], sizeof(dev->dmi.uuid));
	/* minor */
	if (strlen(field[2])) {
		if (kstrtoull(field[2], 0, &dev->dmi.dev) ||
		    dev->dmi.dev >= (1 << MINORBITS))
			return ERR_PTR(-EINVAL);
		dev->dmi.dev = huge_encode_dev((dev_t)dev->dmi.dev);
		dev->dmi.flags |= DM_PERSISTENT_DEV_FLAG;
	}
	/* flags */
	if (!strcmp(field[3], "ro"))
		dev->dmi.flags |= DM_READONLY_FLAG;
	else if (strcmp(field[3], "rw"))
		return ERR_PTR(-EINVAL);
	/* table */
	if (dm_parse_table(dev, field[4]))
		return ERR_PTR(-EINVAL);

	return next;
}

/**
 * dm_parse_devices - parse "dm-mod.create=" argument
 * @devices: list of struct dm_device to store the parsed information.
 * @str: the pointer to a string with the format:
 *	<device>[;<device>+]
 */
static int __init dm_parse_devices(struct list_head *devices, char *str)
{
	unsigned long ndev = 0;
	struct dm_device *dev;
	char *device = str;

	DMDEBUG("parsing \"%s\"", str);
	while (device) {
		dev = kzalloc_obj(*dev);
		if (!dev)
			return -ENOMEM;
		list_add_tail(&dev->list, devices);

		if (++ndev > DM_MAX_DEVICES) {
			DMERR("too many devices %lu > %d",
			      ndev, DM_MAX_DEVICES);
			return -EINVAL;
		}

		device = dm_parse_device_entry(dev, device);
		if (IS_ERR(device)) {
			DMERR("couldn't parse device");
			return PTR_ERR(device);
		}
	}

	return 0;
}

static int __init dm_android_setup(char *str)
{
	if (!str || !*str)
		return 0;

	if (strlen(str) >= sizeof(android_dm_create)) {
		DMERR("dm= argument is too big. Limit is %d", DM_MAX_STR_SIZE);
		return 0;
	}

	strscpy(android_dm_create, str, sizeof(android_dm_create));
	return 1;
}
__setup("dm=", dm_android_setup);

static char __init *dm_android_next_token(char **cursor, const char *accept,
					  char *delim_out)
{
	char *start, *end;

	if (!cursor || !*cursor)
		return NULL;

	start = skip_spaces(*cursor);
	if (!*start) {
		*cursor = start;
		if (delim_out)
			*delim_out = '\0';
		return NULL;
	}

	end = strpbrk(start, accept);
	if (!end) {
		end = start + strlen(start);
		if (delim_out)
			*delim_out = '\0';
		*cursor = end;
	} else {
		if (delim_out)
			*delim_out = *end;
		*end = '\0';
		*cursor = end + 1;
	}

	return start;
}

static int __init dm_parse_android_devices(struct list_head *devices, char *str)
{
	unsigned long num_devices = 1;
	unsigned long i, j;
	char *cursor = str;
	char *tok;
	char delim = 0;

	cursor = skip_spaces(cursor);
	if (!*cursor)
		return -EINVAL;

	if (isdigit(*cursor)) {
		char *saved = cursor;
		char *endp;
		unsigned long parsed;

		tok = dm_android_next_token(&cursor, " ", &delim);
		if (!tok)
			return -EINVAL;
		parsed = simple_strtoul(tok, &endp, 10);
		if (*endp == '\0' && parsed > 0 && parsed <= DM_MAX_DEVICES) {
			num_devices = parsed;
		} else {
			/* Leading digit was part of device name, rewind. */
			if (delim)
				*(cursor - 1) = delim;
			cursor = saved;
		}
	}

	for (i = 0; i < num_devices; i++) {
		struct dm_device *dev;
		unsigned long num_targets = 1;
		char *name, *uuid, *mode;

		dev = kzalloc_obj(*dev);
		if (!dev)
			return -ENOMEM;
		list_add_tail(&dev->list, devices);

		name = dm_android_next_token(&cursor, " ", &delim);
		uuid = dm_android_next_token(&cursor, " ", &delim);
		mode = dm_android_next_token(&cursor, " ,", &delim);
		if (!name || !uuid || !mode)
			return -EINVAL;

		strscpy(dev->dmi.name, name, sizeof(dev->dmi.name));
		if (strcmp(uuid, "none"))
			strscpy(dev->dmi.uuid, uuid, sizeof(dev->dmi.uuid));

		dev->dmi.dev = huge_encode_dev((dev_t)i);
		dev->dmi.flags |= DM_PERSISTENT_DEV_FLAG;

		if (!strcmp(mode, "ro"))
			dev->dmi.flags |= DM_READONLY_FLAG;
		else if (strcmp(mode, "rw"))
			return -EINVAL;

		if (delim == ' ') {
			tok = dm_android_next_token(&cursor, ",", &delim);
			if (!tok || kstrtoul(tok, 10, &num_targets) ||
			    !num_targets || num_targets > DM_MAX_TARGETS)
				return -EINVAL;
		}

		for (j = 0; j < num_targets; j++) {
			struct dm_target_spec *sp;
			char *start_s, *len_s, *type_s, *params_s;

			start_s = dm_android_next_token(&cursor, " ", &delim);
			len_s = dm_android_next_token(&cursor, " ", &delim);
			type_s = dm_android_next_token(&cursor, " ", &delim);
			params_s = dm_android_next_token(&cursor, ",", &delim);
			if (!start_s || !len_s || !type_s || !params_s)
				return -EINVAL;

			sp = kzalloc_obj(*sp);
			if (!sp)
				return -ENOMEM;
			dev->table[j] = sp;
			dev->dmi.target_count++;

			if (kstrtoull(start_s, 0, &sp->sector_start))
				return -EINVAL;
			if (kstrtoull(len_s, 0, &sp->length))
				return -EINVAL;

			strscpy(sp->target_type, type_s,
				sizeof(sp->target_type));
			if (dm_verify_target_type(sp->target_type)) {
				DMERR("invalid type \"%s\"", sp->target_type);
				return -EINVAL;
			}

			dev->target_args_array[j] = kstrndup(params_s,
							     DM_MAX_STR_SIZE,
							     GFP_KERNEL);
			if (!dev->target_args_array[j])
				return -ENOMEM;
		}
	}

	return 0;
}

static void __init dm_wait_for_android_bdevs(struct list_head *devices)
{
	struct dm_device *dev;
	unsigned int i;

	list_for_each_entry(dev, devices, list) {
		for (i = 0; i < dev->dmi.target_count; i++) {
			char *args = kstrdup(dev->target_args_array[i],
					     GFP_KERNEL);
			char *p = args, *tok;

			if (!args)
				continue;

			while ((tok = strsep(&p, " \t")) != NULL) {
				unsigned int tries;
				dev_t bdev;

				if (!strncmp(tok, "PARTUUID=", 9) ||
				    !strncmp(tok, "PARTLABEL=", 10) ||
				    !strncmp(tok, "/dev/", 5)) {
					for (tries = 0; tries < 2000; tries++) {
						if (!early_lookup_bdev(tok, &bdev))
							break;
						fsleep(5000);
					}
					if (tries == 2000)
						DMWARN("timed out waiting for %s",
						       tok);
				}
			}
			kfree(args);
		}
	}
}

/**
 * dm_init_init - parse "dm-mod.create=" or "dm=" and configure drivers
 */
static int __init dm_init_init(void)
{
	struct dm_device *dev;
	LIST_HEAD(devices);
	bool android_dm = false;
	const char *arg;
	char *str;
	int i, r;

	if (create) {
		arg = create;
	} else if (android_dm_create[0]) {
		arg = android_dm_create;
		android_dm = true;
	} else {
		return 0;
	}

	if (strlen(arg) >= DM_MAX_STR_SIZE) {
		DMERR("Argument is too big. Limit is %d", DM_MAX_STR_SIZE);
		return -EINVAL;
	}
	str = kstrndup(arg, DM_MAX_STR_SIZE, GFP_KERNEL);
	if (!str)
		return -ENOMEM;

	if (android_dm)
		r = dm_parse_android_devices(&devices, str);
	else
		r = dm_parse_devices(&devices, str);
	if (r)
		goto out;

	DMINFO("waiting for all devices to be available before creating mapped devices");
	wait_for_device_probe();

	if (android_dm)
		dm_wait_for_android_bdevs(&devices);

	for (i = 0; i < ARRAY_SIZE(waitfor); i++) {
		if (waitfor[i]) {
			dev_t bdev;

			DMINFO("waiting for device %s ...", waitfor[i]);
			while (early_lookup_bdev(waitfor[i], &bdev))
				fsleep(5000);
		}
	}

	if (waitfor[0]) {
		wait_for_device_probe();
		DMINFO("all devices available");
	}

	list_for_each_entry(dev, &devices, list) {
		if (dm_early_create(&dev->dmi, dev->table,
				    dev->target_args_array))
			break;
	}
out:
	kfree(str);
	dm_setup_cleanup(&devices);
	return r;
}

late_initcall(dm_init_init);

module_param(create, charp, 0);
MODULE_PARM_DESC(create, "Create a mapped device in early boot");

module_param_array(waitfor, charp, NULL, 0);
MODULE_PARM_DESC(waitfor, "Devices to wait for before setting up tables");
