/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ONEPLUS_GUACAMOLE_H
#define _LINUX_ONEPLUS_GUACAMOLE_H

#include <linux/of.h>

static inline bool oneplus_sm8150_machine(void)
{
	/* Older Guacamole DTBs predate the family compatible. */
	return of_machine_is_compatible("oneplus,sm8150") ||
	       of_machine_is_compatible("oneplus,guacamole");
}

int guacamole_sm8150_revision(void);
int guacamole_select_iommus(struct device_node *parent);
int guacamole_select_tbus(struct device_node *parent);

#endif
