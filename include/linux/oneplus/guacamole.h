/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ONEPLUS_GUACAMOLE_H
#define _LINUX_ONEPLUS_GUACAMOLE_H

struct device_node;

int guacamole_sm8150_revision(void);
int guacamole_select_iommus(struct device_node *parent);

#endif
