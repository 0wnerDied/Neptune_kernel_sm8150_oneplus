/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __BTQCA_WCN3990_POWER_H
#define __BTQCA_WCN3990_POWER_H

#include <linux/kconfig.h>
#include <linux/types.h>

struct device_node;

#if IS_REACHABLE(CONFIG_BT_QCA_WCN3990_POWER)
bool qca_wcn3990_is_powered(struct device_node *np);
#else
static inline bool qca_wcn3990_is_powered(struct device_node *np)
{
	return false;
}
#endif

#endif
