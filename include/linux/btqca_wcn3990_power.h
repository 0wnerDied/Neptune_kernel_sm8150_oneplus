/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __BTQCA_WCN3990_POWER_H
#define __BTQCA_WCN3990_POWER_H

#include <linux/kconfig.h>
#include <linux/regulator/consumer.h>
#include <linux/types.h>

struct device_node;

#if IS_REACHABLE(CONFIG_BT_QCA_WCN3990_POWER)
bool qca_wcn3990_is_powered(struct device_node *np);
int qca_wcn3990_rail_hpm_get(struct regulator *reg);
int qca_wcn3990_rail_hpm_put(struct regulator *reg);
#else
static inline bool qca_wcn3990_is_powered(struct device_node *np)
{
	return false;
}

static inline int qca_wcn3990_rail_hpm_get(struct regulator *reg)
{
	if (!reg)
		return 0;

	return regulator_set_mode(reg, REGULATOR_MODE_NORMAL);
}

static inline int qca_wcn3990_rail_hpm_put(struct regulator *reg)
{
	if (!reg)
		return 0;

	return regulator_set_mode(reg, REGULATOR_MODE_IDLE);
}
#endif

#endif
