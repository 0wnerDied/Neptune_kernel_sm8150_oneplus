/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_POWER_ONEPLUS_DASH_H
#define _LINUX_POWER_ONEPLUS_DASH_H

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

#if IS_REACHABLE(CONFIG_CHARGER_ONEPLUS_DASH)
bool oneplus_dash_is_active(void);
bool oneplus_dash_is_starting(void);
int oneplus_dash_set_cool_down(int level);
#else
static inline bool oneplus_dash_is_active(void)
{
	return false;
}

static inline bool oneplus_dash_is_starting(void)
{
	return false;
}

static inline int oneplus_dash_set_cool_down(int level)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* _LINUX_POWER_ONEPLUS_DASH_H */
