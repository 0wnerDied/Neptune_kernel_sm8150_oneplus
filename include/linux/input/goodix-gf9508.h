/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_INPUT_GOODIX_GF9508_H
#define _LINUX_INPUT_GOODIX_GF9508_H

#include <linux/err.h>
#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct device;
struct gf9508;

#if IS_ENABLED(CONFIG_INPUT_GOODIX_GF9508)
struct gf9508 *devm_gf9508_get(struct device *dev);
void gf9508_report_touch(struct gf9508 *sensor, bool down);
#else
static inline struct gf9508 *devm_gf9508_get(struct device *dev)
{
	return ERR_PTR(-EOPNOTSUPP);
}

static inline void gf9508_report_touch(struct gf9508 *sensor, bool down) {}
#endif

#endif
