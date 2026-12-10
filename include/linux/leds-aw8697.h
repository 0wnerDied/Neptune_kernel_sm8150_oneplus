/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_LEDS_AW8697_H
#define _LINUX_LEDS_AW8697_H

#include <linux/kconfig.h>

struct device_node;

#if IS_REACHABLE(CONFIG_LEDS_AW8697_GUACAMOLE)
void aw8697_stop_vibration(struct device_node *np);
#else
static inline void aw8697_stop_vibration(struct device_node *np)
{
}
#endif

#endif /* _LINUX_LEDS_AW8697_H */
