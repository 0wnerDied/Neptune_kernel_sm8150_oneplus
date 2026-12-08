/* SPDX-License-Identifier: ISC */

#ifndef _WLAN_HDD_CTRL_H_
#define _WLAN_HDD_CTRL_H_

#include <linux/string.h>
#include <linux/types.h>

#define HDD_WLAN_CTRL_MAX_SIZE sizeof("OFF")

enum hdd_wlan_ctrl_command {
	HDD_WLAN_CTRL_INVALID,
	HDD_WLAN_CTRL_ON,
	HDD_WLAN_CTRL_OFF,
};

static inline enum hdd_wlan_ctrl_command
hdd_wlan_ctrl_parse(const char *buf, size_t count)
{
	if (!count || count > HDD_WLAN_CTRL_MAX_SIZE)
		return HDD_WLAN_CTRL_INVALID;

	/* Android writes a NUL terminator and shell tools append a newline. */
	if (buf[count - 1] == '\0' || buf[count - 1] == '\n')
		count--;

	if (count == sizeof("ON") - 1 && !memcmp(buf, "ON", count))
		return HDD_WLAN_CTRL_ON;

	if (count == sizeof("OFF") - 1 && !memcmp(buf, "OFF", count))
		return HDD_WLAN_CTRL_OFF;

	return HDD_WLAN_CTRL_INVALID;
}

#endif /* _WLAN_HDD_CTRL_H_ */
