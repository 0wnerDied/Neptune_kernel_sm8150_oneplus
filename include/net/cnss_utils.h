/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2017, 2020 The Linux Foundation. All rights reserved. */

#ifndef _CNSS_UTILS_H_
#define _CNSS_UTILS_H_

#include <linux/types.h>

struct device;

enum cnss_utils_cc_src {
	CNSS_UTILS_SOURCE_CORE,
	CNSS_UTILS_SOURCE_11D,
	CNSS_UTILS_SOURCE_USER,
};

int cnss_utils_set_wlan_unsafe_channel(struct device *dev,
				       u16 *channels, u16 count);
int cnss_utils_get_wlan_unsafe_channel(struct device *dev,
				       u16 *channels, u16 *count, u16 len);
int cnss_utils_wlan_set_dfs_nol(struct device *dev, const void *info, u16 len);
int cnss_utils_wlan_get_dfs_nol(struct device *dev, void *info, u16 len);
int cnss_utils_get_driver_load_cnt(struct device *dev);
void cnss_utils_increment_driver_load_cnt(struct device *dev);
int cnss_utils_set_wlan_mac_address(const u8 *macs, u32 len);
u8 *cnss_utils_get_wlan_mac_address(struct device *dev, u32 *count);
int cnss_utils_set_wlan_derived_mac_address(const u8 *macs, u32 len);
u8 *cnss_utils_get_wlan_derived_mac_address(struct device *dev, u32 *count);
void cnss_utils_set_cc_source(struct device *dev, enum cnss_utils_cc_src source);
enum cnss_utils_cc_src cnss_utils_get_cc_source(struct device *dev);

#endif /* _CNSS_UTILS_H_ */
