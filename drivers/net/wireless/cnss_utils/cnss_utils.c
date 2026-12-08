// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2017, 2020 The Linux Foundation. All rights reserved. */

#include <linux/atomic.h>
#include <linux/etherdevice.h>
#include <linux/export.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <net/cnss_utils.h>

#define CNSS_MAX_CHANNELS	157
#define CNSS_MAX_MAC_ADDRS	4

struct cnss_wlan_mac_addrs {
	u8 addrs[CNSS_MAX_MAC_ADDRS][ETH_ALEN];
	u32 count;
};

static DEFINE_MUTEX(unsafe_channel_lock);
static u16 unsafe_channels[CNSS_MAX_CHANNELS];
static u16 unsafe_channel_count;

static DEFINE_SPINLOCK(dfs_nol_lock);
static void *dfs_nol;
static u16 dfs_nol_len;

static atomic_t driver_load_count = ATOMIC_INIT(0);
static enum cnss_utils_cc_src cc_source = CNSS_UTILS_SOURCE_CORE;

static DEFINE_MUTEX(mac_address_lock);
static struct cnss_wlan_mac_addrs provisioned_macs;
static struct cnss_wlan_mac_addrs derived_macs;

int cnss_utils_set_wlan_unsafe_channel(struct device *dev,
				       u16 *channels, u16 count)
{
	if (!channels || count > ARRAY_SIZE(unsafe_channels))
		return -EINVAL;

	mutex_lock(&unsafe_channel_lock);
	memcpy(unsafe_channels, channels, count * sizeof(*channels));
	unsafe_channel_count = count;
	mutex_unlock(&unsafe_channel_lock);

	return 0;
}
EXPORT_SYMBOL(cnss_utils_set_wlan_unsafe_channel);

int cnss_utils_get_wlan_unsafe_channel(struct device *dev,
				       u16 *channels, u16 *count, u16 len)
{
	size_t bytes;

	if (!channels || !count)
		return -EINVAL;

	mutex_lock(&unsafe_channel_lock);
	bytes = unsafe_channel_count * sizeof(*channels);
	if (len < bytes) {
		mutex_unlock(&unsafe_channel_lock);
		return -ENOMEM;
	}

	memcpy(channels, unsafe_channels, bytes);
	*count = unsafe_channel_count;
	mutex_unlock(&unsafe_channel_lock);

	return 0;
}
EXPORT_SYMBOL(cnss_utils_get_wlan_unsafe_channel);

int cnss_utils_wlan_set_dfs_nol(struct device *dev, const void *info, u16 len)
{
	void *new_nol, *old_nol;

	if (!info || !len)
		return -EINVAL;

	new_nol = kmemdup(info, len, GFP_ATOMIC);
	if (!new_nol)
		return -ENOMEM;

	spin_lock_bh(&dfs_nol_lock);
	old_nol = dfs_nol;
	dfs_nol = new_nol;
	dfs_nol_len = len;
	spin_unlock_bh(&dfs_nol_lock);
	kfree(old_nol);

	return 0;
}
EXPORT_SYMBOL(cnss_utils_wlan_set_dfs_nol);

int cnss_utils_wlan_get_dfs_nol(struct device *dev, void *info, u16 len)
{
	if (!info || !len)
		return -EINVAL;

	spin_lock_bh(&dfs_nol_lock);
	if (!dfs_nol_len) {
		spin_unlock_bh(&dfs_nol_lock);
		return -ENOENT;
	}

	len = min(len, dfs_nol_len);
	memcpy(info, dfs_nol, len);
	spin_unlock_bh(&dfs_nol_lock);

	return len;
}
EXPORT_SYMBOL(cnss_utils_wlan_get_dfs_nol);

void cnss_utils_increment_driver_load_cnt(struct device *dev)
{
	atomic_inc(&driver_load_count);
}
EXPORT_SYMBOL(cnss_utils_increment_driver_load_cnt);

int cnss_utils_get_driver_load_cnt(struct device *dev)
{
	return atomic_read(&driver_load_count);
}
EXPORT_SYMBOL(cnss_utils_get_driver_load_cnt);

static int cnss_utils_set_macs(struct cnss_wlan_mac_addrs *entry, const u8 *macs,
			       u32 len)
{
	if (!macs || !len || len % ETH_ALEN || len > sizeof(entry->addrs))
		return -EINVAL;

	mutex_lock(&mac_address_lock);
	if (!entry->count) {
		memcpy(entry->addrs, macs, len);
		/* Readers retain the published address array. */
		smp_store_release(&entry->count, len / ETH_ALEN);
	}
	mutex_unlock(&mac_address_lock);

	return 0;
}

static u8 *cnss_utils_get_macs(struct cnss_wlan_mac_addrs *entry, u32 *count)
{
	if (!count)
		return NULL;

	/* Pair with cnss_utils_set_macs() before exposing the address array. */
	*count = smp_load_acquire(&entry->count);
	if (!*count)
		return NULL;

	return entry->addrs[0];
}

int cnss_utils_set_wlan_mac_address(const u8 *macs, u32 len)
{
	return cnss_utils_set_macs(&provisioned_macs, macs, len);
}
EXPORT_SYMBOL(cnss_utils_set_wlan_mac_address);

u8 *cnss_utils_get_wlan_mac_address(struct device *dev, u32 *count)
{
	return cnss_utils_get_macs(&provisioned_macs, count);
}
EXPORT_SYMBOL(cnss_utils_get_wlan_mac_address);

int cnss_utils_set_wlan_derived_mac_address(const u8 *macs, u32 len)
{
	return cnss_utils_set_macs(&derived_macs, macs, len);
}
EXPORT_SYMBOL(cnss_utils_set_wlan_derived_mac_address);

u8 *cnss_utils_get_wlan_derived_mac_address(struct device *dev, u32 *count)
{
	return cnss_utils_get_macs(&derived_macs, count);
}
EXPORT_SYMBOL(cnss_utils_get_wlan_derived_mac_address);

void cnss_utils_set_cc_source(struct device *dev, enum cnss_utils_cc_src source)
{
	WRITE_ONCE(cc_source, source);
}
EXPORT_SYMBOL(cnss_utils_set_cc_source);

enum cnss_utils_cc_src cnss_utils_get_cc_source(struct device *dev)
{
	return READ_ONCE(cc_source);
}
EXPORT_SYMBOL(cnss_utils_get_cc_source);
