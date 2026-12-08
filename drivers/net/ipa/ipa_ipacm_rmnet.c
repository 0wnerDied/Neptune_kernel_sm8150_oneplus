// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2014-2020, The Linux Foundation. All rights reserved. */

#include <linux/bits.h>
#include <linux/if_rmnet.h>
#include <linux/kstrtox.h>
#include <linux/netdevice.h>
#include <linux/rcupdate.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <net/net_namespace.h>
#include <uapi/linux/qcom-ipa-ipacm.h>

#include "ipa.h"
#include "ipa_ipacm_rmnet.h"

#define IPA_IPACM_RMNET_HEADER_PREFIX	"dmux_hdr_v4_"
#define IPA_IPACM_RMNET_METADATA_MASK	GENMASK(31, 24)
#define IPA_IPACM_RMNET_METADATA_SHIFT	24

static bool ipa_ipacm_rmnet_mux(struct ipa *ipa, const char *name, u8 *mux_id)
{
	const struct net_device *modem = READ_ONCE(ipa->modem_netdev);
	const struct net_device *dev;

	if (!modem)
		return false;
	guard(rcu)();
	dev = dev_get_by_name_rcu(&init_net, name);
	return rmnet_vnd_get_mux_id(dev, modem, mux_id);
}

int ipa_ipacm_rmnet_query(struct ipa *ipa, struct ipa_ipacm_query_interface *query)
{
	u8 mux_id;

	if (!ipa_ipacm_rmnet_mux(ipa, query->name, &mux_id))
		return -ENOENT;
	query->tx_count = 2;
	query->rx_count = 2;
	query->exception_pipe = IPA_IPACM_AP_WAN_CONSUMER;
	return 0;
}

int ipa_ipacm_rmnet_props(struct ipa *ipa, const struct ipa_ipacm_query_props *query,
			 void __user *arg, bool tx)
{
	union {
		struct ipa_ipacm_tx_prop tx[2];
		struct ipa_ipacm_rx_prop rx[2];
	} props = {};
	size_t size;
	u8 mux_id;
	unsigned int i;

	if (!ipa_ipacm_rmnet_mux(ipa, query->name, &mux_id))
		return -ENOENT;
	if (query->count != 2)
		return -EINVAL;
	for (i = 0; i < query->count; i++) {
		if (tx) {
			props.tx[i].ip = i;
			props.tx[i].dst_pipe = IPA_IPACM_AP_WAN_CONSUMER;
			snprintf(props.tx[i].header, sizeof(props.tx[i].header),
				 IPA_IPACM_RMNET_HEADER_PREFIX "%u", mux_id);
		} else {
			props.rx[i].ip = i;
			props.rx[i].src_pipe = IPA_IPACM_AP_WAN_PRODUCER;
			props.rx[i].attrib.attrib_mask = IPA_IPACM_FILTER_METADATA;
			props.rx[i].attrib.metadata = (u32)mux_id << IPA_IPACM_RMNET_METADATA_SHIFT;
			props.rx[i].attrib.metadata_mask = IPA_IPACM_RMNET_METADATA_MASK;
		}
	}
	size = tx ? sizeof(props.tx) : sizeof(props.rx);
	return copy_to_user(arg, &props, size) ? -EFAULT : 0;
}

int ipa_ipacm_rmnet_header(struct ipa *ipa, const char *name, struct ipa_ipacm_header *header)
{
	const struct net_device *modem = READ_ONCE(ipa->modem_netdev);
	struct net_device *dev;
	size_t prefix_len;
	u8 mux_id;

	prefix_len = str_has_prefix(name, IPA_IPACM_RMNET_HEADER_PREFIX);
	if (!modem || !prefix_len || kstrtou8(name + prefix_len, 10, &mux_id))
		return -ENOENT;
	guard(rcu)();
	for_each_netdev_rcu(&init_net, dev) {
		u8 current_mux;

		if (!rmnet_vnd_get_mux_id(dev, modem, &current_mux) || current_mux != mux_id)
			continue;
		*header = (struct ipa_ipacm_header) { .length = sizeof(struct rmnet_map_header) };
		strscpy(header->name, name);
		header->data[offsetof(struct rmnet_map_header, mux_id)] = mux_id;
		return 0;
	}
	return -ENOENT;
}
