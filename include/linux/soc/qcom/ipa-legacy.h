/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __QCOM_IPA_LEGACY_H__
#define __QCOM_IPA_LEGACY_H__

#include <linux/types.h>

struct device;

struct ipa_legacy_wlan_header {
	const u8 *data;
	u8 len;
	u8 dst_mac_offset;
	u32 type;
};

struct ipa_legacy_wlan_iface {
	const char *name;
	struct ipa_legacy_wlan_header headers[2];
	u32 alt_dst_pipe;
	bool metadata_valid;
	__be32 metadata;
	__be32 metadata_mask;
};

int ipa_legacy_wlan_event(struct device *ipa_dev, u8 type, const void *data, u16 len);
int ipa_legacy_wlan_register(struct device *ipa_dev, const struct ipa_legacy_wlan_iface *iface);
int ipa_legacy_wlan_unregister(struct device *ipa_dev, const char *name);

#endif /* __QCOM_IPA_LEGACY_H__ */
