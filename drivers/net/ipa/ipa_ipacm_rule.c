// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2013-2020, The Linux Foundation. All rights reserved. */

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/swab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <uapi/linux/qcom-ipa-ipacm.h>

#include "ipa_ipacm_rule.h"

#define IPA_ATTR_TOS		BIT(0)
#define IPA_ATTR_PROTOCOL	BIT(1)
#define IPA_ATTR_SRC_ADDR	BIT(2)
#define IPA_ATTR_DST_ADDR	BIT(3)
#define IPA_ATTR_SRC_RANGE	BIT(4)
#define IPA_ATTR_DST_RANGE	BIT(5)
#define IPA_ATTR_TYPE		BIT(6)
#define IPA_ATTR_CODE		BIT(7)
#define IPA_ATTR_SPI		BIT(8)
#define IPA_ATTR_SRC_PORT	BIT(9)
#define IPA_ATTR_DST_PORT	BIT(10)
#define IPA_ATTR_TC		BIT(11)
#define IPA_ATTR_FLOW		BIT(12)
#define IPA_ATTR_NEXT_HDR	BIT(13)
#define IPA_ATTR_FRAG		BIT(15)
#define IPA_ATTR_TOS_MASK	BIT(16)
#define IPA_ATTR_SRC_ETH	BIT(17)
#define IPA_ATTR_DST_ETH	BIT(18)
#define IPA_ATTR_SRC_8023	BIT(19)
#define IPA_ATTR_DST_8023	BIT(20)
#define IPA_ATTR_ETHER_TYPE	BIT(21)
#define IPA_ATTR_TCP_SYN	BIT(23)
#define IPA_ATTR_VLAN_ID	BIT(28)
#define IPA_ATTR_SRC_8021Q	BIT(29)
#define IPA_ATTR_DST_8021Q	BIT(30)
#define IPA_ATTR_EXT_MTU	BIT(2)
#define IPA_ATTR_EXT_NEXT_HDR	BIT(4)

#define IPA_ATTR_COMMON	(IPA_ATTR_SRC_ADDR | IPA_ATTR_DST_ADDR |		\
			 IPA_ATTR_SRC_RANGE | IPA_ATTR_DST_RANGE |	\
			 IPA_ATTR_TYPE | IPA_ATTR_CODE | IPA_ATTR_SPI |	\
			 IPA_ATTR_SRC_PORT | IPA_ATTR_DST_PORT |	\
			 IPA_IPACM_FILTER_METADATA | IPA_ATTR_FRAG |	\
			 IPA_ATTR_TOS_MASK | IPA_ATTR_SRC_ETH |		\
			 IPA_ATTR_DST_ETH | IPA_ATTR_SRC_8023 |		\
			 IPA_ATTR_DST_8023 | IPA_ATTR_ETHER_TYPE |	\
			 IPA_ATTR_TCP_SYN | IPA_ATTR_VLAN_ID |		\
			 IPA_ATTR_SRC_8021Q | IPA_ATTR_DST_8021Q)

/* IPA 4.1 rule equation order. */
enum ipa_ipacm_eq_bit {
	IPA_EQ_TOS,
	IPA_EQ_PROTOCOL,
	IPA_EQ_TC,
	IPA_EQ_MASK128,
	IPA_EQ_MASK32 = IPA_EQ_MASK128 + 2,
	IPA_EQ_IHL_MASK32 = IPA_EQ_MASK32 + 2,
	IPA_EQ_METADATA = IPA_EQ_IHL_MASK32 + 2,
	IPA_EQ_IHL_RANGE16,
	IPA_EQ_IHL_EQ32 = IPA_EQ_IHL_RANGE16 + 2,
	IPA_EQ_IHL_EQ16,
	IPA_EQ_FLOW,
	IPA_EQ_FRAG,
};

static_assert(sizeof(struct ipa_ipacm_rule_attrib) == 148);
static_assert(sizeof(struct ipa_ipacm_rule_eq) == 184);
static_assert(sizeof(struct ipa_ipacm_generate_filter_eq) == 336);

struct ipa_ipacm_attr_mask32 {
	u32 flag;
	struct ipa_ipacm_mask32 eq;
};

static int ipa_ipacm_rule_mask32(u32 mask, const struct ipa_ipacm_attr_mask32 *match,
				size_t count, struct ipa_ipacm_mask32 *dst, u8 *used)
{
	size_t i;

	for (i = 0; i < count; i++) {
		struct ipa_ipacm_mask32 *rule;

		if (!(mask & match[i].flag))
			continue;
		if (*used == 2)
			return -ENOSPC;

		rule = &dst[(*used)++];
		rule->offset = match[i].eq.offset;
		rule->mask = match[i].eq.mask;
		rule->value = match[i].eq.value;
	}

	return 0;
}

static int ipa_ipacm_rule_ihl(u32 ip, const struct ipa_ipacm_rule_attrib *attr,
			     struct ipa_ipacm_rule_eq *eq)
{
	const struct ipa_ipacm_attr_mask32 mask32[] = {
		{ IPA_ATTR_TCP_SYN, { 12, 0x20000, 0x20000 } },
		{ IPA_ATTR_TYPE, { 0, 0xff, attr->type } },
		{ IPA_ATTR_CODE, { 1, 0xff, attr->code } },
		{ IPA_ATTR_SPI, { 0, U32_MAX, attr->spi } },
	};
	const struct ipa_ipacm_range16 ranges[] = {
		{ ip == IPA_IPACM_IPV4 ? -126 : -124, 0, attr->payload_length },
		{ 0, attr->src_port_lo, attr->src_port_hi },
		{ 2, attr->dst_port_lo, attr->dst_port_hi },
		{ 0, attr->src_port, attr->src_port },
		{ 2, attr->dst_port, attr->dst_port },
	};
	const bool enable[] = {
		attr->ext_attrib_mask & IPA_ATTR_EXT_MTU,
		attr->attrib_mask & IPA_ATTR_SRC_RANGE,
		attr->attrib_mask & IPA_ATTR_DST_RANGE,
		attr->attrib_mask & IPA_ATTR_SRC_PORT,
		attr->attrib_mask & IPA_ATTR_DST_PORT,
	};
	int ret;
	unsigned int i;

	ret = ipa_ipacm_rule_mask32(attr->attrib_mask, mask32, ARRAY_SIZE(mask32),
				    eq->ihl_mask32, &eq->ihl_mask32_count);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(ranges); i++) {
		struct ipa_ipacm_range16 *range;

		if (!enable[i])
			continue;
		if (ranges[i].high < ranges[i].low)
			return -EINVAL;
		if (eq->range_count == ARRAY_SIZE(eq->range))
			return -ENOSPC;

		range = &eq->range[eq->range_count++];
		range->offset = ranges[i].offset;
		range->low = ranges[i].low;
		range->high = ranges[i].high;
	}

	return 0;
}

static int ipa_ipacm_rule_mac(const struct ipa_ipacm_rule_attrib *attr,
			     struct ipa_ipacm_rule_eq *eq)
{
	const struct {
		u32 flag;
		s8 offset;
		bool source;
	} matches[] = {
		{ IPA_ATTR_DST_ETH, -14 },
		{ IPA_ATTR_SRC_ETH, -8, true },
		{ IPA_ATTR_DST_8023, -22 },
		{ IPA_ATTR_SRC_8023, -16, true },
		{ IPA_ATTR_DST_8021Q, -18 },
		{ IPA_ATTR_SRC_8021Q, -10, true },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(matches); i++) {
		struct ipa_ipacm_mask128 *match;
		const u8 *addr;
		const u8 *mask;
		int j;

		if (!(attr->attrib_mask & matches[i].flag))
			continue;
		if (eq->mask128_count == ARRAY_SIZE(eq->mask128))
			return -ENOSPC;

		addr = matches[i].source ? attr->src_mac_addr : attr->dst_mac_addr;
		mask = matches[i].source ? attr->src_mac_addr_mask : attr->dst_mac_addr_mask;

		match = &eq->mask128[eq->mask128_count++];
		match->offset = matches[i].offset;
		for (j = 0; j < ETH_ALEN; j++) {
			match->mask[15 - j] = mask[j];
			match->value[15 - j] = addr[j];
		}
	}

	return 0;
}

static void ipa_ipacm_rule_v6_addr(struct ipa_ipacm_rule_eq *eq, s8 offset,
				  const u32 *mask, const u32 *addr, bool legacy)
{
	struct ipa_ipacm_mask128 *match = &eq->mask128[eq->mask128_count++];
	int i;

	match->offset = offset;
	for (i = 0; i < 4; i++) {
		/* The modem ioctl preserves the legacy IPv6 word order. */
		int word = legacy ? i : 3 - i;

		put_unaligned_le32(mask[word], match->mask + sizeof(u32) * i);
		put_unaligned_le32(addr[word], match->value + sizeof(u32) * i);
	}
}

static int ipa_ipacm_rule_v6(const struct ipa_ipacm_rule_attrib *attr,
			    struct ipa_ipacm_rule_eq *eq, bool legacy)
{
	u32 mask = attr->attrib_mask;

	eq->protocol_present = !!(mask & IPA_ATTR_NEXT_HDR);
	eq->protocol = attr->u.v6.next_hdr;
	eq->tc_present = !!(mask & IPA_ATTR_TC);
	eq->tc = attr->u.v6.tc;
	eq->flow_present = !!(mask & IPA_ATTR_FLOW);
	eq->flow = attr->u.v6.flow_label;

	if (mask & IPA_ATTR_SRC_ADDR)
		ipa_ipacm_rule_v6_addr(eq, 8, attr->u.v6.src_addr_mask,
				      attr->u.v6.src_addr, legacy);
	if (mask & IPA_ATTR_DST_ADDR)
		ipa_ipacm_rule_v6_addr(eq, 24, attr->u.v6.dst_addr_mask,
				      attr->u.v6.dst_addr, legacy);

	if (mask & IPA_ATTR_TOS_MASK) {
		struct ipa_ipacm_mask128 *match;

		if (eq->mask128_count == ARRAY_SIZE(eq->mask128))
			return -ENOSPC;
		match = &eq->mask128[eq->mask128_count++];
		put_unaligned_le32((u32)attr->tos_mask << 20, match->mask + 12);
		put_unaligned_le32((u32)attr->tos_value << 20, match->value + 12);
	}

	return ipa_ipacm_rule_mac(attr, eq);
}

static u16 ipa_ipacm_rule_bitmap(const struct ipa_ipacm_rule_eq *eq)
{
	u16 bitmap = 0;
	unsigned int i;

	if (eq->tos_present)
		bitmap |= BIT(IPA_EQ_TOS);
	if (eq->protocol_present)
		bitmap |= BIT(IPA_EQ_PROTOCOL);
	if (eq->tc_present)
		bitmap |= BIT(IPA_EQ_TC);
	for (i = 0; i < eq->mask128_count; i++)
		bitmap |= BIT(IPA_EQ_MASK128 + i);
	for (i = 0; i < eq->mask32_count; i++)
		bitmap |= BIT(IPA_EQ_MASK32 + i);
	for (i = 0; i < eq->ihl_mask32_count; i++)
		bitmap |= BIT(IPA_EQ_IHL_MASK32 + i);
	if (eq->metadata_present)
		bitmap |= BIT(IPA_EQ_METADATA);
	for (i = 0; i < eq->range_count; i++)
		bitmap |= BIT(IPA_EQ_IHL_RANGE16 + i);
	if (eq->ihl_eq32_present)
		bitmap |= BIT(IPA_EQ_IHL_EQ32);
	if (eq->ihl_eq16_present)
		bitmap |= BIT(IPA_EQ_IHL_EQ16);
	if (eq->flow_present)
		bitmap |= BIT(IPA_EQ_FLOW);
	if (eq->frag_present)
		bitmap |= BIT(IPA_EQ_FRAG);

	return bitmap;
}

int ipa_ipacm_rule_eq(u32 ip, const struct ipa_ipacm_rule_attrib *attr,
		     struct ipa_ipacm_rule_eq *eq, bool legacy)
{
	const struct ipa_ipacm_attr_mask32 mask32[] = {
		{ IPA_ATTR_TOS_MASK, { 0, (u32)attr->tos_mask << 16,
				       (u32)attr->tos_value << 16 } },
		{ IPA_ATTR_SRC_ADDR, { 12, attr->u.v4.src_addr_mask,
				       attr->u.v4.src_addr } },
		{ IPA_ATTR_DST_ADDR, { 16, attr->u.v4.dst_addr_mask,
				       attr->u.v4.dst_addr } },
		{ IPA_ATTR_ETHER_TYPE, { -2, 0xffff0000,
					 (u32)swab16(attr->ether_type) << 16 } },
		{ IPA_ATTR_VLAN_ID, { -6, 0xffff0fff,
				      0x81000000 | (attr->vlan_id & 0xfff) } },
	};
	u32 mask = attr->attrib_mask;
	u32 ext = attr->ext_attrib_mask;
	int ret;

	if (ip >= IPA_IPACM_FAMILY_COUNT)
		return -EINVAL;
	if (ext & ~(IPA_ATTR_EXT_MTU | IPA_ATTR_EXT_NEXT_HDR) ||
	    mask & ~(IPA_ATTR_COMMON |
		     (ip == IPA_IPACM_IPV4 ? IPA_ATTR_TOS | IPA_ATTR_PROTOCOL :
					    IPA_ATTR_TC | IPA_ATTR_FLOW | IPA_ATTR_NEXT_HDR)))
		return -EOPNOTSUPP;
	if (ext & IPA_ATTR_EXT_NEXT_HDR)
		return -EOPNOTSUPP;

	memset(eq, 0, sizeof(*eq));
	if (ip == IPA_IPACM_IPV4) {
		eq->tos_present = !!(mask & IPA_ATTR_TOS);
		eq->tos = attr->u.v4.tos;
		eq->protocol_present = !!(mask & IPA_ATTR_PROTOCOL);
		eq->protocol = attr->u.v4.protocol;

		ret = ipa_ipacm_rule_mac(attr, eq);
	} else {
		mask &= ~(IPA_ATTR_SRC_ADDR | IPA_ATTR_DST_ADDR | IPA_ATTR_TOS_MASK);
		ret = ipa_ipacm_rule_v6(attr, eq, legacy);
	}
	if (ret)
		return ret;

	ret = ipa_ipacm_rule_mask32(mask, mask32, ARRAY_SIZE(mask32),
				    eq->mask32, &eq->mask32_count);
	if (ret)
		return ret;
	ret = ipa_ipacm_rule_ihl(ip, attr, eq);
	if (ret)
		return ret;

	eq->metadata_present = !!(mask & IPA_IPACM_FILTER_METADATA);
	eq->metadata.mask = attr->metadata_mask;
	eq->metadata.value = attr->metadata;
	eq->frag_present = !!(mask & IPA_ATTR_FRAG);
	eq->bitmap = ipa_ipacm_rule_bitmap(eq);
	if (!eq->bitmap) {
		/* Hardware represents an unconditional match with a zero mask. */
		eq->mask32_count = 1;
		eq->bitmap = BIT(IPA_EQ_MASK32);
	}

	return 0;
}

static u8 *ipa_ipacm_rule_mask32_write(u8 *data,
				      const struct ipa_ipacm_mask32 *match)
{
	put_unaligned_le32(match->mask, data);
	put_unaligned_le32(match->value, data + sizeof(u32));

	return data + 2 * sizeof(u32);
}

int ipa_ipacm_rule_write(const struct ipa_ipacm_rule_eq *eq, u8 *body)
{
	unsigned int extras;
	u8 *extra = body;
	u8 *data;
	int i;

	if (eq->mask128_count > ARRAY_SIZE(eq->mask128) ||
	    eq->mask32_count > ARRAY_SIZE(eq->mask32) ||
	    eq->ihl_mask32_count > ARRAY_SIZE(eq->ihl_mask32) ||
	    eq->range_count > ARRAY_SIZE(eq->range) ||
	    !eq->bitmap || eq->bitmap != ipa_ipacm_rule_bitmap(eq))
		return -EINVAL;

	extras = !!eq->tos_present + !!eq->protocol_present + !!eq->tc_present +
		 eq->mask128_count + eq->mask32_count + eq->ihl_mask32_count +
		 eq->range_count + !!eq->ihl_eq32_present + !!eq->ihl_eq16_present;
	data = body + ALIGN(extras, sizeof(u64));

	if (eq->tos_present)
		*extra++ = eq->tos;
	if (eq->protocol_present)
		*extra++ = eq->protocol;
	if (eq->tc_present)
		*extra++ = eq->tc;

	for (i = 0; i < eq->mask128_count; i++) {
		const struct ipa_ipacm_mask128 *match = &eq->mask128[i];

		*extra++ = match->offset;
		memcpy(data, match->mask, 8);
		memcpy(data + 8, match->value, 8);
		memcpy(data + 16, match->mask + 8, 8);
		memcpy(data + 24, match->value + 8, 8);
		data += 32;
	}

	for (i = 0; i < eq->mask32_count; i++) {
		*extra++ = eq->mask32[i].offset;
		data = ipa_ipacm_rule_mask32_write(data, &eq->mask32[i]);
	}
	for (i = 0; i < eq->ihl_mask32_count; i++) {
		*extra++ = eq->ihl_mask32[i].offset;
		data = ipa_ipacm_rule_mask32_write(data, &eq->ihl_mask32[i]);
	}
	if (eq->metadata_present)
		data = ipa_ipacm_rule_mask32_write(data, &eq->metadata);

	for (i = 0; i < eq->range_count; i++) {
		const struct ipa_ipacm_range16 *match = &eq->range[i];

		if (match->high < match->low)
			return -EINVAL;
		*extra++ = match->offset;
		put_unaligned_le16(match->high, data);
		put_unaligned_le16(match->low, data + sizeof(u16));
		data += sizeof(u32);
	}

	if (eq->ihl_eq32_present) {
		*extra++ = eq->ihl_eq32.offset;
		put_unaligned_le32(eq->ihl_eq32.value, data);
		data += sizeof(u32);
	}
	if (eq->ihl_eq16_present) {
		*extra++ = eq->ihl_eq16.offset;
		put_unaligned_le32(eq->ihl_eq16.value, data);
		data += sizeof(u32);
	}
	if (eq->flow_present) {
		put_unaligned_le32(eq->flow & 0xfffff, data);
		data += sizeof(u32);
	}

	return ALIGN(data - body, sizeof(u64));
}

int ipa_ipacm_generate_filter_eq(void __user *arg)
{
	struct ipa_ipacm_generate_filter_eq request;
	int ret;

	if (copy_from_user(&request, arg, sizeof(request)))
		return -EFAULT;
	ret = ipa_ipacm_rule_eq(request.ip, &request.attrib, &request.eq, true);
	if (ret)
		return ret;

	return copy_to_user(arg, &request, sizeof(request)) ? -EFAULT : 0;
}
