/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/* Copyright (c) 2013-2020, The Linux Foundation. All rights reserved. */
#ifndef __UAPI_QCOM_IPA_IPACM_NAT_H__
#define __UAPI_QCOM_IPA_IPACM_NAT_H__

#include <linux/qcom-ipa-ipacm.h>

#define IPA_IPACM_NAT_ALLOC		22
#define IPA_IPACM_NAT_INIT		23
#define IPA_IPACM_NAT_DMA		24
#define IPA_IPACM_IPV6CT_INIT		25
#define IPA_IPACM_NAT_DELETE		26
#define IPA_IPACM_NAT_GET_OFFSET	28
#define IPA_IPACM_NAT_MODIFY_PDN	51
#define IPA_IPACM_NAT_ALLOC_TABLE	52
#define IPA_IPACM_IPV6CT_ALLOC_TABLE	53
#define IPA_IPACM_NAT_DEL_TABLE		54
#define IPA_IPACM_IPV6CT_DEL_TABLE	55

struct ipa_ipacm_nat_alloc {
	char name[IPA_IPACM_NAME_MAX];
	__aligned_u64 size;
	__aligned_s64 offset;
};

struct ipa_ipacm_nat_alloc32 {
	char name[IPA_IPACM_NAME_MAX];
	__u32 size;
	__s32 offset;
};

struct ipa_ipacm_table_alloc {
	__aligned_u64 size;
	__aligned_s64 offset;
};

struct ipa_ipacm_table_alloc32 {
	__u32 size;
	__s32 offset;
};

struct ipa_ipacm_nat_init {
	__u8 table_index;
	__u32 rules_offset;
	__u32 rules_expansion_offset;
	__u32 index_offset;
	__u32 index_expansion_offset;
	__u16 base_entries;
	__u16 expansion_entries;
	__u32 public_ip;
	__u8 mem_type;
	__u8 focus_change;
};

struct ipa_ipacm_ipv6ct_init {
	__u32 base_table_offset;
	__u32 expn_table_offset;
	__u16 table_entries;
	__u16 expn_table_entries;
	__u8 table_index;
};

struct ipa_ipacm_nat_delete {
	__u8 table_index;
	__u32 public_ip;
};

struct ipa_ipacm_table_del {
	__u8 table_index;
	__u8 mem_type;
};

struct ipa_ipacm_nat_dma_op {
	__u8 table_index;
	__u8 base_addr;
	__u32 offset;
	__u16 data;
};

struct ipa_ipacm_nat_dma_batch {
	__u8 count;
	__u8 mem_type;
	struct ipa_ipacm_nat_dma_op ops[];
};

struct ipa_ipacm_nat_pdn_entry {
	__u8 pdn_index;
	__u32 public_ip;
	__u32 src_metadata;
	__u32 dst_metadata;
};

#endif /* __UAPI_QCOM_IPA_IPACM_NAT_H__ */
