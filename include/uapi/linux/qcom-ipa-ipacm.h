/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/* Copyright (c) 2013-2020, The Linux Foundation. All rights reserved. */
#ifndef __UAPI_QCOM_IPA_IPACM_H__
#define __UAPI_QCOM_IPA_IPACM_H__

#include <linux/if_ether.h>
#include <linux/ioctl.h>
#include <linux/types.h>

#define IPA_IPACM_IOCTL_MAGIC		0xcf
#define IPA_IPACM_ADD_HEADER		0
#define IPA_IPACM_DEL_HEADER		1
#define IPA_IPACM_ADD_ROUTE		2
#define IPA_IPACM_DEL_ROUTE		3
#define IPA_IPACM_ADD_FILTER		4
#define IPA_IPACM_DEL_FILTER		5
#define IPA_IPACM_COMMIT_HEADER		_IO(IPA_IPACM_IOCTL_MAGIC, 6)
#define IPA_IPACM_RESET_HEADER		_IO(IPA_IPACM_IOCTL_MAGIC, 7)
#define IPA_IPACM_COMMIT_ROUTE		_IOW(IPA_IPACM_IOCTL_MAGIC, 8, __u32)
#define IPA_IPACM_RESET_ROUTE		_IOW(IPA_IPACM_IOCTL_MAGIC, 9, __u32)
#define IPA_IPACM_COMMIT_FILTER		_IOW(IPA_IPACM_IOCTL_MAGIC, 10, __u32)
#define IPA_IPACM_RESET_FILTER		_IOW(IPA_IPACM_IOCTL_MAGIC, 11, __u32)
#define IPA_IPACM_GET_ROUTE_TABLE	13
#define IPA_IPACM_PUT_ROUTE_TABLE	_IOW(IPA_IPACM_IOCTL_MAGIC, 14, __u32)
#define IPA_IPACM_COPY_HEADER		15
#define IPA_IPACM_QUERY_INTERFACE	16
#define IPA_IPACM_QUERY_TX		17
#define IPA_IPACM_QUERY_RX		18
#define IPA_IPACM_GET_HEADER		19
#define IPA_IPACM_PUT_HEADER		_IOW(IPA_IPACM_IOCTL_MAGIC, 20, __u32)
#define IPA_IPACM_RM_ADD_DEPENDENCY	_IOWR(IPA_IPACM_IOCTL_MAGIC, 29, \
					      struct ipa_ioc_rm_dependency)
#define IPA_IPACM_RM_DEL_DEPENDENCY	_IOWR(IPA_IPACM_IOCTL_MAGIC, 30, \
					      struct ipa_ioc_rm_dependency)
#define IPA_IPACM_GENERATE_FILTER_EQ	31
#define IPA_IPACM_QUERY_EXT		32
#define IPA_IPACM_QUERY_ENDPOINT	_IOR(IPA_IPACM_IOCTL_MAGIC, 33, __u32)
#define IPA_IPACM_QUERY_ROUTE_INDEX	34
#define IPA_IPACM_WRITE_QMAPID		35
#define IPA_IPACM_MODIFY_FILTER		36
#define IPA_IPACM_ADD_PROC_CTX		40
#define IPA_IPACM_DEL_PROC_CTX		41
#define IPA_IPACM_MODIFY_ROUTE		42
#define IPA_IPACM_ADD_FILTER_AFTER	44
#define IPA_IPACM_GET_HW_VERSION	45
#define IPA_IPACM_CLEANUP		_IO(IPA_IPACM_IOCTL_MAGIC, 56)
#define IPA_IPACM_QUERY_WLAN_CLIENT	_IO(IPA_IPACM_IOCTL_MAGIC, 57)
#define IPA_IPACM_NAME_MAX		32
#define IPA_IPACM_HEADER_MAX		128
#define IPA_IPACM_FILTER_METADATA	(1U << 14)

enum ipa_ipacm_client {
	IPA_IPACM_WLAN_PRODUCER = 10,
	IPA_IPACM_WLAN_CONSUMER = 11,
	IPA_IPACM_WLAN2_CONSUMER = 13,
	IPA_IPACM_WLAN3_CONSUMER = 15,
	IPA_IPACM_WLAN4_CONSUMER = 17,
	IPA_IPACM_AP_LAN_CONSUMER = 33,
	IPA_IPACM_AP_WAN_PRODUCER = 34,
	IPA_IPACM_AP_WAN_CONSUMER = 35,
	IPA_IPACM_AP_COMMAND_PRODUCER = 36,
	IPA_IPACM_MODEM_LAN_CONSUMER = 51,
	IPA_IPACM_MODEM_WAN_PRODUCER = 52,
	IPA_IPACM_MODEM_WAN_CONSUMER = 53,
	IPA_IPACM_MODEM_COMMAND_PRODUCER = 54,
};

enum ipa_ipacm_family {
	IPA_IPACM_IPV4,
	IPA_IPACM_IPV6,
	IPA_IPACM_FAMILY_COUNT,
};

struct ipa_ipacm_event {
	__u8 msg_type;
	__u8 reserved;
	__u16 msg_len;
};

struct ipa_ipacm_rule_attrib {
	__u32 attrib_mask;
	__u16 src_port_lo;
	__u16 src_port_hi;
	__u16 dst_port_lo;
	__u16 dst_port_hi;
	__u8 type;
	__u8 code;
	__u8 tos_value;
	__u8 tos_mask;
	__u32 spi;
	__u16 src_port;
	__u16 dst_port;
	__u32 metadata;
	__u32 metadata_mask;
	__u8 src_mac_addr[ETH_ALEN];
	__u8 src_mac_addr_mask[ETH_ALEN];
	__u8 dst_mac_addr[ETH_ALEN];
	__u8 dst_mac_addr_mask[ETH_ALEN];
	__u16 ether_type;
	union {
		struct {
			__u8 tos;
			__u8 protocol;
			__u32 src_addr;
			__u32 src_addr_mask;
			__u32 dst_addr;
			__u32 dst_addr_mask;
		} v4;
		struct {
			__u8 tc;
			__u32 flow_label;
			__u8 next_hdr;
			__u32 src_addr[4];
			__u32 src_addr_mask[4];
			__u32 dst_addr[4];
			__u32 dst_addr_mask[4];
		} v6;
	} u;
	__u16 vlan_id;
	__u16 payload_length;
	__u32 ext_attrib_mask;
	__u8 l2tp_udp_next_hdr;
};

struct ipa_ipacm_range16 {
	__s8 offset;
	__u16 low;
	__u16 high;
};

struct ipa_ipacm_mask32 {
	__s8 offset;
	__u32 mask;
	__u32 value;
};

struct ipa_ipacm_mask128 {
	__s8 offset;
	__u8 mask[16];
	__u8 value[16];
};

struct ipa_ipacm_rule_eq {
	__u16 bitmap;
	__u8 tos_present;
	__u8 tos;
	__u8 protocol_present;
	__u8 protocol;
	__u8 range_count;
	struct ipa_ipacm_range16 range[2];
	__u8 mask32_count;
	struct ipa_ipacm_mask32 mask32[2];
	__u8 tc_present;
	__u8 tc;
	__u8 flow_present;
	__u32 flow;
	__u8 ihl_eq16_present;
	struct {
		__s8 offset;
		__u16 value;
	} ihl_eq16;
	__u8 ihl_eq32_present;
	struct {
		__s8 offset;
		__u32 value;
	} ihl_eq32;
	__u8 ihl_mask32_count;
	struct ipa_ipacm_mask32 ihl_mask32[2];
	__u8 mask128_count;
	struct ipa_ipacm_mask128 mask128[2];
	__u8 metadata_present;
	struct ipa_ipacm_mask32 metadata;
	__u8 frag_present;
};

struct ipa_ipacm_generate_filter_eq {
	__u32 ip;
	struct ipa_ipacm_rule_attrib attrib;
	struct ipa_ipacm_rule_eq eq;
};

struct ipa_ipacm_route_rule {
	__u32 dst;
	__u32 header;
	__u32 proc_ctx;
	struct ipa_ipacm_rule_attrib attrib;
	__u8 max_priority;
	__u8 hashable;
	__u8 retain_header;
	__u8 coalesce;
};

struct ipa_ipacm_route_add {
	struct ipa_ipacm_route_rule rule;
	__u8 at_rear;
	__u32 handle;
	__s32 status;
};

struct ipa_ipacm_route_modify {
	struct ipa_ipacm_route_rule rule;
	__u32 handle;
	__s32 status;
};

struct ipa_ipacm_rule_delete {
	__u32 handle;
	__s32 status;
};

struct ipa_ipacm_add_routes {
	__u8 commit;
	__u32 ip;
	char name[IPA_IPACM_NAME_MAX];
	__u8 count;
};

struct ipa_ipacm_rule_batch {
	__u8 commit;
	__u32 ip;
	__u8 count;
};

struct ipa_ipacm_route_table {
	__u32 ip;
	char name[IPA_IPACM_NAME_MAX];
	__u32 id;
};

enum ipa_ipacm_filter_action {
	IPA_IPACM_FILTER_ROUTE,
	IPA_IPACM_FILTER_SRC_NAT,
	IPA_IPACM_FILTER_DST_NAT,
	IPA_IPACM_FILTER_EXCEPTION,
};

struct ipa_ipacm_filter_rule {
	__u8 retain_header;
	__u8 to_uc;
	__u32 action;
	__u32 route_handle;
	struct ipa_ipacm_rule_attrib attrib;
	struct ipa_ipacm_rule_eq eq;
	__u32 route_index;
	__u8 use_eq;
	__u8 max_priority;
	__u8 hashable;
	__u16 rule_id;
	__u8 set_metadata;
	__u8 pdn_index;
};

struct ipa_ipacm_filter_add {
	struct ipa_ipacm_filter_rule rule;
	__u8 at_rear;
	__u32 handle;
	__s32 status;
};

struct ipa_ipacm_filter_modify {
	struct ipa_ipacm_filter_rule rule;
	__u32 handle;
	__s32 status;
};

struct ipa_ipacm_add_filters {
	__u8 commit;
	__u32 ip;
	__u32 endpoint;
	__u8 global;
	__u8 count;
};

struct ipa_ipacm_add_filters_after {
	__u8 commit;
	__u32 ip;
	__u32 endpoint;
	__u8 count;
	__u32 handle;
};

struct ipa_ipacm_query_interface {
	char name[IPA_IPACM_NAME_MAX];
	__u32 tx_count;
	__u32 rx_count;
	__u32 ext_count;
	__u32 exception_pipe;
};

struct ipa_ipacm_query_props {
	char name[IPA_IPACM_NAME_MAX];
	__u32 count;
};

struct ipa_ipacm_tx_prop {
	__u32 ip;
	struct ipa_ipacm_rule_attrib attrib;
	__u32 dst_pipe;
	__u32 alt_dst_pipe;
	char header[IPA_IPACM_NAME_MAX];
	__u32 type;
};

struct ipa_ipacm_rx_prop {
	__u32 ip;
	struct ipa_ipacm_rule_attrib attrib;
	__u32 src_pipe;
	__u32 type;
};

struct ipa_ipacm_header {
	char name[IPA_IPACM_NAME_MAX];
	__u8 data[IPA_IPACM_HEADER_MAX];
	__u8 length;
	__u32 type;
	__u8 partial;
	__u8 eth_offset_valid;
	__u16 eth_offset;
};

struct ipa_ipacm_header_add {
	char name[IPA_IPACM_NAME_MAX];
	__u8 data[IPA_IPACM_HEADER_MAX];
	__u8 length;
	__u32 type;
	__u8 partial;
	__u32 handle;
	__s32 status;
	__u8 eth_offset_valid;
	__u16 eth_offset;
};

struct ipa_ipacm_header_delete {
	__u32 handle;
	__s32 status;
};

struct ipa_ipacm_header_batch {
	__u8 commit;
	__u8 count;
	__u16 reserved;
};

struct ipa_ipacm_header_handle {
	char name[IPA_IPACM_NAME_MAX];
	__u32 handle;
};

enum ipa_ipacm_proc_type {
	IPA_IPACM_PROC_NONE,
	IPA_IPACM_PROC_ETHII_TO_ETHII,
};

struct ipa_ipacm_proc_add {
	__u32 type;
	__u32 header;
	__u32 handle;
	__s32 status;
	__u32 params[5];
};

struct ipa_ipacm_write_qmapid {
	__u32 client;
	__u8 qmap_id;
};

struct ipa_ioc_rm_dependency {
	__u32 resource_name;
	__u32 depends_on_name;
};

#endif /* __UAPI_QCOM_IPA_IPACM_H__ */
