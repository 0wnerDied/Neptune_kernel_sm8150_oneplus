/* SPDX-License-Identifier: GPL-2.0 */

/* Copyright (c) 2018, The Linux Foundation. All rights reserved.
 * Copyright (C) 2018-2024 Linaro Ltd.
 */
#ifndef _IPA_QMI_MSG_H_
#define _IPA_QMI_MSG_H_

/* === Only "ipa_qmi" and "ipa_qmi_msg.c" should include this file === */

#include <linux/types.h>

#include <linux/soc/qcom/qmi.h>

#include <uapi/linux/qcom-ipa-ipacm.h>

/* Request/response/indication QMI message ids used for IPA.  Receiving
 * end issues a response for requests; indications require no response.
 */
#define IPA_QMI_INDICATION_REGISTER	0x20	/* modem -> AP request */
#define IPA_QMI_INIT_DRIVER		0x21	/* AP -> modem request */
#define IPA_QMI_INIT_COMPLETE		0x22	/* AP -> modem indication */
#define IPA_QMI_INSTALL_FILTER_RULE	0x23	/* modem -> AP request */
#define IPA_QMI_FILTER_INSTALLED	0x24	/* AP -> modem request */
#define IPA_QMI_GET_DATA_STATS		0x30	/* AP -> modem request */
#define IPA_QMI_SET_DATA_USAGE_QUOTA	0x32	/* AP -> modem request */
#define IPA_QMI_STOP_DATA_USAGE_QUOTA	0x34	/* AP -> modem request */
#define IPA_QMI_DRIVER_INIT_COMPLETE	0x35	/* modem -> AP request */
#define IPA_QMI_INSTALL_FILTER_RULE_EX	0x37	/* AP -> modem request */
#define IPA_QMI_ADD_OFFLOAD_CONNECTION	0x41	/* AP -> modem request */
#define IPA_QMI_RMV_OFFLOAD_CONNECTION	0x42	/* AP -> modem request */

#define IPA_QMI_INSTALL_FILTER_REQ_SZ		33705
#define IPA_QMI_INSTALL_FILTER_RSP_SZ		783
#define IPA_QMI_FILTER_INSTALLED_REQ_SZ		1899
#define IPA_QMI_FILTER_INSTALLED_RSP_SZ		7
#define IPA_QMI_GET_DATA_STATS_REQ_SZ		11
#define IPA_QMI_GET_DATA_STATS_RSP_SZ		2234
#define IPA_QMI_SET_DATA_USAGE_QUOTA_REQ_SZ	100
#define IPA_QMI_SET_DATA_USAGE_QUOTA_RSP_SZ	7
#define IPA_QMI_STOP_DATA_USAGE_QUOTA_REQ_SZ	0
#define IPA_QMI_STOP_DATA_USAGE_QUOTA_RSP_SZ	7
#define IPA_QMI_INSTALL_FILTER_EX_REQ_SZ	34021
#define IPA_QMI_INSTALL_FILTER_EX_RSP_SZ	523
#define IPA_QMI_ADD_OFFLOAD_CONN_REQ_SZ		11361
#define IPA_QMI_ADD_OFFLOAD_CONN_RSP_SZ		523
#define IPA_QMI_RMV_OFFLOAD_CONN_REQ_SZ		520
#define IPA_QMI_RMV_OFFLOAD_CONN_RSP_SZ		7

#define IPA_QMI_FILTER_MAX		64
#define IPA_QMI_FILTER_EX_MAX		128
#define IPA_QMI_FILTER_ID_EX_MAX	256
#define IPA_QMI_FILTER_PIPE_MAX		8
#define IPA_QMI_PIPE_MAX		20
#define IPA_QMI_APN_MAX			8

/* Field layout is shared with the WAN ioctl used by Android IPACM. */
enum ipa_qmi_filter_ip {
	IPA_QMI_FILTER_IPV4 = 1,
	IPA_QMI_FILTER_IPV6 = 2,
};

enum ipa_qmi_filter_action {
	IPA_QMI_FILTER_SRC_NAT = 1,
	IPA_QMI_FILTER_DST_NAT = 2,
	IPA_QMI_FILTER_ROUTE = 3,
	IPA_QMI_FILTER_EXCEPTION = 4,
};

struct ipa_qmi_filter_match {
	s32 ip;
	struct ipa_ipacm_rule_eq eq;
	s32 action;
	u8 route_index_valid;
	u32 route_index;
	u8 mux_id_valid;
	u32 mux_id;
};

struct ipa_qmi_filter_spec {
	u32 identifier;
	struct ipa_qmi_filter_match match;
};

/* EX2 gives eq.tos_present the TCP pure-ACK interpretation. */
struct ipa_qmi_filter_spec_ex {
	struct ipa_qmi_filter_match match;
	u32 rule_id;
	u8 hashable;
};

struct ipa_qmi_install_filter_req {
	u8 rule_valid;
	u32 rule_count;
	struct ipa_qmi_filter_spec rule[IPA_QMI_FILTER_MAX];
	u8 source_pipe_valid;
	u32 source_pipe;
	u8 ipv4_count_valid;
	u32 ipv4_count;
	u8 ipv6_count_valid;
	u32 ipv6_count;
	u8 xlat_valid;
	u32 xlat_count;
	u32 xlat[IPA_QMI_FILTER_MAX];
	u8 rule_ex_valid;
	u32 rule_ex_count;
	struct ipa_qmi_filter_spec_ex rule_ex[IPA_QMI_FILTER_MAX];
	u8 rule_ex2_valid;
	u32 rule_ex2_count;
	struct ipa_qmi_filter_spec_ex rule_ex2[IPA_QMI_FILTER_MAX];
	u8 firewall_valid;
	u32 firewall_count;
	u32 firewall[IPA_QMI_FILTER_MAX];
};

struct ipa_qmi_filter_mapping {
	u32 identifier;
	u32 handle;
};

struct ipa_qmi_install_filter_rsp {
	struct qmi_response_type_v01 rsp;
	u8 mapping_valid;
	u32 mapping_count;
	struct ipa_qmi_filter_mapping mapping[IPA_QMI_FILTER_MAX];
	u8 rule_id_valid;
	u32 rule_id_count;
	u32 rule_id[IPA_QMI_FILTER_MAX];
};

struct ipa_qmi_install_filter_ex_req {
	u8 rule_ex_valid;
	u32 rule_ex_count;
	struct ipa_qmi_filter_spec_ex rule_ex[IPA_QMI_FILTER_EX_MAX];
	u8 source_pipe_valid;
	u32 source_pipe;
	u8 ipv4_count_valid;
	u32 ipv4_count;
	u8 ipv6_count_valid;
	u32 ipv6_count;
	u8 xlat_valid;
	u32 xlat_count;
	u32 xlat[IPA_QMI_FILTER_EX_MAX];
	u8 rule_ex2_valid;
	u32 rule_ex2_count;
	struct ipa_qmi_filter_spec_ex rule_ex2[IPA_QMI_FILTER_MAX];
	u8 firewall_valid;
	u32 firewall_count;
	u32 firewall[IPA_QMI_FILTER_MAX];
};

struct ipa_qmi_install_filter_ex_rsp {
	struct qmi_response_type_v01 rsp;
	u8 rule_id_valid;
	u32 rule_id_count;
	u32 rule_id[IPA_QMI_FILTER_EX_MAX];
};

struct ipa_qmi_filter_index {
	u32 handle;
	u32 index;
};

struct ipa_qmi_filter_installed_req {
	u32 source_pipe;
	s32 status;
	u32 filter_index_count;
	struct ipa_qmi_filter_index filter_index[IPA_QMI_FILTER_MAX];
	u8 embedded_pipe_valid;
	u32 embedded_pipe;
	u8 retain_header_valid;
	u8 retain_header;
	u8 embedded_mux_valid;
	u32 embedded_mux;
	u8 ipv4_count_valid;
	u32 ipv4_count;
	u8 ipv6_count_valid;
	u32 ipv6_count;
	u8 ipv4_start_valid;
	u32 ipv4_start;
	u8 ipv6_start_valid;
	u32 ipv6_start;
	u8 rule_id_valid;
	u32 rule_id_count;
	u32 rule_id[IPA_QMI_FILTER_MAX];
	u8 dst_pipe_valid;
	u32 dst_pipe_count;
	u32 dst_pipe[IPA_QMI_FILTER_PIPE_MAX];
	u8 rule_id_ex_valid;
	u32 rule_id_ex_count;
	u32 rule_id_ex[IPA_QMI_FILTER_ID_EX_MAX];
};

enum ipa_qmi_stats_type {
	IPA_QMI_STATS_TYPE_PIPE = 1,
	IPA_QMI_STATS_TYPE_FILTER_RULES = 2,
};

struct ipa_qmi_pipe_stats {
	u32 pipe_index;
	u64 num_ipv4_packets;
	u64 num_ipv4_bytes;
	u64 num_ipv6_packets;
	u64 num_ipv6_bytes;
};

struct ipa_qmi_filter_rule_stats {
	u32 filter_rule_index;
	u64 num_packets;
};

struct ipa_qmi_get_data_stats_req {
	s32 ipa_stats_type;
	u8 reset_stats_valid;
	u8 reset_stats;
};

struct ipa_qmi_get_data_stats_rsp {
	struct qmi_response_type_v01 rsp;
	u8 ipa_stats_type_valid;
	s32 ipa_stats_type;
	u8 ul_src_pipe_stats_valid;
	u32 ul_src_pipe_stats_count;
	struct ipa_qmi_pipe_stats ul_src_pipe_stats[IPA_QMI_PIPE_MAX];
	u8 dl_dst_pipe_stats_valid;
	u32 dl_dst_pipe_stats_count;
	struct ipa_qmi_pipe_stats dl_dst_pipe_stats[IPA_QMI_PIPE_MAX];
	u8 dl_filter_rule_stats_valid;
	u32 dl_filter_rule_stats_count;
	struct ipa_qmi_filter_rule_stats dl_filter_rule_stats[IPA_QMI_FILTER_MAX];
};

struct ipa_qmi_apn_quota {
	u32 mux_id;
	u64 num_mbytes;
};

struct ipa_qmi_set_data_quota_req {
	u8 apn_quota_valid;
	u32 apn_quota_count;
	struct ipa_qmi_apn_quota apn_quota[IPA_QMI_APN_MAX];
};

struct ipa_qmi_add_offload_conn_req {
	u8 ipv4_count_valid;
	u32 ipv4_count;
	u8 ipv6_count_valid;
	u32 ipv6_count;
	u8 xlat_valid;
	u32 xlat_count;
	u32 xlat[IPA_QMI_FILTER_MAX];
	u8 rule_ex2_valid;
	u32 rule_ex2_count;
	struct ipa_qmi_filter_spec_ex rule_ex2[IPA_QMI_FILTER_MAX];
	u8 embedded_mux_valid;
	u32 embedded_mux;
	u8 default_mhi_path_valid;
	u8 default_mhi_path;
};

struct ipa_qmi_add_offload_conn_rsp {
	struct qmi_response_type_v01 rsp;
	u8 mapping_valid;
	u32 mapping_count;
	struct ipa_qmi_filter_mapping mapping[IPA_QMI_FILTER_MAX];
};

struct ipa_qmi_rmv_offload_conn_req {
	u8 mapping_valid;
	u32 mapping_count;
	struct ipa_qmi_filter_mapping mapping[IPA_QMI_FILTER_MAX];
	u8 clean_all_valid;
	u8 clean_all;
};

extern const struct qmi_elem_info ipa_qmi_install_filter_req_ei[];
extern const struct qmi_elem_info ipa_qmi_install_filter_rsp_ei[];
extern const struct qmi_elem_info ipa_qmi_install_filter_ex_req_ei[];
extern const struct qmi_elem_info ipa_qmi_install_filter_ex_rsp_ei[];
extern const struct qmi_elem_info ipa_qmi_filter_installed_req_ei[];
extern const struct qmi_elem_info ipa_qmi_get_data_stats_req_ei[];
extern const struct qmi_elem_info ipa_qmi_get_data_stats_rsp_ei[];
extern const struct qmi_elem_info ipa_qmi_set_data_quota_req_ei[];
extern const struct qmi_elem_info ipa_qmi_stop_data_quota_req_ei[];
extern const struct qmi_elem_info ipa_qmi_add_offload_conn_req_ei[];
extern const struct qmi_elem_info ipa_qmi_add_offload_conn_rsp_ei[];
extern const struct qmi_elem_info ipa_qmi_rmv_offload_conn_req_ei[];


/* The maximum size required for message types.  These sizes include
 * the message data, along with type (1 byte) and length (2 byte)
 * information for each field.  The qmi_send_*() interfaces require
 * the message size to be provided.
 */
#define IPA_QMI_INDICATION_REGISTER_REQ_SZ	20	/* -> server handle */
#define IPA_QMI_INDICATION_REGISTER_RSP_SZ	7	/* <- server handle */
#define IPA_QMI_INIT_DRIVER_REQ_SZ		162	/* client handle -> */
#define IPA_QMI_INIT_DRIVER_RSP_SZ		25	/* client handle <- */
#define IPA_QMI_INIT_COMPLETE_IND_SZ		7	/* <- server handle */
#define IPA_QMI_DRIVER_INIT_COMPLETE_REQ_SZ	4	/* -> server handle */
#define IPA_QMI_DRIVER_INIT_COMPLETE_RSP_SZ	7	/* <- server handle */

/* Maximum size of messages we expect the AP to receive (max of above) */
#define IPA_QMI_SERVER_MAX_RCV_SZ		8
#define IPA_QMI_CLIENT_MAX_RCV_SZ		25

/* Request message for the IPA_QMI_INDICATION_REGISTER request */
struct ipa_indication_register_req {
	u8 master_driver_init_complete_valid;
	u8 master_driver_init_complete;
	u8 data_usage_quota_reached_valid;
	u8 data_usage_quota_reached;
	u8 ipa_mhi_ready_ind_valid;
	u8 ipa_mhi_ready_ind;
	u8 endpoint_desc_ind_valid;
	u8 endpoint_desc_ind;
	u8 bw_change_ind_valid;
	u8 bw_change_ind;
};

/* The response to a IPA_QMI_INDICATION_REGISTER request consists only of
 * a standard QMI response.
 */
struct ipa_indication_register_rsp {
	struct qmi_response_type_v01 rsp;
};

/* Request message for the IPA_QMI_DRIVER_INIT_COMPLETE request */
struct ipa_driver_init_complete_req {
	u8 status;
};

/* The response to a IPA_QMI_DRIVER_INIT_COMPLETE request consists only
 * of a standard QMI response.
 */
struct ipa_driver_init_complete_rsp {
	struct qmi_response_type_v01 rsp;
};

/* The message for the IPA_QMI_INIT_COMPLETE_IND indication consists
 * only of a standard QMI response.
 */
struct ipa_init_complete_ind {
	struct qmi_response_type_v01 status;
};

/* The AP tells the modem its platform type.  We assume Android. */
enum ipa_platform_type {
	IPA_QMI_PLATFORM_TYPE_INVALID		= 0x0,	/* Invalid */
	IPA_QMI_PLATFORM_TYPE_TN		= 0x1,	/* Data card */
	IPA_QMI_PLATFORM_TYPE_LE		= 0x2,	/* Data router */
	IPA_QMI_PLATFORM_TYPE_MSM_ANDROID	= 0x3,	/* Android MSM */
	IPA_QMI_PLATFORM_TYPE_MSM_WINDOWS	= 0x4,	/* Windows MSM */
	IPA_QMI_PLATFORM_TYPE_MSM_QNX_V01	= 0x5,	/* QNX MSM */
};

/* This defines the start and end offset of a range of memory.  The start
 * value is a byte offset relative to the start of IPA shared memory.  The
 * end value is the last addressable unit *within* the range.  Typically
 * the end value is in units of bytes, however it can also be a maximum
 * array index value.
 */
struct ipa_mem_bounds {
	u32 start;
	u32 end;
};

/* This defines the location and size of an array.  The start value
 * is an offset relative to the start of IPA shared memory.  The
 * size of the array is implied by the number of entries (the entry
 * size is assumed to be known).
 */
struct ipa_mem_array {
	u32 start;
	u32 count;
};

/* This defines the location and size of a range of memory.  The
 * start is an offset relative to the start of IPA shared memory.
 * This differs from the ipa_mem_bounds structure in that the size
 * (in bytes) of the memory region is specified rather than the
 * offset of its last byte.
 */
struct ipa_mem_range {
	u32 start;
	u32 size;
};

/* The message for the IPA_QMI_INIT_DRIVER request contains information
 * from the AP that affects modem initialization.
 */
struct ipa_init_modem_driver_req {
	u8			platform_type_valid;
	u32			platform_type;	/* enum ipa_platform_type */

	/* Modem header table information.  This defines the IPA shared
	 * memory in which the modem may insert header table entries.
	 */
	u8			hdr_tbl_info_valid;
	struct ipa_mem_bounds	hdr_tbl_info;

	/* Routing table information.  These define the location and maximum
	 * *index* (not byte) for the modem portion of non-hashable IPv4 and
	 * IPv6 routing tables.  The start values are byte offsets relative
	 * to the start of IPA shared memory.
	 */
	u8			v4_route_tbl_info_valid;
	struct ipa_mem_bounds	v4_route_tbl_info;
	u8			v6_route_tbl_info_valid;
	struct ipa_mem_bounds	v6_route_tbl_info;

	/* Filter table information.  These define the location of the
	 * non-hashable IPv4 and IPv6 filter tables.  The start values are
	 * byte offsets relative to the start of IPA shared memory.
	 */
	u8			v4_filter_tbl_start_valid;
	u32			v4_filter_tbl_start;
	u8			v6_filter_tbl_start_valid;
	u32			v6_filter_tbl_start;

	/* Modem memory information.  This defines the location and
	 * size of memory available for the modem to use.
	 */
	u8			modem_mem_info_valid;
	struct ipa_mem_range	modem_mem_info;

	/* This defines the destination endpoint on the AP to which
	 * the modem driver can send control commands.  Must be less
	 * than ipa_endpoint_max().
	 */
	u8			ctrl_comm_dest_end_pt_valid;
	u32			ctrl_comm_dest_end_pt;

	/* This defines whether the modem should load the microcontroller
	 * or not.  It is unnecessary to reload it if the modem is being
	 * restarted.
	 *
	 * NOTE: this field is named "is_ssr_bootup" elsewhere.
	 */
	u8			skip_uc_load_valid;
	u8			skip_uc_load;

	/* Processing context memory information.  This defines the memory in
	 * which the modem may insert header processing context table entries.
	 */
	u8			hdr_proc_ctx_tbl_info_valid;
	struct ipa_mem_bounds	hdr_proc_ctx_tbl_info;

	/* Compression command memory information.  This defines the memory
	 * in which the modem may insert compression/decompression commands.
	 */
	u8			zip_tbl_info_valid;
	struct ipa_mem_bounds	zip_tbl_info;

	/* Routing table information.  These define the location and maximum
	 * *index* (not byte) for the modem portion of hashable IPv4 and IPv6
	 * routing tables (if supported by hardware).  The start values are
	 * byte offsets relative to the start of IPA shared memory.
	 */
	u8			v4_hash_route_tbl_info_valid;
	struct ipa_mem_bounds	v4_hash_route_tbl_info;
	u8			v6_hash_route_tbl_info_valid;
	struct ipa_mem_bounds	v6_hash_route_tbl_info;

	/* Filter table information.  These define the location and size
	 * of hashable IPv4 and IPv6 filter tables (if supported by hardware).
	 * The start values are byte offsets relative to the start of IPA
	 * shared memory.
	 */
	u8			v4_hash_filter_tbl_start_valid;
	u32			v4_hash_filter_tbl_start;
	u8			v6_hash_filter_tbl_start_valid;
	u32			v6_hash_filter_tbl_start;

	/* Statistics information.  These define the locations of the
	 * first and last statistics sub-regions.  (IPA v4.0 and above)
	 */
	u8			hw_stats_quota_base_addr_valid;
	u32			hw_stats_quota_base_addr;
	u8			hw_stats_quota_size_valid;
	u32			hw_stats_quota_size;
	u8			hw_stats_drop_base_addr_valid;
	u32			hw_stats_drop_base_addr;
	u8			hw_stats_drop_size_valid;
	u32			hw_stats_drop_size;
};

/* The response to a IPA_QMI_INIT_DRIVER request begins with a standard
 * QMI response, but contains other information as well.  Currently we
 * simply wait for the INIT_DRIVER transaction to complete and
 * ignore any other data that might be returned.
 */
struct ipa_init_modem_driver_rsp {
	struct qmi_response_type_v01	rsp;

	/* This defines the destination endpoint on the modem to which
	 * the AP driver can send control commands.  Must be less than
	 * ipa_endpoint_max().
	 */
	u8				ctrl_comm_dest_end_pt_valid;
	u32				ctrl_comm_dest_end_pt;

	/* This defines the default endpoint.  The AP driver is not
	 * required to configure the hardware with this value.  Must
	 * be less than ipa_endpoint_max().
	 */
	u8				default_end_pt_valid;
	u32				default_end_pt;

	/* This defines whether a second handshake is required to complete
	 * initialization.
	 */
	u8				modem_driver_init_pending_valid;
	u8				modem_driver_init_pending;
};

/* Message structure definitions defined in "ipa_qmi_msg.c" */
extern const struct qmi_elem_info ipa_indication_register_req_ei[];
extern const struct qmi_elem_info ipa_indication_register_rsp_ei[];
extern const struct qmi_elem_info ipa_driver_init_complete_req_ei[];
extern const struct qmi_elem_info ipa_driver_init_complete_rsp_ei[];
extern const struct qmi_elem_info ipa_init_complete_ind_ei[];
extern const struct qmi_elem_info ipa_mem_bounds_ei[];
extern const struct qmi_elem_info ipa_mem_array_ei[];
extern const struct qmi_elem_info ipa_mem_range_ei[];
extern const struct qmi_elem_info ipa_init_modem_driver_req_ei[];
extern const struct qmi_elem_info ipa_init_modem_driver_rsp_ei[];

#endif /* !_IPA_QMI_MSG_H_ */
