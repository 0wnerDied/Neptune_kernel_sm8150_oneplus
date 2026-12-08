// SPDX-License-Identifier: GPL-2.0

/* Copyright (c) 2018, The Linux Foundation. All rights reserved.
 * Copyright (C) 2018-2024 Linaro Ltd.
 */
#include <linux/stddef.h>

#include <linux/soc/qcom/qmi.h>

#include "ipa_qmi_msg.h"

/* QMI message structure definition for struct ipa_indication_register_req */
const struct qmi_elem_info ipa_indication_register_req_ei[] = {
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_indication_register_req,
				     master_driver_init_complete_valid),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct ipa_indication_register_req,
					   master_driver_init_complete_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_indication_register_req,
				     master_driver_init_complete),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct ipa_indication_register_req,
					   master_driver_init_complete),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_indication_register_req,
				     data_usage_quota_reached_valid),
		.tlv_type	= 0x11,
		.offset		= offsetof(struct ipa_indication_register_req,
					   data_usage_quota_reached_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_indication_register_req,
				     data_usage_quota_reached),
		.tlv_type	= 0x11,
		.offset		= offsetof(struct ipa_indication_register_req,
					   data_usage_quota_reached),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_indication_register_req,
				     ipa_mhi_ready_ind_valid),
		.tlv_type	= 0x12,
		.offset		= offsetof(struct ipa_indication_register_req,
					   ipa_mhi_ready_ind_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_indication_register_req,
				     ipa_mhi_ready_ind),
		.tlv_type	= 0x12,
		.offset		= offsetof(struct ipa_indication_register_req,
					   ipa_mhi_ready_ind),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_indication_register_req,
				     endpoint_desc_ind_valid),
		.tlv_type	= 0x13,
		.offset		= offsetof(struct ipa_indication_register_req,
					   endpoint_desc_ind_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_indication_register_req,
				     endpoint_desc_ind),
		.tlv_type	= 0x13,
		.offset		= offsetof(struct ipa_indication_register_req,
					   endpoint_desc_ind),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_indication_register_req,
				     bw_change_ind_valid),
		.tlv_type	= 0x14,
		.offset		= offsetof(struct ipa_indication_register_req,
					   bw_change_ind_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_indication_register_req,
				     bw_change_ind),
		.tlv_type	= 0x14,
		.offset		= offsetof(struct ipa_indication_register_req,
					   bw_change_ind),
	},
	{
		.data_type	= QMI_EOTI,
	},
};

/* QMI message structure definition for struct ipa_indication_register_rsp */
const struct qmi_elem_info ipa_indication_register_rsp_ei[] = {
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_indication_register_rsp,
				     rsp),
		.tlv_type	= 0x02,
		.offset		= offsetof(struct ipa_indication_register_rsp,
					   rsp),
		.ei_array	= qmi_response_type_v01_ei,
	},
	{
		.data_type	= QMI_EOTI,
	},
};

/* QMI message structure definition for struct ipa_driver_init_complete_req */
const struct qmi_elem_info ipa_driver_init_complete_req_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_driver_init_complete_req,
				     status),
		.tlv_type	= 0x01,
		.offset		= offsetof(struct ipa_driver_init_complete_req,
					   status),
	},
	{
		.data_type	= QMI_EOTI,
	},
};

/* QMI message structure definition for struct ipa_driver_init_complete_rsp */
const struct qmi_elem_info ipa_driver_init_complete_rsp_ei[] = {
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_driver_init_complete_rsp,
				     rsp),
		.tlv_type	= 0x02,
		.offset		= offsetof(struct ipa_driver_init_complete_rsp,
					   rsp),
		.ei_array	= qmi_response_type_v01_ei,
	},
	{
		.data_type	= QMI_EOTI,
	},
};

/* QMI message structure definition for struct ipa_init_complete_ind */
const struct qmi_elem_info ipa_init_complete_ind_ei[] = {
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_complete_ind,
				     status),
		.tlv_type	= 0x02,
		.offset		= offsetof(struct ipa_init_complete_ind,
					   status),
		.ei_array	= qmi_response_type_v01_ei,
	},
	{
		.data_type	= QMI_EOTI,
	},
};

/* QMI message structure definition for struct ipa_mem_bounds */
const struct qmi_elem_info ipa_mem_bounds_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_mem_bounds, start),
		.offset		= offsetof(struct ipa_mem_bounds, start),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_mem_bounds, end),
		.offset		= offsetof(struct ipa_mem_bounds, end),
	},
	{
		.data_type	= QMI_EOTI,
	},
};

/* QMI message structure definition for struct ipa_mem_array */
const struct qmi_elem_info ipa_mem_array_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_mem_array, start),
		.offset		= offsetof(struct ipa_mem_array, start),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_mem_array, count),
		.offset		= offsetof(struct ipa_mem_array, count),
	},
	{
		.data_type	= QMI_EOTI,
	},
};

/* QMI message structure definition for struct ipa_mem_range */
const struct qmi_elem_info ipa_mem_range_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_mem_range, start),
		.offset		= offsetof(struct ipa_mem_range, start),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_mem_range, size),
		.offset		= offsetof(struct ipa_mem_range, size),
	},
	{
		.data_type	= QMI_EOTI,
	},
};

/* QMI message structure definition for struct ipa_init_modem_driver_req */
const struct qmi_elem_info ipa_init_modem_driver_req_ei[] = {
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     platform_type_valid),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   platform_type_valid),
	},
	{
		.data_type	= QMI_SIGNED_4_BYTE_ENUM,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     platform_type),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   platform_type),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     hdr_tbl_info_valid),
		.tlv_type	= 0x11,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   hdr_tbl_info_valid),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     hdr_tbl_info),
		.tlv_type	= 0x11,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   hdr_tbl_info),
		.ei_array	= ipa_mem_bounds_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v4_route_tbl_info_valid),
		.tlv_type	= 0x12,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v4_route_tbl_info_valid),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v4_route_tbl_info),
		.tlv_type	= 0x12,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v4_route_tbl_info),
		.ei_array	= ipa_mem_bounds_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v6_route_tbl_info_valid),
		.tlv_type	= 0x13,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v6_route_tbl_info_valid),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v6_route_tbl_info),
		.tlv_type	= 0x13,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v6_route_tbl_info),
		.ei_array	= ipa_mem_bounds_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v4_filter_tbl_start_valid),
		.tlv_type	= 0x14,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v4_filter_tbl_start_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v4_filter_tbl_start),
		.tlv_type	= 0x14,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v4_filter_tbl_start),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v6_filter_tbl_start_valid),
		.tlv_type	= 0x15,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v6_filter_tbl_start_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v6_filter_tbl_start),
		.tlv_type	= 0x15,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v6_filter_tbl_start),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     modem_mem_info_valid),
		.tlv_type	= 0x16,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   modem_mem_info_valid),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     modem_mem_info),
		.tlv_type	= 0x16,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   modem_mem_info),
		.ei_array	= ipa_mem_range_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     ctrl_comm_dest_end_pt_valid),
		.tlv_type	= 0x17,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   ctrl_comm_dest_end_pt_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     ctrl_comm_dest_end_pt),
		.tlv_type	= 0x17,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   ctrl_comm_dest_end_pt),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     skip_uc_load_valid),
		.tlv_type	= 0x18,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   skip_uc_load_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     skip_uc_load),
		.tlv_type	= 0x18,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   skip_uc_load),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     hdr_proc_ctx_tbl_info_valid),
		.tlv_type	= 0x19,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   hdr_proc_ctx_tbl_info_valid),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     hdr_proc_ctx_tbl_info),
		.tlv_type	= 0x19,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   hdr_proc_ctx_tbl_info),
		.ei_array	= ipa_mem_bounds_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     zip_tbl_info_valid),
		.tlv_type	= 0x1a,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   zip_tbl_info_valid),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     zip_tbl_info),
		.tlv_type	= 0x1a,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   zip_tbl_info),
		.ei_array	= ipa_mem_bounds_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v4_hash_route_tbl_info_valid),
		.tlv_type	= 0x1b,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v4_hash_route_tbl_info_valid),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v4_hash_route_tbl_info),
		.tlv_type	= 0x1b,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v4_hash_route_tbl_info),
		.ei_array	= ipa_mem_bounds_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v6_hash_route_tbl_info_valid),
		.tlv_type	= 0x1c,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v6_hash_route_tbl_info_valid),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v6_hash_route_tbl_info),
		.tlv_type	= 0x1c,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v6_hash_route_tbl_info),
		.ei_array	= ipa_mem_bounds_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v4_hash_filter_tbl_start_valid),
		.tlv_type	= 0x1d,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v4_hash_filter_tbl_start_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v4_hash_filter_tbl_start),
		.tlv_type	= 0x1d,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v4_hash_filter_tbl_start),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v6_hash_filter_tbl_start_valid),
		.tlv_type	= 0x1e,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v6_hash_filter_tbl_start_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     v6_hash_filter_tbl_start),
		.tlv_type	= 0x1e,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   v6_hash_filter_tbl_start),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     hw_stats_quota_base_addr_valid),
		.tlv_type	= 0x1f,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   hw_stats_quota_base_addr_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     hw_stats_quota_base_addr),
		.tlv_type	= 0x1f,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   hw_stats_quota_base_addr),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     hw_stats_quota_size_valid),
		.tlv_type	= 0x20,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   hw_stats_quota_size_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     hw_stats_quota_size),
		.tlv_type	= 0x20,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   hw_stats_quota_size),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     hw_stats_drop_base_addr_valid),
		.tlv_type	= 0x21,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   hw_stats_drop_base_addr_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     hw_stats_drop_base_addr),
		.tlv_type	= 0x21,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   hw_stats_drop_base_addr),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     hw_stats_drop_size_valid),
		.tlv_type	= 0x22,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   hw_stats_drop_size_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_req,
				     hw_stats_drop_size),
		.tlv_type	= 0x22,
		.offset		= offsetof(struct ipa_init_modem_driver_req,
					   hw_stats_drop_size),
	},
	{
		.data_type	= QMI_EOTI,
	},
};

/* QMI message structure definition for struct ipa_init_modem_driver_rsp */
const struct qmi_elem_info ipa_init_modem_driver_rsp_ei[] = {
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_rsp,
				     rsp),
		.tlv_type	= 0x02,
		.offset		= offsetof(struct ipa_init_modem_driver_rsp,
					   rsp),
		.ei_array	= qmi_response_type_v01_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_rsp,
				     ctrl_comm_dest_end_pt_valid),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct ipa_init_modem_driver_rsp,
					   ctrl_comm_dest_end_pt_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_rsp,
				     ctrl_comm_dest_end_pt),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct ipa_init_modem_driver_rsp,
					   ctrl_comm_dest_end_pt),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_rsp,
				     default_end_pt_valid),
		.tlv_type	= 0x11,
		.offset		= offsetof(struct ipa_init_modem_driver_rsp,
					   default_end_pt_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_rsp,
				     default_end_pt),
		.tlv_type	= 0x11,
		.offset		= offsetof(struct ipa_init_modem_driver_rsp,
					   default_end_pt),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_rsp,
				     modem_driver_init_pending_valid),
		.tlv_type	= 0x12,
		.offset		= offsetof(struct ipa_init_modem_driver_rsp,
					   modem_driver_init_pending_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	=
			sizeof_field(struct ipa_init_modem_driver_rsp,
				     modem_driver_init_pending),
		.tlv_type	= 0x12,
		.offset		= offsetof(struct ipa_init_modem_driver_rsp,
					   modem_driver_init_pending),
	},
	{
		.data_type	= QMI_EOTI,
	},
};

/* IPA filter messages from the Qualcomm IPA QMI service v01. */
#define IPA_QMI_ELEM(_type, _array, _struct, _member, _tlv, _size, _len, _ei) \
	{ .data_type = (_type), .array_type = (_array), .tlv_type = (_tlv), \
	  .offset = offsetof(struct _struct, _member), .elem_size = (_size), \
	  .elem_len = (_len), .ei_array = (_ei) }

#define IPA_QMI_FIELD(_type, _struct, _member, _tlv, _ei) \
	IPA_QMI_ELEM(_type, NO_ARRAY, _struct, _member, _tlv, \
		     sizeof_field(struct _struct, _member), 1, _ei)

#define IPA_QMI_U8(_struct, _member, _tlv) \
	IPA_QMI_FIELD(QMI_UNSIGNED_1_BYTE, _struct, _member, _tlv, NULL)
#define IPA_QMI_U16(_struct, _member, _tlv) \
	IPA_QMI_FIELD(QMI_UNSIGNED_2_BYTE, _struct, _member, _tlv, NULL)
#define IPA_QMI_U32(_struct, _member, _tlv) \
	IPA_QMI_FIELD(QMI_UNSIGNED_4_BYTE, _struct, _member, _tlv, NULL)
#define IPA_QMI_U64(_struct, _member, _tlv) \
	IPA_QMI_FIELD(QMI_UNSIGNED_8_BYTE, _struct, _member, _tlv, NULL)
#define IPA_QMI_ENUM(_struct, _member) \
	IPA_QMI_FIELD(QMI_SIGNED_4_BYTE_ENUM, _struct, _member, 0, NULL)
#define IPA_QMI_ENUM_TLV(_struct, _member, _tlv) \
	IPA_QMI_FIELD(QMI_SIGNED_4_BYTE_ENUM, _struct, _member, _tlv, NULL)
#define IPA_QMI_STRUCT(_struct, _member, _tlv, _ei) \
	IPA_QMI_FIELD(QMI_STRUCT, _struct, _member, _tlv, _ei)

#define IPA_QMI_OPT(_struct, _member, _tlv) \
	IPA_QMI_FIELD(QMI_OPT_FLAG, _struct, _member##_valid, _tlv, NULL)
#define IPA_QMI_OPT_U8(_struct, _member, _tlv) \
	IPA_QMI_OPT(_struct, _member, _tlv), \
	IPA_QMI_U8(_struct, _member, _tlv)
#define IPA_QMI_OPT_U32(_struct, _member, _tlv) \
	IPA_QMI_OPT(_struct, _member, _tlv), \
	IPA_QMI_U32(_struct, _member, _tlv)

#define IPA_QMI_COUNT(_struct, _member, _tlv, _size) \
	IPA_QMI_ELEM(QMI_DATA_LEN, NO_ARRAY, _struct, _member##_count, \
		     _tlv, _size, 1, NULL)
#define IPA_QMI_ARRAY(_type, _array, _struct, _member, _tlv, _ei) \
	IPA_QMI_ELEM(_type, _array, _struct, _member, _tlv, \
		     sizeof_field(struct _struct, _member[0]), \
		     sizeof_field(struct _struct, _member) / \
		     sizeof_field(struct _struct, _member[0]), _ei)
#define IPA_QMI_OPT_ARRAY(_type, _struct, _member, _tlv, _size, _ei) \
	IPA_QMI_OPT(_struct, _member, _tlv), \
	IPA_QMI_COUNT(_struct, _member, _tlv, _size), \
	IPA_QMI_ARRAY(_type, VAR_LEN_ARRAY, _struct, _member, _tlv, _ei)

static const struct qmi_elem_info ipa_qmi_filter_range16_ei[] = {
	IPA_QMI_U8(ipa_ipacm_range16, offset, 0),
	IPA_QMI_U16(ipa_ipacm_range16, low, 0),
	IPA_QMI_U16(ipa_ipacm_range16, high, 0),
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_qmi_filter_mask32_ei[] = {
	IPA_QMI_U8(ipa_ipacm_mask32, offset, 0),
	IPA_QMI_U32(ipa_ipacm_mask32, mask, 0),
	IPA_QMI_U32(ipa_ipacm_mask32, value, 0),
	{ .data_type = QMI_EOTI },
};

/* Offsets are relative to the anonymous comparison structure. */
#define IPA_QMI_IHL(_type, _member, _field) \
	{ .data_type = (_type), .elem_len = 1, \
	  .elem_size = sizeof_field(struct ipa_ipacm_rule_eq, _member._field), \
	  .offset = offsetof(struct ipa_ipacm_rule_eq, _member._field) - \
		    offsetof(struct ipa_ipacm_rule_eq, _member) }

static const struct qmi_elem_info ipa_qmi_filter_eq16_ei[] = {
	IPA_QMI_IHL(QMI_UNSIGNED_1_BYTE, ihl_eq16, offset),
	IPA_QMI_IHL(QMI_UNSIGNED_2_BYTE, ihl_eq16, value),
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_qmi_filter_eq32_ei[] = {
	IPA_QMI_IHL(QMI_UNSIGNED_1_BYTE, ihl_eq32, offset),
	IPA_QMI_IHL(QMI_UNSIGNED_4_BYTE, ihl_eq32, value),
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_qmi_filter_mask128_ei[] = {
	IPA_QMI_U8(ipa_ipacm_mask128, offset, 0),
	IPA_QMI_ARRAY(QMI_UNSIGNED_1_BYTE, STATIC_ARRAY, ipa_ipacm_mask128,
		      mask, 0, NULL),
	IPA_QMI_ARRAY(QMI_UNSIGNED_1_BYTE, STATIC_ARRAY, ipa_ipacm_mask128,
		      value, 0, NULL),
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_qmi_filter_eq_ei[] = {
	IPA_QMI_U16(ipa_ipacm_rule_eq, bitmap, 0),
	IPA_QMI_U8(ipa_ipacm_rule_eq, tos_present, 0),
	IPA_QMI_U8(ipa_ipacm_rule_eq, tos, 0),
	IPA_QMI_U8(ipa_ipacm_rule_eq, protocol_present, 0),
	IPA_QMI_U8(ipa_ipacm_rule_eq, protocol, 0),
	IPA_QMI_U8(ipa_ipacm_rule_eq, range_count, 0),
	IPA_QMI_ARRAY(QMI_STRUCT, STATIC_ARRAY, ipa_ipacm_rule_eq,
		      range, 0, ipa_qmi_filter_range16_ei),
	IPA_QMI_U8(ipa_ipacm_rule_eq, mask32_count, 0),
	IPA_QMI_ARRAY(QMI_STRUCT, STATIC_ARRAY, ipa_ipacm_rule_eq,
		      mask32, 0, ipa_qmi_filter_mask32_ei),
	IPA_QMI_U8(ipa_ipacm_rule_eq, tc_present, 0),
	IPA_QMI_U8(ipa_ipacm_rule_eq, tc, 0),
	IPA_QMI_U8(ipa_ipacm_rule_eq, flow_present, 0),
	IPA_QMI_U32(ipa_ipacm_rule_eq, flow, 0),
	IPA_QMI_U8(ipa_ipacm_rule_eq, ihl_eq16_present, 0),
	IPA_QMI_STRUCT(ipa_ipacm_rule_eq, ihl_eq16, 0, ipa_qmi_filter_eq16_ei),
	IPA_QMI_U8(ipa_ipacm_rule_eq, ihl_eq32_present, 0),
	IPA_QMI_STRUCT(ipa_ipacm_rule_eq, ihl_eq32, 0, ipa_qmi_filter_eq32_ei),
	IPA_QMI_U8(ipa_ipacm_rule_eq, ihl_mask32_count, 0),
	IPA_QMI_ARRAY(QMI_STRUCT, STATIC_ARRAY, ipa_ipacm_rule_eq,
		      ihl_mask32, 0, ipa_qmi_filter_mask32_ei),
	IPA_QMI_U8(ipa_ipacm_rule_eq, mask128_count, 0),
	IPA_QMI_ARRAY(QMI_STRUCT, STATIC_ARRAY, ipa_ipacm_rule_eq,
		      mask128, 0, ipa_qmi_filter_mask128_ei),
	IPA_QMI_U8(ipa_ipacm_rule_eq, metadata_present, 0),
	IPA_QMI_STRUCT(ipa_ipacm_rule_eq, metadata, 0, ipa_qmi_filter_mask32_ei),
	IPA_QMI_U8(ipa_ipacm_rule_eq, frag_present, 0),
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_qmi_filter_match_ei[] = {
	IPA_QMI_ENUM(ipa_qmi_filter_match, ip),
	IPA_QMI_STRUCT(ipa_qmi_filter_match, eq, 0, ipa_qmi_filter_eq_ei),
	IPA_QMI_ENUM(ipa_qmi_filter_match, action),
	IPA_QMI_U8(ipa_qmi_filter_match, route_index_valid, 0),
	IPA_QMI_U32(ipa_qmi_filter_match, route_index, 0),
	IPA_QMI_U8(ipa_qmi_filter_match, mux_id_valid, 0),
	IPA_QMI_U32(ipa_qmi_filter_match, mux_id, 0),
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_qmi_filter_spec_ei[] = {
	IPA_QMI_U32(ipa_qmi_filter_spec, identifier, 0),
	IPA_QMI_STRUCT(ipa_qmi_filter_spec, match, 0, ipa_qmi_filter_match_ei),
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_qmi_filter_spec_ex_ei[] = {
	IPA_QMI_STRUCT(ipa_qmi_filter_spec_ex, match, 0, ipa_qmi_filter_match_ei),
	IPA_QMI_U32(ipa_qmi_filter_spec_ex, rule_id, 0),
	IPA_QMI_U8(ipa_qmi_filter_spec_ex, hashable, 0),
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_qmi_filter_mapping_ei[] = {
	IPA_QMI_U32(ipa_qmi_filter_mapping, identifier, 0),
	IPA_QMI_U32(ipa_qmi_filter_mapping, handle, 0),
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_qmi_filter_index_ei[] = {
	IPA_QMI_U32(ipa_qmi_filter_index, handle, 0),
	IPA_QMI_U32(ipa_qmi_filter_index, index, 0),
	{ .data_type = QMI_EOTI },
};

const struct qmi_elem_info ipa_qmi_install_filter_req_ei[] = {
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_install_filter_req, rule,
			  0x10, 1, ipa_qmi_filter_spec_ei),
	IPA_QMI_OPT_U32(ipa_qmi_install_filter_req, source_pipe, 0x11),
	IPA_QMI_OPT_U32(ipa_qmi_install_filter_req, ipv4_count, 0x12),
	IPA_QMI_OPT_U32(ipa_qmi_install_filter_req, ipv6_count, 0x13),
	IPA_QMI_OPT_ARRAY(QMI_UNSIGNED_4_BYTE, ipa_qmi_install_filter_req, xlat,
			  0x14, 1, NULL),
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_install_filter_req, rule_ex,
			  0x15, 1, ipa_qmi_filter_spec_ex_ei),
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_install_filter_req, rule_ex2,
			  0x16, 1, ipa_qmi_filter_spec_ex_ei),
	IPA_QMI_OPT_ARRAY(QMI_UNSIGNED_4_BYTE, ipa_qmi_install_filter_req,
			  firewall, 0x17, 1, NULL),
	{ .data_type = QMI_EOTI },
};

const struct qmi_elem_info ipa_qmi_install_filter_rsp_ei[] = {
	IPA_QMI_STRUCT(ipa_qmi_install_filter_rsp, rsp, 0x02,
		       qmi_response_type_v01_ei),
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_install_filter_rsp, mapping,
			  0x10, 1, ipa_qmi_filter_mapping_ei),
	IPA_QMI_OPT_ARRAY(QMI_UNSIGNED_4_BYTE, ipa_qmi_install_filter_rsp,
			  rule_id, 0x11, 1, NULL),
	{ .data_type = QMI_EOTI },
};

const struct qmi_elem_info ipa_qmi_install_filter_ex_req_ei[] = {
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_install_filter_ex_req, rule_ex,
			  0x10, 1, ipa_qmi_filter_spec_ex_ei),
	IPA_QMI_OPT_U32(ipa_qmi_install_filter_ex_req, source_pipe, 0x11),
	IPA_QMI_OPT_U32(ipa_qmi_install_filter_ex_req, ipv4_count, 0x12),
	IPA_QMI_OPT_U32(ipa_qmi_install_filter_ex_req, ipv6_count, 0x13),
	IPA_QMI_OPT_ARRAY(QMI_UNSIGNED_4_BYTE, ipa_qmi_install_filter_ex_req, xlat,
			  0x14, 1, NULL),
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_install_filter_ex_req, rule_ex2,
			  0x15, 1, ipa_qmi_filter_spec_ex_ei),
	IPA_QMI_OPT_ARRAY(QMI_UNSIGNED_4_BYTE, ipa_qmi_install_filter_ex_req,
			  firewall, 0x16, 1, NULL),
	{ .data_type = QMI_EOTI },
};

const struct qmi_elem_info ipa_qmi_install_filter_ex_rsp_ei[] = {
	IPA_QMI_STRUCT(ipa_qmi_install_filter_ex_rsp, rsp, 0x02,
		       qmi_response_type_v01_ei),
	IPA_QMI_OPT_ARRAY(QMI_UNSIGNED_4_BYTE, ipa_qmi_install_filter_ex_rsp,
			  rule_id, 0x10, 1, NULL),
	{ .data_type = QMI_EOTI },
};

const struct qmi_elem_info ipa_qmi_filter_installed_req_ei[] = {
	IPA_QMI_U32(ipa_qmi_filter_installed_req, source_pipe, 0x01),
	IPA_QMI_ELEM(QMI_UNSIGNED_2_BYTE, NO_ARRAY, ipa_qmi_filter_installed_req,
		     status, 0x02, sizeof(u16), 1, NULL),
	IPA_QMI_COUNT(ipa_qmi_filter_installed_req, filter_index, 0x03, 1),
	IPA_QMI_ARRAY(QMI_STRUCT, VAR_LEN_ARRAY, ipa_qmi_filter_installed_req,
		      filter_index, 0x03, ipa_qmi_filter_index_ei),
	IPA_QMI_OPT_U32(ipa_qmi_filter_installed_req, embedded_pipe, 0x10),
	IPA_QMI_OPT(ipa_qmi_filter_installed_req, retain_header, 0x11),
	IPA_QMI_U8(ipa_qmi_filter_installed_req, retain_header, 0x11),
	IPA_QMI_OPT_U32(ipa_qmi_filter_installed_req, embedded_mux, 0x12),
	IPA_QMI_OPT_U32(ipa_qmi_filter_installed_req, ipv4_count, 0x13),
	IPA_QMI_OPT_U32(ipa_qmi_filter_installed_req, ipv6_count, 0x14),
	IPA_QMI_OPT_U32(ipa_qmi_filter_installed_req, ipv4_start, 0x15),
	IPA_QMI_OPT_U32(ipa_qmi_filter_installed_req, ipv6_start, 0x16),
	IPA_QMI_OPT_ARRAY(QMI_UNSIGNED_4_BYTE, ipa_qmi_filter_installed_req,
			  rule_id, 0x17, 1, NULL),
	IPA_QMI_OPT_ARRAY(QMI_UNSIGNED_4_BYTE, ipa_qmi_filter_installed_req,
			  dst_pipe, 0x18, 1, NULL),
	IPA_QMI_OPT_ARRAY(QMI_UNSIGNED_4_BYTE, ipa_qmi_filter_installed_req,
			  rule_id_ex, 0x19, 4, NULL),
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_qmi_pipe_stats_ei[] = {
	IPA_QMI_U32(ipa_qmi_pipe_stats, pipe_index, 0),
	IPA_QMI_U64(ipa_qmi_pipe_stats, num_ipv4_packets, 0),
	IPA_QMI_U64(ipa_qmi_pipe_stats, num_ipv4_bytes, 0),
	IPA_QMI_U64(ipa_qmi_pipe_stats, num_ipv6_packets, 0),
	IPA_QMI_U64(ipa_qmi_pipe_stats, num_ipv6_bytes, 0),
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_qmi_filter_rule_stats_ei[] = {
	IPA_QMI_U32(ipa_qmi_filter_rule_stats, filter_rule_index, 0),
	IPA_QMI_U64(ipa_qmi_filter_rule_stats, num_packets, 0),
	{ .data_type = QMI_EOTI },
};

const struct qmi_elem_info ipa_qmi_get_data_stats_req_ei[] = {
	IPA_QMI_ENUM_TLV(ipa_qmi_get_data_stats_req, ipa_stats_type, 0x01),
	IPA_QMI_OPT_U8(ipa_qmi_get_data_stats_req, reset_stats, 0x10),
	{ .data_type = QMI_EOTI },
};

const struct qmi_elem_info ipa_qmi_get_data_stats_rsp_ei[] = {
	IPA_QMI_STRUCT(ipa_qmi_get_data_stats_rsp, rsp, 0x02,
		       qmi_response_type_v01_ei),
	IPA_QMI_OPT(ipa_qmi_get_data_stats_rsp, ipa_stats_type, 0x10),
	IPA_QMI_ENUM_TLV(ipa_qmi_get_data_stats_rsp, ipa_stats_type, 0x10),
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_get_data_stats_rsp,
			  ul_src_pipe_stats, 0x11, 1, ipa_qmi_pipe_stats_ei),
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_get_data_stats_rsp,
			  dl_dst_pipe_stats, 0x12, 1, ipa_qmi_pipe_stats_ei),
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_get_data_stats_rsp,
			  dl_filter_rule_stats, 0x13, 1,
			  ipa_qmi_filter_rule_stats_ei),
	{ .data_type = QMI_EOTI },
};

static const struct qmi_elem_info ipa_qmi_apn_quota_ei[] = {
	IPA_QMI_U32(ipa_qmi_apn_quota, mux_id, 0),
	IPA_QMI_U64(ipa_qmi_apn_quota, num_mbytes, 0),
	{ .data_type = QMI_EOTI },
};

const struct qmi_elem_info ipa_qmi_set_data_quota_req_ei[] = {
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_set_data_quota_req, apn_quota,
			  0x10, 1, ipa_qmi_apn_quota_ei),
	{ .data_type = QMI_EOTI },
};

const struct qmi_elem_info ipa_qmi_stop_data_quota_req_ei[] = {
	{ .data_type = QMI_EOTI },
};

const struct qmi_elem_info ipa_qmi_add_offload_conn_req_ei[] = {
	IPA_QMI_OPT_U32(ipa_qmi_add_offload_conn_req, ipv4_count, 0x10),
	IPA_QMI_OPT_U32(ipa_qmi_add_offload_conn_req, ipv6_count, 0x11),
	IPA_QMI_OPT_ARRAY(QMI_UNSIGNED_4_BYTE, ipa_qmi_add_offload_conn_req,
			  xlat, 0x12, 1, NULL),
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_add_offload_conn_req, rule_ex2,
			  0x13, 1, ipa_qmi_filter_spec_ex_ei),
	IPA_QMI_OPT_U32(ipa_qmi_add_offload_conn_req, embedded_mux, 0x14),
	IPA_QMI_OPT_U8(ipa_qmi_add_offload_conn_req, default_mhi_path, 0x15),
	{ .data_type = QMI_EOTI },
};

const struct qmi_elem_info ipa_qmi_add_offload_conn_rsp_ei[] = {
	IPA_QMI_STRUCT(ipa_qmi_add_offload_conn_rsp, rsp, 0x02,
		       qmi_response_type_v01_ei),
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_add_offload_conn_rsp, mapping,
			  0x10, 1, ipa_qmi_filter_mapping_ei),
	{ .data_type = QMI_EOTI },
};

const struct qmi_elem_info ipa_qmi_rmv_offload_conn_req_ei[] = {
	IPA_QMI_OPT_ARRAY(QMI_STRUCT, ipa_qmi_rmv_offload_conn_req, mapping,
			  0x10, 1, ipa_qmi_filter_mapping_ei),
	IPA_QMI_OPT_U8(ipa_qmi_rmv_offload_conn_req, clean_all, 0x11),
	{ .data_type = QMI_EOTI },
};
