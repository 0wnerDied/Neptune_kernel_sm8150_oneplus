// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2018-2020, The Linux Foundation. All rights reserved. */
#include <linux/soc/qcom/qmi.h>
#include <linux/workqueue.h>
#include "rmnet_config.h"
#include "rmnet_map.h"

#define DFC_SERVICE_ID 0x4e
#define DFC_SERVICE_VERSION 1
#define DFC_BIND_CLIENT 0x20
#define DFC_INDICATION_REGISTER 0x01
#define DFC_FLOW_STATUS_IND 0x22
#define DFC_GET_FLOW_STATUS 0x23
#define DFC_TX_LINK_STATUS_IND 0x24
#define DFC_MAX_MESSAGE_LEN 543
#define DFC_MAX_BEARERS_V01 16
#define DFC_MAX_QOS_ID_V01 2
#define DFC_TIMEOUT msecs_to_jiffies(1000)

#define WDA_SERVICE_ID 0x1a
#define WDA_SERVICE_VERSION 1
#define WDA_SET_POWERSAVE_CONFIG 0x2d
#define WDA_SET_POWERSAVE_MODE 0x2e
#define WDA_FLOW_CONTROL BIT(1)
#define WDA_ALL_NOTIFICATIONS GENMASK(30, 0)
#define WDA_IDLE_INTERVAL msecs_to_jiffies(1000)

enum wda_activity {
	WDA_BUSY,
	WDA_IDLE,
	WDA_ASLEEP,
};

struct data_ep_id_type_v01 {
	u32 ep_type;
	u32 iface_id;
};

struct wda_config {
	struct data_ep_id_type_v01 ep;
	u32 mask;
};

struct dfc_response {
	struct qmi_response_type_v01 status;
	u8 mask_valid;
	u32 mask;
};

struct dfc_bind_client_req_msg_v01 {
	u8 ep_id_valid;
	struct data_ep_id_type_v01 ep_id;
};

struct dfc_indication_register_req_msg_v01 {
	u8 report_flow_status_valid;
	u8 report_flow_status;
	u8 report_tx_link_status_valid;
	u8 report_tx_link_status;
};

struct rmnet_dfc_client {
	struct rmnet_port *port;
	struct qmi_handle qmi;
	struct delayed_work connect;
	spinlock_t lock; /* Protects server, generation and bound. */
	struct sockaddr_qrtr server;
	u32 generation;
	u32 ep_type;
	u32 iface_id;
	u8 index;
	bool bound;
	bool subscribed;
	struct sockaddr_qrtr wda_server;
	u32 wda_generation;
	u32 wda_configured;
	bool wda_lookup;
};

enum dfc_ip_type_enum_v01 {
	DFC_IP_TYPE_ENUM_MIN_ENUM_VAL_V01 = -2147483647,
	DFC_IPV4_TYPE_V01 = 0x4,
	DFC_IPV6_TYPE_V01 = 0x6,
	DFC_IP_TYPE_ENUM_MAX_ENUM_VAL_V01 = 2147483647
};

struct dfc_qos_id_type_v01 {
	u32 qos_id;
	enum dfc_ip_type_enum_v01 ip_type;
};

struct dfc_flow_status_info_type_v01 {
	u8 subs_id;
	u8 mux_id;
	u8 bearer_id;
	u32 num_bytes;
	u16 seq_num;
	u32 qos_ids_len;
	struct dfc_qos_id_type_v01 qos_ids[DFC_MAX_QOS_ID_V01];
	u8 rx_bytes_valid;
	u32 rx_bytes;
};

struct dfc_ancillary_info_type_v01 {
	u8 subs_id;
	u8 mux_id;
	u8 bearer_id;
	u32 reserved;
};

struct dfc_flow_status_ind_msg_v01 {
	u8 response_valid;
	struct qmi_response_type_v01 response;
	u8 flow_status_valid;
	u32 flow_status_len;
	struct dfc_flow_status_info_type_v01 flow_status[DFC_MAX_BEARERS_V01];
	u8 eod_ack_reqd_valid;
	u8 eod_ack_reqd;
	u8 ancillary_info_valid;
	u32 ancillary_info_len;
	struct dfc_ancillary_info_type_v01 ancillary_info[DFC_MAX_BEARERS_V01];
};

struct dfc_bearer_info_type_v01 {
	u8 subs_id;
	u8 mux_id;
	u8 bearer_id;
	enum dfc_ip_type_enum_v01 ip_type;
};

struct dfc_tx_link_status_ind_msg_v01 {
	u8 tx_status;
	u8 bearer_info_valid;
	u32 bearer_info_len;
	struct dfc_bearer_info_type_v01 bearer_info[DFC_MAX_BEARERS_V01];
};

static const struct qmi_elem_info data_ep_id_type_v01_ei[] = {
	{
		.data_type = QMI_SIGNED_4_BYTE_ENUM,
		.elem_len = 1,
		.elem_size = sizeof(u32),
		.offset = offsetof(struct data_ep_id_type_v01, ep_type),
	},
	{
		.data_type = QMI_UNSIGNED_4_BYTE,
		.elem_len = 1,
		.elem_size = sizeof(u32),
		.offset = offsetof(struct data_ep_id_type_v01, iface_id),
	},
	{}
};

static const struct qmi_elem_info wda_config_ei[] = {
	{
		.data_type = QMI_STRUCT,
		.elem_len = 1,
		.elem_size = sizeof(struct data_ep_id_type_v01),
		.tlv_type = 1,
		.offset = offsetof(struct wda_config, ep),
		.ei_array = data_ep_id_type_v01_ei,
	},
	{
		.data_type = QMI_SIGNED_4_BYTE_ENUM,
		.elem_len = 1,
		.elem_size = sizeof(u32),
		.tlv_type = 0x10,
		.offset = offsetof(struct wda_config, mask),
	},
	{}
};

static const struct qmi_elem_info wda_mode_ei[] = {
	{
		.data_type = QMI_UNSIGNED_1_BYTE,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.tlv_type = 1,
	},
	{}
};

static const struct qmi_elem_info dfc_response_ei[] = {
	{
		.data_type = QMI_STRUCT,
		.elem_len = 1,
		.elem_size = sizeof(struct qmi_response_type_v01),
		.tlv_type = 2,
		.ei_array = qmi_response_type_v01_ei,
	},
	{
		.data_type = QMI_OPT_FLAG,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.tlv_type = 0x10,
		.offset = offsetof(struct dfc_response, mask_valid),
	},
	{
		.data_type = QMI_SIGNED_4_BYTE_ENUM,
		.elem_len = 1,
		.elem_size = sizeof(u32),
		.tlv_type = 0x10,
		.offset = offsetof(struct dfc_response, mask),
	},
	{}
};

static const struct qmi_elem_info dfc_qos_id_type_v01_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.offset		= offsetof(struct dfc_qos_id_type_v01,
					   qos_id),
	},
	{
		.data_type	= QMI_SIGNED_4_BYTE_ENUM,
		.elem_len	= 1,
		.elem_size	= sizeof(enum dfc_ip_type_enum_v01),
		.offset		= offsetof(struct dfc_qos_id_type_v01,
					   ip_type),
	},
	{},
};

static const struct qmi_elem_info dfc_flow_status_info_type_v01_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.offset		= offsetof(struct dfc_flow_status_info_type_v01,
					   subs_id),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.offset		= offsetof(struct dfc_flow_status_info_type_v01,
					   mux_id),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.offset		= offsetof(struct dfc_flow_status_info_type_v01,
					   bearer_id),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.offset		= offsetof(struct dfc_flow_status_info_type_v01,
					   num_bytes),
	},
	{
		.data_type	= QMI_UNSIGNED_2_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u16),
		.offset		= offsetof(struct dfc_flow_status_info_type_v01,
					   seq_num),
	},
	{
		.data_type	= QMI_DATA_LEN,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.offset		= offsetof(struct dfc_flow_status_info_type_v01,
					   qos_ids_len),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= DFC_MAX_QOS_ID_V01,
		.elem_size	= sizeof(struct dfc_qos_id_type_v01),
		.array_type	= VAR_LEN_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct dfc_flow_status_info_type_v01,
					   qos_ids),
		.ei_array	= dfc_qos_id_type_v01_ei,
	},
	{},
};

static const struct qmi_elem_info dfc_ancillary_info_type_v01_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.offset		= offsetof(struct dfc_ancillary_info_type_v01,
					   subs_id),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.offset		= offsetof(struct dfc_ancillary_info_type_v01,
					   mux_id),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.offset		= offsetof(struct dfc_ancillary_info_type_v01,
					   bearer_id),
	},
	{
		.data_type	= QMI_UNSIGNED_4_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u32),
		.offset		= offsetof(struct dfc_ancillary_info_type_v01,
					   reserved),
	},
	{},
};

static const struct qmi_elem_info dfc_bind_client_req_msg_v01_ei[] = {
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct dfc_bind_client_req_msg_v01,
					   ep_id_valid),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= 1,
		.elem_size	= sizeof(struct data_ep_id_type_v01),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct dfc_bind_client_req_msg_v01,
					   ep_id),
		.ei_array	= data_ep_id_type_v01_ei,
	},
	{},
};

static const struct qmi_elem_info dfc_indication_register_req_msg_v01_ei[] = {
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct dfc_indication_register_req_msg_v01,
					   report_flow_status_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct dfc_indication_register_req_msg_v01,
					   report_flow_status),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x11,
		.offset		= offsetof(struct dfc_indication_register_req_msg_v01,
					   report_tx_link_status_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x11,
		.offset		= offsetof(struct dfc_indication_register_req_msg_v01,
					   report_tx_link_status),
	},
	{},
};

static const struct qmi_elem_info dfc_get_flow_status_resp_v01_ei[] = {
	{
		.data_type = QMI_OPT_FLAG,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.tlv_type = 0x02,
		.offset = offsetof(struct dfc_flow_status_ind_msg_v01,
				   response_valid),
	},
	{
		.data_type = QMI_STRUCT,
		.elem_len = 1,
		.elem_size = sizeof(struct qmi_response_type_v01),
		.tlv_type = 0x02,
		.offset = offsetof(struct dfc_flow_status_ind_msg_v01,
				   response),
		.ei_array = qmi_response_type_v01_ei,
	},
	{
		.data_type = QMI_OPT_FLAG,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.tlv_type = 0x10,
		.offset = offsetof(struct dfc_flow_status_ind_msg_v01,
				   flow_status_valid),
	},
	{
		.data_type = QMI_DATA_LEN,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.tlv_type = 0x10,
		.offset = offsetof(struct dfc_flow_status_ind_msg_v01,
				   flow_status_len),
	},
	{
		.data_type = QMI_STRUCT,
		.elem_len = DFC_MAX_BEARERS_V01,
		.elem_size = sizeof(struct dfc_flow_status_info_type_v01),
		.array_type = VAR_LEN_ARRAY,
		.tlv_type = 0x10,
		.offset = offsetof(struct dfc_flow_status_ind_msg_v01,
				   flow_status),
		.ei_array = dfc_flow_status_info_type_v01_ei,
	},
	{
		.data_type = QMI_OPT_FLAG,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.tlv_type = 0x11,
		.offset = offsetof(struct dfc_flow_status_ind_msg_v01,
				   ancillary_info_valid),
	},
	{
		.data_type = QMI_DATA_LEN,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.tlv_type = 0x11,
		.offset = offsetof(struct dfc_flow_status_ind_msg_v01,
				   ancillary_info_len),
	},
	{
		.data_type = QMI_STRUCT,
		.elem_len = DFC_MAX_BEARERS_V01,
		.elem_size = sizeof(struct dfc_ancillary_info_type_v01),
		.array_type = VAR_LEN_ARRAY,
		.tlv_type = 0x11,
		.offset = offsetof(struct dfc_flow_status_ind_msg_v01,
				   ancillary_info),
		.ei_array = dfc_ancillary_info_type_v01_ei,
	},
	{},
};

static const struct qmi_elem_info dfc_flow_status_ind_v01_ei[] = {
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct dfc_flow_status_ind_msg_v01,
					   flow_status_valid),
	},
	{
		.data_type	= QMI_DATA_LEN,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct dfc_flow_status_ind_msg_v01,
					   flow_status_len),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= DFC_MAX_BEARERS_V01,
		.elem_size	= sizeof(struct
					 dfc_flow_status_info_type_v01),
		.array_type	= VAR_LEN_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct dfc_flow_status_ind_msg_v01,
					   flow_status),
		.ei_array	= dfc_flow_status_info_type_v01_ei,
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x11,
		.offset		= offsetof(struct dfc_flow_status_ind_msg_v01,
					   eod_ack_reqd_valid),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x11,
		.offset		= offsetof(struct dfc_flow_status_ind_msg_v01,
					   eod_ack_reqd),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x12,
		.offset		= offsetof(struct dfc_flow_status_ind_msg_v01,
					   ancillary_info_valid),
	},
	{
		.data_type	= QMI_DATA_LEN,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x12,
		.offset		= offsetof(struct dfc_flow_status_ind_msg_v01,
					   ancillary_info_len),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= DFC_MAX_BEARERS_V01,
		.elem_size	= sizeof(struct
					 dfc_ancillary_info_type_v01),
		.array_type	= VAR_LEN_ARRAY,
		.tlv_type	= 0x12,
		.offset		= offsetof(struct dfc_flow_status_ind_msg_v01,
					   ancillary_info),
		.ei_array	= dfc_ancillary_info_type_v01_ei,
	},
	{},
};

static const struct qmi_elem_info dfc_bearer_info_type_v01_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.offset		= offsetof(struct dfc_bearer_info_type_v01,
					   subs_id),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.offset		= offsetof(struct dfc_bearer_info_type_v01,
					   mux_id),
	},
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.offset		= offsetof(struct dfc_bearer_info_type_v01,
					   bearer_id),
	},
	{
		.data_type	= QMI_SIGNED_4_BYTE_ENUM,
		.elem_len	= 1,
		.elem_size	= sizeof(enum dfc_ip_type_enum_v01),
		.offset		= offsetof(struct dfc_bearer_info_type_v01,
					   ip_type),
	},
	{},
};

static const struct qmi_elem_info dfc_tx_link_status_ind_v01_ei[] = {
	{
		.data_type	= QMI_UNSIGNED_1_BYTE,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x01,
		.offset		= offsetof(struct dfc_tx_link_status_ind_msg_v01,
					   tx_status),
	},
	{
		.data_type	= QMI_OPT_FLAG,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct dfc_tx_link_status_ind_msg_v01,
					   bearer_info_valid),
	},
	{
		.data_type	= QMI_DATA_LEN,
		.elem_len	= 1,
		.elem_size	= sizeof(u8),
		.tlv_type	= 0x10,
		.offset		= offsetof(struct dfc_tx_link_status_ind_msg_v01,
					   bearer_info_len),
	},
	{
		.data_type	= QMI_STRUCT,
		.elem_len	= DFC_MAX_BEARERS_V01,
		.elem_size	= sizeof(struct
					 dfc_bearer_info_type_v01),
		.array_type	= VAR_LEN_ARRAY,
		.tlv_type	= 0x10,
		.offset		= offsetof(struct dfc_tx_link_status_ind_msg_v01,
					   bearer_info),
		.ei_array	= dfc_bearer_info_type_v01_ei,
	},
	{},
};

static int dfc_request(struct rmnet_dfc_client *client, struct sockaddr_qrtr *addr,
		       unsigned int id, unsigned int len,
		       const struct qmi_elem_info *ei, const void *request)
{
	struct dfc_response response = { .status.result = QMI_RESULT_FAILURE_V01 };
	struct qmi_txn txn;
	int ret;

	ret = qmi_txn_init(&client->qmi, &txn, dfc_response_ei, &response);
	if (ret < 0)
		return ret;

	ret = qmi_send_request(&client->qmi, addr, &txn, id, len, ei, request);
	if (ret < 0) {
		qmi_txn_cancel(&txn);
		return ret;
	}

	ret = qmi_txn_wait(&txn, DFC_TIMEOUT);
	if (ret < 0)
		return ret;

	if (response.status.result != QMI_RESULT_SUCCESS_V01)
		return -EIO;
	if (id == WDA_SET_POWERSAVE_CONFIG && response.mask_valid &&
	    !(response.mask & WDA_FLOW_CONTROL))
		return -EOPNOTSUPP;
	return 0;
}

static void dfc_connect(struct work_struct *work)
{
	struct rmnet_dfc_client *client = container_of(to_delayed_work(work),
						     struct rmnet_dfc_client, connect);
	struct dfc_bind_client_req_msg_v01 bind = {
		.ep_id_valid = 1,
		.ep_id = { .ep_type = client->ep_type, .iface_id = client->iface_id },
	};
	struct dfc_indication_register_req_msg_v01 subscribe = {
		.report_flow_status_valid = 1,
		.report_flow_status = 1,
		.report_tx_link_status_valid = 1,
		.report_tx_link_status = 1,
	};
	struct sockaddr_qrtr addr;
	u32 generation;
	int ret;

	scoped_guard(spinlock_bh, &client->lock) {
		addr = client->server;
		generation = client->generation;
	}
	if (!addr.sq_port)
		return;

	ret = dfc_request(client, &addr, DFC_BIND_CLIENT, 11,
			  dfc_bind_client_req_msg_v01_ei, &bind);
	if (ret)
		goto retry;

	scoped_guard(spinlock_bh, &client->lock) {
		if (generation != client->generation)
			return;
		client->bound = true;
	}

	ret = dfc_request(client, &addr, DFC_INDICATION_REGISTER, 8,
			  dfc_indication_register_req_msg_v01_ei, &subscribe);
	if (!ret) {
		guard(spinlock_bh)(&client->lock);
		if (generation != client->generation)
			return;
		client->subscribed = true;
		if (client->wda_server.sq_port)
			mod_delayed_work(system_power_efficient_wq, &client->port->wda_work, 0);
		return;
	}

retry:
	scoped_guard(spinlock_bh, &client->lock) {
		if (generation != client->generation)
			return;
		client->bound = false;
		rmnet_dfc_client_down(client->port, client->index);
		mod_delayed_work(system_power_efficient_wq, &client->connect, DFC_TIMEOUT);
	}
}

static int dfc_new_server(struct qmi_handle *qmi, struct qmi_service *service)
{
	struct rmnet_dfc_client *client = container_of(qmi, struct rmnet_dfc_client, qmi);

	if (service->service == WDA_SERVICE_ID) {
		guard(spinlock_bh)(&client->lock);
		if (client->wda_server.sq_port)
			return -EALREADY;
		client->wda_server.sq_family = AF_QIPCRTR;
		client->wda_server.sq_node = service->node;
		client->wda_server.sq_port = service->port;
		client->wda_generation++;
		if (client->subscribed)
			mod_delayed_work(system_power_efficient_wq, &client->port->wda_work, 0);
		return 0;
	}

	scoped_guard(spinlock_bh, &client->lock) {
		if (client->server.sq_port)
			return -EALREADY;

		client->server.sq_family = AF_QIPCRTR;
		client->server.sq_node = service->node;
		client->server.sq_port = service->port;
		client->generation++;
	}
	mod_delayed_work(system_power_efficient_wq, &client->connect, 0);

	return 0;
}

static void dfc_del_server(struct qmi_handle *qmi, struct qmi_service *service)
{
	struct rmnet_dfc_client *client = container_of(qmi, struct rmnet_dfc_client, qmi);

	if (service->service == WDA_SERVICE_ID) {
		guard(spinlock_bh)(&client->lock);
		client->wda_server.sq_port = 0;
		mod_delayed_work(system_power_efficient_wq, &client->port->wda_work, 0);
		return;
	}

	scoped_guard(spinlock_bh, &client->lock) {
		if (client->server.sq_node != service->node ||
		    client->server.sq_port != service->port)
			return;

		client->server.sq_port = 0;
		client->bound = false;
		client->subscribed = false;
		client->generation++;
		if (client->wda_server.sq_port)
			mod_delayed_work(system_power_efficient_wq, &client->port->wda_work, 0);
	}
	rmnet_dfc_client_down(client->port, client->index);
}

static bool dfc_is_bound(struct rmnet_dfc_client *client, const struct sockaddr_qrtr *addr)
{
	guard(spinlock_bh)(&client->lock);
	return client->bound && client->server.sq_node == addr->sq_node &&
	       client->server.sq_port == addr->sq_port;
}

static void dfc_flow_status(struct qmi_handle *qmi, struct sockaddr_qrtr *addr,
			    struct qmi_txn *txn, const void *decoded)
{
	struct rmnet_dfc_client *client = container_of(qmi, struct rmnet_dfc_client, qmi);
	const struct dfc_flow_status_ind_msg_v01 *ind = decoded;
	const struct dfc_flow_status_info_type_v01 *status;
	const struct dfc_ancillary_info_type_v01 *anc;
	unsigned int i, j;
	bool ack;
	u32 flags;

	if (!dfc_is_bound(client, addr) || !ind->flow_status_valid)
		return;

	if (!ind->response_valid)
		WRITE_ONCE(client->port->wda_dl_msg, true);
	ack = ind->eod_ack_reqd_valid && ind->eod_ack_reqd;
	for (i = 0; i < ind->flow_status_len; i++) {
		status = &ind->flow_status[i];
		flags = 0;
		for (j = 0; ind->ancillary_info_valid && j < ind->ancillary_info_len; j++) {
			anc = &ind->ancillary_info[j];
			if (anc->mux_id == status->mux_id && anc->bearer_id == status->bearer_id) {
				flags = anc->reserved;
				break;
			}
		}

		rmnet_dfc_grant(client->port, status->mux_id, status->bearer_id,
				client->index, status->num_bytes, status->seq_num, ack, flags);
	}
}

static void dfc_tx_link_status(struct qmi_handle *qmi, struct sockaddr_qrtr *addr,
			       struct qmi_txn *txn, const void *decoded)
{
	struct rmnet_dfc_client *client = container_of(qmi, struct rmnet_dfc_client, qmi);
	const struct dfc_tx_link_status_ind_msg_v01 *ind = decoded;
	const struct dfc_bearer_info_type_v01 *bearer;
	unsigned int i;

	if (!dfc_is_bound(client, addr) || !ind->bearer_info_valid)
		return;

	WRITE_ONCE(client->port->wda_dl_msg, true);
	for (i = 0; i < ind->bearer_info_len; i++) {
		bearer = &ind->bearer_info[i];
		rmnet_dfc_tx_status(client->port, bearer->mux_id, bearer->bearer_id,
				    client->index, !!ind->tx_status);
	}
}

/* Apply snapshots on the QMI receive queue before later indications. */
static void dfc_query_response(struct qmi_handle *qmi, struct sockaddr_qrtr *addr,
			       struct qmi_txn *txn, const void *decoded)
{
	struct rmnet_dfc_client *client = container_of(qmi, struct rmnet_dfc_client, qmi);
	const struct dfc_flow_status_ind_msg_v01 *resp = decoded;
	const u32 *generation = txn->dest;

	if (!dfc_is_bound(client, addr) || *generation != client->generation)
		return;

	txn->result = -EIO;
	if (resp->response_valid && resp->response.result == QMI_RESULT_SUCCESS_V01) {
		dfc_flow_status(qmi, addr, txn, decoded);
		txn->result = 0;
	}
	complete(&txn->completion);
}

static const struct qmi_ops dfc_qmi_ops = {
	.new_server = dfc_new_server,
	.del_server = dfc_del_server,
};

static const struct qmi_msg_handler dfc_qmi_handlers[] = {
	{
		.type = QMI_RESPONSE,
		.msg_id = DFC_GET_FLOW_STATUS,
		.ei = dfc_get_flow_status_resp_v01_ei,
		.decoded_size = sizeof(struct dfc_flow_status_ind_msg_v01),
		.fn = dfc_query_response,
	},
	{
		.type = QMI_INDICATION,
		.msg_id = DFC_FLOW_STATUS_IND,
		.ei = dfc_flow_status_ind_v01_ei,
		.decoded_size = sizeof(struct dfc_flow_status_ind_msg_v01),
		.fn = dfc_flow_status,
	},
	{
		.type = QMI_INDICATION,
		.msg_id = DFC_TX_LINK_STATUS_IND,
		.ei = dfc_tx_link_status_ind_v01_ei,
		.decoded_size = sizeof(struct dfc_tx_link_status_ind_msg_v01),
		.fn = dfc_tx_link_status,
	},
	{},
};

static int dfc_query(struct rmnet_dfc_client *client)
{
	struct sockaddr_qrtr addr;
	struct qmi_txn txn;
	u32 generation;
	int ret;

	scoped_guard(spinlock_bh, &client->lock) {
		if (!client->subscribed)
			return 0;
		addr = client->server;
		generation = client->generation;
	}

	ret = qmi_txn_init(&client->qmi, &txn, NULL, &generation);
	if (ret < 0)
		return ret;

	/* Omitting the bearer list asks for all flows. */
	ret = qmi_send_request(&client->qmi, &addr, &txn, DFC_GET_FLOW_STATUS, 0, NULL, NULL);
	if (ret < 0) {
		qmi_txn_cancel(&txn);
		return ret;
	}

	return qmi_txn_wait(&txn, DFC_TIMEOUT);
}

static int wda_disable(struct rmnet_dfc_client *client)
{
	struct sockaddr_qrtr addr;
	u8 mode = 0;

	scoped_guard(spinlock_bh, &client->lock) {
		if (!client->wda_server.sq_port ||
		    client->wda_generation != client->wda_configured)
			return 0;
		addr = client->wda_server;
	}

	return dfc_request(client, &addr, WDA_SET_POWERSAVE_MODE, 4, wda_mode_ei, &mode);
}

static void wda_work(struct work_struct *work)
{
	struct rmnet_port *port = container_of(to_delayed_work(work),
					       struct rmnet_port, wda_work);
	struct rmnet_dfc_client *client;
	struct sockaddr_qrtr addr;
	bool subscribed, dl_msg;
	u32 generation;
	u8 mode = 1;
	int ret, i;

	guard(mutex)(&port->dfc_lock);
	if (port->wda_state == WDA_QUERY)
		goto query;
	client = port->dfc_clients[0];
	if (!client)
		return;
	if (port->wda_state == WDA_RESUME)
		goto resume;

	scoped_guard(spinlock_bh, &client->lock) {
		addr = client->wda_server;
		generation = client->wda_generation;
		subscribed = client->subscribed;
	}
	if (!addr.sq_port || !subscribed)
		return;

	if (client->wda_configured != generation) {
		struct wda_config cfg = {
			.ep = { client->ep_type, client->iface_id },
			.mask = READ_ONCE(port->data_format) & RMNET_DL_MARKER_FLAGS ?
				WDA_ALL_NOTIFICATIONS : WDA_FLOW_CONTROL,
		};

		ret = dfc_request(client, &addr, WDA_SET_POWERSAVE_CONFIG, 18,
				  wda_config_ei, &cfg);
		if (ret == -EOPNOTSUPP || ret == -EIO)
			return;
		if (!ret) {
			client->wda_configured = generation;
			atomic_set(&port->wda_activity, WDA_IDLE);
		}
		goto rearm;
	}

	dl_msg = xchg(&port->wda_dl_msg, false);
	if (atomic_xchg(&port->wda_activity, WDA_IDLE) == WDA_BUSY)
		goto rearm;
	if (!dl_msg && !rmnet_dfc_powersave_flows(port, RMNET_DFC_CHECK_ENABLED))
		goto rearm;

	/* A missing reply may still mean the modem entered power save. */
	port->wda_state = WDA_RESUME;
	ret = dfc_request(client, &addr, WDA_SET_POWERSAVE_MODE, 4, wda_mode_ei, &mode);
	if (ret == -EIO) {
		port->wda_state = WDA_ACTIVE;
		return;
	}
	if (ret)
		goto resume;

	WRITE_ONCE(port->wda_ignore_grant, true);
	if (atomic_cmpxchg(&port->wda_activity, WDA_IDLE, WDA_ASLEEP) != WDA_IDLE)
		goto resume;
	rmnet_dfc_powersave_flows(port, RMNET_DFC_RESET_GRANTS);
	return;

resume:
	WRITE_ONCE(port->wda_ignore_grant, false);
	if (wda_disable(client))
		goto rearm;
	port->wda_state = WDA_QUERY;
query:
	ret = 0;
	for (i = 0; i < ARRAY_SIZE(port->dfc_clients); i++)
		if (port->dfc_clients[i] && dfc_query(port->dfc_clients[i]))
			ret = -EAGAIN;
	if (!ret && rmnet_dfc_powersave_flows(port, RMNET_DFC_CHECK_RESTORED))
		port->wda_state = WDA_ACTIVE;
rearm:
	queue_delayed_work(system_power_efficient_wq, &port->wda_work, WDA_IDLE_INTERVAL);
}

void rmnet_wda_activity(struct rmnet_port *port)
{
	if (atomic_read(&port->wda_activity) != WDA_BUSY &&
	    atomic_xchg(&port->wda_activity, WDA_BUSY) == WDA_ASLEEP)
		mod_delayed_work(system_power_efficient_wq, &port->wda_work, 0);
}

void rmnet_dfc_init(struct rmnet_port *port)
{
	mutex_init(&port->dfc_lock);
	atomic_set(&port->wda_activity, WDA_BUSY);
	INIT_DELAYED_WORK(&port->wda_work, wda_work);
}

int rmnet_wda_lookup(struct rmnet_dfc_client *client)
{
	int ret;

	if (client->wda_lookup)
		return 0;

	ret = qmi_add_lookup(&client->qmi, WDA_SERVICE_ID, WDA_SERVICE_VERSION, 0);
	if (!ret)
		client->wda_lookup = true;
	return ret;
}

struct rmnet_dfc_client *rmnet_dfc_client_new(struct rmnet_port *port,
					      u32 instance, u32 ep_type,
					      u32 iface_id, u8 index)
{
	struct rmnet_dfc_client *client;
	int ret;

	client = kzalloc_obj(*client);
	if (!client)
		return ERR_PTR(-ENOMEM);

	spin_lock_init(&client->lock);
	INIT_DELAYED_WORK(&client->connect, dfc_connect);
	client->port = port;
	client->index = index;
	client->ep_type = ep_type;
	client->iface_id = iface_id;

	ret = qmi_handle_init(&client->qmi, DFC_MAX_MESSAGE_LEN, &dfc_qmi_ops,
			      dfc_qmi_handlers);
	if (ret)
		goto free_client;

	ret = qmi_add_lookup(&client->qmi, DFC_SERVICE_ID, DFC_SERVICE_VERSION,
			     instance);
	if (ret)
		goto release_handle;

	return client;

release_handle:
	qmi_handle_release(&client->qmi);
free_client:
	kfree(client);
	return ERR_PTR(ret);
}

void rmnet_dfc_client_destroy(struct rmnet_dfc_client *client)
{
	if (!client)
		return;

	disable_delayed_work_sync(&client->connect);
	if (client->wda_lookup) {
		struct rmnet_port *port = client->port;

		atomic_set(&port->wda_activity, WDA_BUSY);
		WRITE_ONCE(port->wda_ignore_grant, false);
		if (port->wda_state == WDA_RESUME)
			wda_disable(client);
		if (port->wda_state != WDA_ACTIVE) {
			port->wda_state = WDA_QUERY;
			mod_delayed_work(system_power_efficient_wq, &port->wda_work, 0);
		}
	}
	qmi_handle_release(&client->qmi);
	rmnet_dfc_client_down(client->port, client->index);
	kfree(client);
}
