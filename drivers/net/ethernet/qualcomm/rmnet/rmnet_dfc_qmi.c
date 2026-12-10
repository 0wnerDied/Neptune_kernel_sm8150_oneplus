// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2018-2020, The Linux Foundation. All rights reserved. */
#include <linux/soc/qcom/qmi.h>
#include <linux/workqueue.h>
#include "rmnet_config.h"

#define DFC_SERVICE_ID 0x4e
#define DFC_SERVICE_VERSION 1
#define DFC_BIND_CLIENT 0x20
#define DFC_INDICATION_REGISTER 0x01
#define DFC_FLOW_STATUS_IND 0x22
#define DFC_TX_LINK_STATUS_IND 0x24
#define DFC_MAX_MESSAGE_LEN 543
#define DFC_MAX_BEARERS_V01 16
#define DFC_MAX_QOS_ID_V01 2
#define DFC_TIMEOUT msecs_to_jiffies(1000)

struct data_ep_id_type_v01 {
	u32 ep_type;
	u32 iface_id;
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

static const struct qmi_elem_info dfc_response_ei[] = {
	{
		.data_type = QMI_STRUCT,
		.elem_len = 1,
		.elem_size = sizeof(struct qmi_response_type_v01),
		.tlv_type = 2,
		.ei_array = qmi_response_type_v01_ei,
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
	struct qmi_response_type_v01 response = {};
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

	return response.result == QMI_RESULT_SUCCESS_V01 ? 0 : -EIO;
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
	if (!ret)
		return;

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

	scoped_guard(spinlock_bh, &client->lock) {
		if (client->server.sq_node != service->node ||
		    client->server.sq_port != service->port)
			return;

		client->server.sq_port = 0;
		client->bound = false;
		client->generation++;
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

	for (i = 0; i < ind->bearer_info_len; i++) {
		bearer = &ind->bearer_info[i];
		rmnet_dfc_tx_status(client->port, bearer->mux_id, bearer->bearer_id,
				    client->index, !!ind->tx_status);
	}
}

static const struct qmi_ops dfc_qmi_ops = {
	.new_server = dfc_new_server,
	.del_server = dfc_del_server,
};

static const struct qmi_msg_handler dfc_qmi_handlers[] = {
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
	qmi_handle_release(&client->qmi);
	rmnet_dfc_client_down(client->port, client->index);
	kfree(client);
}
