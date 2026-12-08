// SPDX-License-Identifier: GPL-2.0-only

#include <linux/completion.h>
#include <linux/etherdevice.h>
#include <linux/jiffies.h>
#include <linux/net.h>
#include <linux/of.h>
#include <linux/oneplus/sm8150.h>
#include <linux/slab.h>
#include <linux/soc/qcom/qmi.h>
#include <linux/unaligned.h>
#include <soc/qcom/icnss.h>

#include "icnss_private.h"

#define DMS_SERVICE_ID			0x02
#define WLAN_QMI_SERVICE_VERSION	1
#define DMS_GET_MAC_ADDRESS		0x005c
#define DMS_MAC_DEVICE_WLAN		0
#define DMS_TLV_DEVICE			0x01
#define WLAN_QMI_TLV_RESULT			0x02
#define DMS_TLV_MAC_ADDRESS		0x10
#define WLAN_QMI_TLV_HEADER_LEN		3
#define DMS_GET_MAC_REQ_LEN		(WLAN_QMI_TLV_HEADER_LEN + sizeof(u32))
#define DMS_GET_MAC_RESP_MAX_LEN		19
#define WLAN_MAC_TIMEOUT		(3UL * HZ)
#define OEM_SERVICE_ID			0xe4
#define OEM_READ_NV			0x0007
#define OEM_TLV_NV_ITEM			0x01
#define OEM_TLV_INSTANCE		0x10
#define OEM_WLAN_NV_ITEM		4678
#define OEM_READ_NV_REQ_LEN		(DMS_GET_MAC_REQ_LEN + WLAN_QMI_TLV_HEADER_LEN + sizeof(u8))
#define OEM_READ_NV_RESP_MAX_LEN	8456

enum icnss_wlan_nv_slot {
	ICNSS_WLAN_NV_PRIMARY,
	ICNSS_WLAN_NV_SECONDARY,
};

struct icnss_wlan_nv_request {
	u32 item;
	u8 instance_valid;
	u8 instance;
};

struct icnss_mac_operation {
	u32 service;
	u16 message;
	u16 request_max;
	u16 response_max;
	const struct qmi_elem_info *request_ei;
};

struct icnss_mac_client {
	struct qmi_handle qmi;
	struct completion server_ready;
	struct completion response_ready;
	struct sockaddr_qrtr server;
	const struct icnss_mac_operation *operation;
	u32 node;
	u16 txn_id;
	bool request_pending;
	int result;
	u8 addr[ETH_ALEN] __aligned(2);
};

static const struct qmi_elem_info dms_get_mac_request_ei[] = {
	{
		.data_type = QMI_UNSIGNED_4_BYTE,
		.elem_len = 1,
		.elem_size = sizeof(u32),
		.array_type = NO_ARRAY,
		.tlv_type = DMS_TLV_DEVICE,
	},
	{ .data_type = QMI_EOTI }
};

static const struct qmi_elem_info oem_read_wlan_nv_request_ei[] = {
	{
		.data_type = QMI_UNSIGNED_4_BYTE,
		.elem_len = 1,
		.elem_size = sizeof(u32),
		.array_type = NO_ARRAY,
		.tlv_type = OEM_TLV_NV_ITEM,
		.offset = offsetof(struct icnss_wlan_nv_request, item),
	}, {
		.data_type = QMI_OPT_FLAG,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.array_type = NO_ARRAY,
		.tlv_type = OEM_TLV_INSTANCE,
		.offset = offsetof(struct icnss_wlan_nv_request, instance_valid),
	}, {
		.data_type = QMI_UNSIGNED_8_BYTE,
		.elem_len = 1,
		.elem_size = sizeof(u8),
		.array_type = NO_ARRAY,
		.tlv_type = OEM_TLV_INSTANCE,
		.offset = offsetof(struct icnss_wlan_nv_request, instance),
	},
	{ .data_type = QMI_EOTI }
};

static const struct icnss_mac_operation dms_get_mac = {
	.service = DMS_SERVICE_ID,
	.message = DMS_GET_MAC_ADDRESS,
	.request_max = DMS_GET_MAC_REQ_LEN,
	.response_max = DMS_GET_MAC_RESP_MAX_LEN,
	.request_ei = dms_get_mac_request_ei,
};

static const struct icnss_mac_operation oem_read_wlan_nv = {
	.service = OEM_SERVICE_ID,
	.message = OEM_READ_NV,
	.request_max = OEM_READ_NV_REQ_LEN,
	.response_max = OEM_READ_NV_RESP_MAX_LEN,
	.request_ei = oem_read_wlan_nv_request_ei,
};

static int icnss_mac_new_server(struct qmi_handle *qmi,
				struct qmi_service *service)
{
	struct icnss_mac_client *client = container_of(qmi, struct icnss_mac_client, qmi);

	if (service->service != client->operation->service ||
	    service->version != WLAN_QMI_SERVICE_VERSION ||
	    service->node != client->node)
		return -ENODEV;
	if (completion_done(&client->server_ready))
		return -EALREADY;

	client->server.sq_family = AF_QIPCRTR;
	client->server.sq_node = service->node;
	client->server.sq_port = service->port;
	complete_all(&client->server_ready);
	return 0;
}

static int icnss_qmi_decode_mac(struct icnss_mac_client *client, const u8 *buf,
				 size_t len)
{
	bool oem = client->operation == &oem_read_wlan_nv;
	u8 addr_type = oem ? OEM_TLV_NV_ITEM : DMS_TLV_MAC_ADDRESS;
	u8 length_size = oem ? sizeof(u16) : sizeof(u8);
	const u8 *result = NULL, *mac = NULL;
	int i;

	while (len) {
		u16 tlv_len;

		if (len < WLAN_QMI_TLV_HEADER_LEN)
			return -EBADMSG;
		tlv_len = get_unaligned_le16(buf + 1);
		if (tlv_len > len - WLAN_QMI_TLV_HEADER_LEN)
			return -EBADMSG;

		if (*buf == WLAN_QMI_TLV_RESULT) {
			if (result || tlv_len != sizeof(struct qmi_response_type_v01))
				return -EBADMSG;
			result = buf + WLAN_QMI_TLV_HEADER_LEN;
		} else if (*buf == addr_type) {
			const u8 *data = buf + WLAN_QMI_TLV_HEADER_LEN;

			if (mac || tlv_len != ETH_ALEN + length_size ||
			    (oem ? get_unaligned_le16(data) : *data) != ETH_ALEN)
				return -EBADMSG;
			mac = data + length_size;
		} else if (*buf < DMS_TLV_MAC_ADDRESS) {
			return -EBADMSG;
		}
		buf += WLAN_QMI_TLV_HEADER_LEN + tlv_len;
		len -= WLAN_QMI_TLV_HEADER_LEN + tlv_len;
	}

	if (!result)
		return -EBADMSG;
	if (get_unaligned_le16(result) != QMI_RESULT_SUCCESS_V01 ||
	    get_unaligned_le16(result + sizeof(u16)) != QMI_ERR_NONE_V01)
		return -EREMOTEIO;
	if (!mac)
		return -ENODATA;

	if (oem) {
		/* Match the byte order used by the stock wifi-mac-generator. */
		for (i = 0; i < ETH_ALEN; i++)
			client->addr[i] = mac[ETH_ALEN - 1 - i];
	} else {
		memcpy(client->addr, mac, ETH_ALEN);
	}
	return is_valid_ether_addr(client->addr) ? 0 : -EADDRNOTAVAIL;
}

static void icnss_mac_response(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			       const void *buf, size_t len)
{
	struct icnss_mac_client *client = container_of(qmi, struct icnss_mac_client, qmi);
	const struct qmi_header *hdr = buf;

	/* Pairs with publishing the request's transaction ID. */
	if (!smp_load_acquire(&client->request_pending) ||
	    completion_done(&client->response_ready) ||
	    sq->sq_node != client->server.sq_node || sq->sq_port != client->server.sq_port ||
	    len < sizeof(*hdr) || hdr->type != QMI_RESPONSE ||
	    le16_to_cpu(hdr->msg_id) != client->operation->message ||
	    le16_to_cpu(hdr->txn_id) != client->txn_id)
		return;

	len -= sizeof(*hdr);
	if (le16_to_cpu(hdr->msg_len) != len || len > client->operation->response_max)
		client->result = -EBADMSG;
	else
		client->result = icnss_qmi_decode_mac(client, buf + sizeof(*hdr), len);
	complete_all(&client->response_ready);
}

static const struct qmi_ops icnss_mac_qmi_ops = {
	.new_server = icnss_mac_new_server,
	.msg_handler = icnss_mac_response,
};

static unsigned long icnss_wlan_qmi_time_left(unsigned long deadline)
{
	unsigned long now = jiffies;

	return time_before(now, deadline) ? min(deadline - now, WLAN_MAC_TIMEOUT) : 0;
}

static int icnss_request_mac(u32 node, const struct icnss_mac_operation *operation,
			     const void *request, u8 addr[ETH_ALEN],
			     unsigned long deadline)
{
	struct icnss_mac_client *client __free(kfree) = kzalloc_obj(*client);
	struct qmi_txn txn;
	int ret;

	if (!client)
		return -ENOMEM;

	client->node = node;
	client->operation = operation;
	init_completion(&client->server_ready);
	init_completion(&client->response_ready);
	ret = qmi_handle_init(&client->qmi, operation->response_max + 1, &icnss_mac_qmi_ops, NULL);
	if (ret)
		return ret;

	ret = qmi_add_lookup(&client->qmi, operation->service, WLAN_QMI_SERVICE_VERSION, 0);
	if (ret)
		goto release;
	if (!wait_for_completion_timeout(&client->server_ready,
					 icnss_wlan_qmi_time_left(deadline))) {
		ret = -ETIMEDOUT;
		goto release;
	}

	ret = qmi_txn_init(&client->qmi, &txn, NULL, NULL);
	if (ret < 0)
		goto release;

	client->txn_id = txn.id;
	/* Publish the transaction ID before the receive worker can use it. */
	smp_store_release(&client->request_pending, true);
	ret = qmi_send_request(&client->qmi, &client->server, &txn, operation->message,
			       operation->request_max, operation->request_ei, request);
	if (!ret) {
		if (wait_for_completion_timeout(&client->response_ready,
						icnss_wlan_qmi_time_left(deadline)))
			ret = client->result;
		else
			ret = -ETIMEDOUT;
	}
	qmi_txn_cancel(&txn);
	if (!ret)
		memcpy(addr, client->addr, ETH_ALEN);

release:
	qmi_handle_release(&client->qmi);
	return ret;
}

static int icnss_wlan_modem_node(struct device *dev, u32 *node)
{
	struct icnss_priv *priv = dev_get_drvdata(dev);
	struct sockaddr_qrtr peer;
	int ret = -ENOTCONN;

	if (!oneplus_sm8150_machine() ||
	    !of_device_is_compatible(dev->of_node, "qcom,sm8150-icnss"))
		return -EOPNOTSUPP;
	if (!priv || !test_bit(ICNSS_WLFW_CONNECTED, &priv->state) ||
	    test_bit(ICNSS_FW_DOWN, &priv->state))
		return -ENOTCONN;

	scoped_guard(mutex, &priv->qmi.sock_lock) {
		if (priv->qmi.sock)
			ret = kernel_getpeername(priv->qmi.sock, (struct sockaddr *)&peer);
	}
	if (ret < 0)
		return ret;
	if (ret != sizeof(peer) || peer.sq_family != AF_QIPCRTR)
		return -EPROTO;

	*node = peer.sq_node;
	return 0;
}

static int icnss_dms_request_mac(u32 node, u8 addr[ETH_ALEN])
{
	const u32 device = DMS_MAC_DEVICE_WLAN;

	return icnss_request_mac(node, &dms_get_mac, &device, addr, jiffies + 2 * WLAN_MAC_TIMEOUT);
}

/**
 * icnss_get_dms_mac_addr() - Read the single WLAN address from modem DMS
 * @dev: OnePlus SM8150 ICNSS platform device
 * @addr: Ethernet address output
 *
 * Scope the lookup to the modem that already serves this WLAN endpoint.
 * Return: zero on success or a negative errno with no output address.
 */
int icnss_get_dms_mac_addr(struct device *dev, u8 addr[ETH_ALEN])
{
	u32 node;
	int ret;

	ret = icnss_wlan_modem_node(dev, &node);
	return ret ? ret : icnss_dms_request_mac(node, addr);
}
EXPORT_SYMBOL_GPL(icnss_get_dms_mac_addr);

static int icnss_oem_wlan_mac(u32 node, const u8 primary[ETH_ALEN],
			      u8 secondary[ETH_ALEN])
{
	struct icnss_wlan_nv_request request = {
		.item = OEM_WLAN_NV_ITEM,
		.instance = ICNSS_WLAN_NV_PRIMARY,
	};
	unsigned long deadline = jiffies + WLAN_MAC_TIMEOUT;
	u8 addr[ETH_ALEN] __aligned(2);
	int ret;

	ret = icnss_request_mac(node, &oem_read_wlan_nv, &request, addr, deadline);
	if (ret)
		return ret;
	if (memcmp(addr, primary, ETH_ALEN))
		return -ENODATA;

	request.instance_valid = 1;
	request.instance = ICNSS_WLAN_NV_SECONDARY;
	ret = icnss_request_mac(node, &oem_read_wlan_nv, &request, addr, deadline);
	if (ret)
		return ret;
	if (!memcmp(addr, primary, ETH_ALEN))
		return -ENODATA;

	memcpy(secondary, addr, ETH_ALEN);
	return 0;
}

/**
 * icnss_get_oem_wlan_secondary_addr() - Read the second WLAN factory slot
 * @dev: OnePlus SM8150 ICNSS platform device
 * @primary: already validated DMS WLAN address
 * @secondary: second Ethernet address output
 *
 * Require OEM slot zero to identify the same WLAN address as DMS before
 * using slot one from the same modem.
 * Return: zero on success or a negative errno with no output address.
 */
int icnss_get_oem_wlan_secondary_addr(struct device *dev, const u8 primary[ETH_ALEN],
				      u8 secondary[ETH_ALEN])
{
	u32 node;
	int ret;

	ret = icnss_wlan_modem_node(dev, &node);
	return ret ? ret : icnss_oem_wlan_mac(node, primary, secondary);
}
EXPORT_SYMBOL_GPL(icnss_get_oem_wlan_secondary_addr);
