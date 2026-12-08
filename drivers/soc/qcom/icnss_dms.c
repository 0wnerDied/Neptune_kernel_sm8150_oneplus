// SPDX-License-Identifier: GPL-2.0-only

#include <linux/completion.h>
#include <linux/etherdevice.h>
#include <linux/net.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/soc/qcom/qmi.h>
#include <linux/unaligned.h>
#include <soc/qcom/icnss.h>

#include "icnss_private.h"

#define DMS_SERVICE_ID			0x02
#define DMS_SERVICE_VERSION		1
#define DMS_GET_MAC_ADDRESS		0x005c
#define DMS_MAC_DEVICE_WLAN		0
#define DMS_TLV_DEVICE			0x01
#define DMS_TLV_RESULT			0x02
#define DMS_TLV_MAC_ADDRESS		0x10
#define DMS_TLV_HEADER_LEN		3
#define DMS_GET_MAC_REQ_LEN		(DMS_TLV_HEADER_LEN + sizeof(u32))
#define DMS_GET_MAC_RESP_MAX_LEN		19
#define DMS_TIMEOUT			(3 * HZ)

struct icnss_dms_client {
	struct qmi_handle qmi;
	struct completion server_ready;
	struct completion response_ready;
	struct sockaddr_qrtr server;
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

static int icnss_dms_new_server(struct qmi_handle *qmi,
				struct qmi_service *service)
{
	struct icnss_dms_client *client = container_of(qmi, struct icnss_dms_client, qmi);

	if (service->service != DMS_SERVICE_ID || service->version != DMS_SERVICE_VERSION ||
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

static int icnss_dms_decode_mac(struct icnss_dms_client *client, const u8 *buf,
				size_t len)
{
	const u8 *result = NULL, *mac = NULL;

	while (len) {
		u16 tlv_len;

		if (len < DMS_TLV_HEADER_LEN)
			return -EBADMSG;
		tlv_len = get_unaligned_le16(buf + 1);
		if (tlv_len > len - DMS_TLV_HEADER_LEN)
			return -EBADMSG;

		switch (*buf) {
		case DMS_TLV_RESULT:
			if (result || tlv_len != sizeof(struct qmi_response_type_v01))
				return -EBADMSG;
			result = buf + DMS_TLV_HEADER_LEN;
			break;
		case DMS_TLV_MAC_ADDRESS:
			if (mac || tlv_len != ETH_ALEN + 1 || buf[DMS_TLV_HEADER_LEN] != ETH_ALEN)
				return -EBADMSG;
			mac = buf + DMS_TLV_HEADER_LEN + 1;
			break;
		default:
			if (*buf < DMS_TLV_MAC_ADDRESS)
				return -EBADMSG;
			break;
		}
		buf += DMS_TLV_HEADER_LEN + tlv_len;
		len -= DMS_TLV_HEADER_LEN + tlv_len;
	}

	if (!result)
		return -EBADMSG;
	if (get_unaligned_le16(result) != QMI_RESULT_SUCCESS_V01 ||
	    get_unaligned_le16(result + sizeof(u16)) != QMI_ERR_NONE_V01)
		return -EREMOTEIO;
	if (!mac)
		return -ENODATA;

	memcpy(client->addr, mac, ETH_ALEN);
	return is_valid_ether_addr(client->addr) ? 0 : -EADDRNOTAVAIL;
}

static void icnss_dms_response(struct qmi_handle *qmi, struct sockaddr_qrtr *sq,
			       const void *buf, size_t len)
{
	struct icnss_dms_client *client = container_of(qmi, struct icnss_dms_client, qmi);
	const struct qmi_header *hdr = buf;

	/* Pairs with publishing the request's transaction ID. */
	if (!smp_load_acquire(&client->request_pending) ||
	    completion_done(&client->response_ready) ||
	    sq->sq_node != client->server.sq_node || sq->sq_port != client->server.sq_port ||
	    len < sizeof(*hdr) || hdr->type != QMI_RESPONSE ||
	    le16_to_cpu(hdr->msg_id) != DMS_GET_MAC_ADDRESS ||
	    le16_to_cpu(hdr->txn_id) != client->txn_id)
		return;

	len -= sizeof(*hdr);
	if (le16_to_cpu(hdr->msg_len) != len || len > DMS_GET_MAC_RESP_MAX_LEN)
		client->result = -EBADMSG;
	else
		client->result = icnss_dms_decode_mac(client, buf + sizeof(*hdr), len);
	complete_all(&client->response_ready);
}

static const struct qmi_ops icnss_dms_ops = {
	.new_server = icnss_dms_new_server,
	.msg_handler = icnss_dms_response,
};

static int icnss_dms_request_mac(u32 node, u8 addr[ETH_ALEN])
{
	struct icnss_dms_client *client __free(kfree) = kzalloc_obj(*client);
	const u32 device = DMS_MAC_DEVICE_WLAN;
	struct qmi_txn txn;
	int ret;

	if (!client)
		return -ENOMEM;

	client->node = node;
	init_completion(&client->server_ready);
	init_completion(&client->response_ready);
	ret = qmi_handle_init(&client->qmi, DMS_GET_MAC_RESP_MAX_LEN + 1, &icnss_dms_ops, NULL);
	if (ret)
		return ret;

	ret = qmi_add_lookup(&client->qmi, DMS_SERVICE_ID, DMS_SERVICE_VERSION, 0);
	if (ret)
		goto release;
	if (!wait_for_completion_timeout(&client->server_ready, DMS_TIMEOUT)) {
		ret = -ETIMEDOUT;
		goto release;
	}

	ret = qmi_txn_init(&client->qmi, &txn, NULL, NULL);
	if (ret < 0)
		goto release;

	client->txn_id = txn.id;
	/* Publish the transaction ID before the receive worker can use it. */
	smp_store_release(&client->request_pending, true);
	ret = qmi_send_request(&client->qmi, &client->server, &txn, DMS_GET_MAC_ADDRESS,
			       DMS_GET_MAC_REQ_LEN, dms_get_mac_request_ei, &device);
	if (!ret) {
		if (wait_for_completion_timeout(&client->response_ready, DMS_TIMEOUT))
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

/**
 * icnss_get_dms_mac_addr() - Read the single WLAN address from modem DMS
 * @dev: Guacamole ICNSS platform device
 * @addr: Ethernet address output
 *
 * Scope the lookup to the modem that already serves this WLAN endpoint.
 * Return: zero on success or a negative errno with no output address.
 */
int icnss_get_dms_mac_addr(struct device *dev, u8 addr[ETH_ALEN])
{
	struct icnss_priv *priv = dev_get_drvdata(dev);
	struct sockaddr_qrtr peer;
	int ret = -ENOTCONN;

	if (!of_machine_is_compatible("oneplus,guacamole") ||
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

	return icnss_dms_request_mac(peer.sq_node, addr);
}
EXPORT_SYMBOL_GPL(icnss_get_dms_mac_addr);
