/*
 * Copyright (c) 2018 The Linux Foundation. All rights reserved.
 *
 * Permission to use, copy, modify, and/or distribute this software for
 * any purpose with or without fee is hereby granted, provided that the
 * above copyright notice and this permission notice appear in all
 * copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL
 * WARRANTIES WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE
 * AUTHOR BE LIABLE FOR ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL
 * DAMAGES OR ANY DAMAGES WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR
 * PROFITS, WHETHER IN AN ACTION OF CONTRACT, NEGLIGENCE OR OTHER
 * TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR
 * PERFORMANCE OF THIS SOFTWARE.
 */

/**
 * DOC: qdf_ipa.c
 *
 * This source file contains linux specific definitions for QDF IPA APIs
 */

/* Include Files */
#include <qdf_ipa.h>

#ifndef QCACLD_NATIVE_IPA_WDI2
static uint8_t __qdf_to_ipa_wlan_event(int qdf_ipa_event)
{
	uint8_t ipa_event;

	switch (qdf_ipa_event) {
	case QDF_IPA_CLIENT_CONNECT:
		ipa_event = WLAN_CLIENT_CONNECT;
		break;
	case QDF_IPA_CLIENT_DISCONNECT:
		ipa_event = WLAN_CLIENT_DISCONNECT;
		break;
	case QDF_IPA_AP_CONNECT:
		ipa_event = WLAN_AP_CONNECT;
		break;
	case QDF_IPA_AP_DISCONNECT:
		ipa_event = WLAN_AP_DISCONNECT;
		break;
	case QDF_IPA_STA_CONNECT:
		ipa_event = WLAN_STA_CONNECT;
		break;
	case QDF_IPA_STA_DISCONNECT:
		ipa_event = WLAN_STA_DISCONNECT;
		break;
	case QDF_IPA_CLIENT_CONNECT_EX:
		ipa_event = WLAN_CLIENT_CONNECT_EX;
		break;
	case QDF_SWITCH_TO_SCC:
		ipa_event = WLAN_SWITCH_TO_SCC;
		break;
	case QDF_SWITCH_TO_MCC:
		ipa_event = WLAN_SWITCH_TO_MCC;
		break;
	case QDF_WDI_ENABLE:
		ipa_event = WLAN_WDI_ENABLE;
		break;
	case QDF_WDI_DISABLE:
		ipa_event = WLAN_WDI_DISABLE;
		break;
	case QDF_FWR_SSR_BEFORE_SHUTDOWN:
		ipa_event = WLAN_FWR_SSR_BEFORE_SHUTDOWN;
		break;
	case QDF_IPA_WLAN_EVENT_MAX:
	default:
		ipa_event = IPA_WLAN_EVENT_MAX;
		break;
	}

	return ipa_event;
}

void __qdf_ipa_set_meta_msg_type(__qdf_ipa_msg_meta_t *meta, int type)
{
	meta->msg_type = __qdf_to_ipa_wlan_event(type);
}
#else
#include <linux/of.h>
#include <linux/soc/qcom/ipa-legacy.h>
#include <soc/qcom/icnss.h>

static struct ipa_wdi2 *wdi;
static struct {
	qdf_ipa_receive_t notify;
	void *priv;
} wdi_rx;

bool qdf_ipa_wdi_present(void)
{
	struct device_node *node, *provider;
	bool present;

	node = of_find_compatible_node(NULL, NULL, "qcom,sm8150-icnss");
	if (!node)
		return false;
	provider = of_parse_phandle(node, "qcom,ipa", 0);
	present = provider && of_device_is_available(node) &&
		  of_device_is_available(provider);
	of_node_put(provider);
	of_node_put(node);

	return present;
}

int qdf_ipa_wdi_init(struct device *dev)
{
	struct ipa_wdi2 *provider = ipa_wdi2_get(dev);

	if (IS_ERR(provider))
		return PTR_ERR(provider);

	WRITE_ONCE(wdi, provider);
	return 0;
}

void qdf_ipa_wdi_cleanup(void)
{
	struct ipa_wdi2 *provider = xchg(&wdi, NULL);

	if (provider)
		ipa_wdi2_put(provider);
}

int qdf_ipa_wdi_set_ready_handler(void (*handler)(void *), void *priv)
{
	return ipa_wdi2_set_ready_handler(wdi, handler, priv);
}

static void qdf_ipa_wdi_receive(void *priv, struct sk_buff *skb, u32 metadata)
{
	/* The legacy callback expects the vdev and firmware flags in cb. */
	memset(skb->cb, 0, sizeof(skb->cb));
	skb->cb[0] = metadata >> 16;
	skb->cb[1] = metadata >> 24;
	wdi_rx.notify(wdi_rx.priv, IPA_RECEIVE, (unsigned long)skb);
}

int qdf_ipa_wdi_connect(struct device *dev, const struct ipa_wdi2_pipe *tx,
			const struct ipa_wdi2_pipe *rx, u32 *tx_doorbell,
			u32 *rx_doorbell, qdf_ipa_receive_t receive, void *priv)
{
	phys_addr_t tx_doorbell_phys, rx_doorbell_phys;
	int ret;

	ret = ipa_wdi2_connect(wdi, IPA_WDI2_RX, rx, &rx_doorbell_phys);
	if (ret)
		return ret;

	ret = ipa_wdi2_connect(wdi, IPA_WDI2_TX, tx, &tx_doorbell_phys);
	if (ret)
		goto disconnect_rx;

	ret = icnss_smmu_map(dev, rx_doorbell_phys, rx_doorbell, sizeof(u32));
	if (ret)
		goto disconnect_tx;

	ret = icnss_smmu_map(dev, tx_doorbell_phys, tx_doorbell, sizeof(u32));
	if (ret)
		goto disconnect_tx;

	wdi_rx.notify = receive;
	wdi_rx.priv = priv;
	ret = ipa_wdi2_set_rx_handler(wdi, qdf_ipa_wdi_receive, NULL);
	if (ret)
		goto disconnect_tx;

	return 0;

disconnect_tx:
	ipa_wdi2_disconnect(wdi, IPA_WDI2_TX);
disconnect_rx:
	ipa_wdi2_disconnect(wdi, IPA_WDI2_RX);
	return ret;
}

int qdf_ipa_wdi_disconn_pipes(void)
{
	int ret, ret_rx;

	ret = ipa_wdi2_disconnect(wdi, IPA_WDI2_TX);
	ret_rx = ipa_wdi2_disconnect(wdi, IPA_WDI2_RX);
	ipa_wdi2_set_rx_handler(wdi, NULL, NULL);

	return ret ?: ret_rx;
}

int qdf_ipa_wdi_enable_pipes(void)
{
	int ret;

	ret = ipa_wdi2_enable(wdi, IPA_WDI2_TX);
	if (ret)
		return ret;

	ret = ipa_wdi2_resume(wdi, IPA_WDI2_TX);
	if (ret)
		goto disable_tx;

	ret = ipa_wdi2_enable(wdi, IPA_WDI2_RX);
	if (ret)
		goto suspend_tx;

	ret = ipa_wdi2_resume(wdi, IPA_WDI2_RX);
	if (!ret)
		return 0;

	ipa_wdi2_disable(wdi, IPA_WDI2_RX);
suspend_tx:
	ipa_wdi2_suspend(wdi, IPA_WDI2_TX);
disable_tx:
	ipa_wdi2_disable(wdi, IPA_WDI2_TX);
	return ret;
}

int qdf_ipa_wdi_disable_pipes(void)
{
	int ret, err;

	ret = ipa_wdi2_suspend(wdi, IPA_WDI2_RX);
	err = ipa_wdi2_suspend(wdi, IPA_WDI2_TX);
	if (!ret)
		ret = err;
	err = ipa_wdi2_disable(wdi, IPA_WDI2_RX);
	if (!ret)
		ret = err;
	err = ipa_wdi2_disable(wdi, IPA_WDI2_TX);
	if (!ret)
		ret = err;

	return ret;
}

int qdf_ipa_wdi_set_bandwidth(u32 mbps)
{
	return ipa_wdi2_set_bandwidth(wdi, mbps);
}

int qdf_ipa_wdi_map_buffers(bool map, u32 count, qdf_mem_info_t *buffers)
{
	struct ipa_wdi2 *provider = READ_ONCE(wdi);
	int error = 0;
	u32 i;

	if (!provider)
		return -ENODEV;

	for (i = 0; i < count; i++) {
		qdf_mem_info_t *buffer = &buffers[i];
		int ret;

		if (map)
			ret = ipa_wdi2_map_buffer(provider, buffer->iova,
						  buffer->pa, buffer->size);
		else
			ret = ipa_wdi2_unmap_buffer(provider, buffer->iova,
						    buffer->pa, buffer->size);

		buffer->result = ret;
		if (!ret)
			continue;

		error = error ?: ret;
		if (map)
			break;
	}

	if (map && error) {
		while (i--) {
			qdf_mem_info_t *buffer = &buffers[i];

			ipa_wdi2_unmap_buffer(provider, buffer->iova,
					      buffer->pa, buffer->size);
			buffer->result = -ECANCELED;
		}
	}

	return error;
}

void qdf_ipa_set_msg_type(qdf_ipa_msg_meta_t *meta, qdf_ipa_wlan_event event)
{
	static const u8 types[] = {
		[QDF_IPA_CLIENT_CONNECT] = 0,
		[QDF_IPA_CLIENT_DISCONNECT] = 1,
		[QDF_IPA_AP_CONNECT] = 6,
		[QDF_IPA_AP_DISCONNECT] = 7,
		[QDF_IPA_STA_CONNECT] = 8,
		[QDF_IPA_STA_DISCONNECT] = 9,
		[QDF_IPA_CLIENT_CONNECT_EX] = 10,
		[QDF_SWITCH_TO_SCC] = 11,
		[QDF_SWITCH_TO_MCC] = 12,
		[QDF_WDI_ENABLE] = 13,
		[QDF_WDI_DISABLE] = 14,
		[QDF_FWR_SSR_BEFORE_SHUTDOWN] = 34,
	};

	meta->msg_type = event < ARRAY_SIZE(types) ? types[event] : U8_MAX;
	meta->reserved = 0;
}
int qdf_ipa_send_msg(const qdf_ipa_msg_meta_t *meta, void *buf,
		     void (*free_buf)(void *buf, u32 len, u32 type))
{
	int ret;

	static_assert(sizeof(qdf_ipa_msg_meta_t) == 4);
	static_assert(sizeof(qdf_ipa_wlan_msg_t) == 38);
	static_assert(offsetof(qdf_ipa_wlan_msg_ex_t, attribs) == 36);
	static_assert(sizeof(qdf_ipa_wlan_hdr_attrib_val_t) == 12);

	ret = ipa_legacy_wlan_event(ipa_wdi2_device(wdi), meta->msg_type,
				    buf, meta->msg_len);
	if (!ret)
		free_buf(buf, meta->msg_len, meta->msg_type);

	return ret;
}

int qdf_ipa_wdi_reg_intf(const qdf_ipa_wdi_reg_intf_in_params_t *in)
{
	struct ipa_legacy_wlan_iface iface = {
		.name = in->netdev_name,
		.alt_dst_pipe = in->alt_dst_pipe,
		.metadata_valid = in->is_meta_data_valid,
		.metadata = in->meta_data,
		.metadata_mask = in->meta_data_mask,
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(iface.headers); i++) {
		iface.headers[i].data = in->hdr_info[i].hdr;
		iface.headers[i].len = in->hdr_info[i].hdr_len;
		iface.headers[i].dst_mac_offset = in->hdr_info[i].dst_mac_addr_offset;
		iface.headers[i].type = in->hdr_info[i].hdr_type;
	}

	return ipa_legacy_wlan_register(ipa_wdi2_device(wdi), &iface);
}

int qdf_ipa_wdi_dereg_intf(const char *name)
{
	return ipa_legacy_wlan_unregister(ipa_wdi2_device(wdi), name);
}
#endif /* QCACLD_NATIVE_IPA_WDI2 */
