// SPDX-License-Identifier: ISC
/* Copyright (c) 2026 0wnerDied */

#ifndef I_QDF_IPA_WDI2_H
#define I_QDF_IPA_WDI2_H

#include <linux/if_ether.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/soc/qcom/ipa-wdi.h>
#include <uapi/linux/qcom-ipa-ipacm.h>
#include <qdf_types.h>

#define IPA_RESOURCE_NAME_MAX IPA_IPACM_NAME_MAX
#define IPA_MAC_ADDR_SIZE ETH_ALEN

enum {
	IPA_IP_v4,
	IPA_IP_v6,
	IPA_IP_MAX,
};

enum {
	IPA_CLIENT_WLAN1_PROD = IPA_IPACM_WLAN_PRODUCER,
	IPA_CLIENT_WLAN1_CONS = IPA_IPACM_WLAN_CONSUMER,
	IPA_CLIENT_WLAN2_CONS = IPA_IPACM_WLAN2_CONSUMER,
	IPA_CLIENT_WLAN3_CONS = IPA_IPACM_WLAN3_CONSUMER,
	IPA_CLIENT_WLAN4_CONS = IPA_IPACM_WLAN4_CONSUMER,
};

enum {
	IPA_WDI_2 = 1,
	IPA_WDI_3 = 2,
	IPA_HDR_L2_ETHERNET_II = 1,
	WLAN_HDR_ATTRIB_MAC_ADDR = 0,
};

typedef enum {
	IPA_RECEIVE,
} qdf_ipa_dp_evt_type_t;

typedef enum {
	QDF_IPA_RM_RESOURCE_GRANTED,
} qdf_ipa_rm_event_t;

typedef enum {
	QDF_IPA_RM_RESOURCE_WLAN_CONS,
	QDF_IPA_RM_RESOURCE_WLAN_PROD,
} qdf_ipa_rm_resource_name_t;

typedef unsigned int qdf_ipa_client_type_t;
typedef struct ipa_sys_connect_params qdf_ipa_sys_connect_params_t;

#define QDF_IPA_CLIENT_WLAN1_PROD IPA_CLIENT_WLAN1_PROD
#define QDF_IPA_CLIENT_WLAN1_CONS IPA_CLIENT_WLAN1_CONS
#define QDF_IPA_CLIENT_WLAN2_CONS IPA_CLIENT_WLAN2_CONS
#define QDF_IPA_CLIENT_WLAN3_CONS IPA_CLIENT_WLAN3_CONS
#define QDF_IPA_CLIENT_WLAN4_CONS IPA_CLIENT_WLAN4_CONS

typedef struct {
	struct sk_buff *skb;
	dma_addr_t dma_addr;
} qdf_ipa_rx_data_t;

#define QDF_IPA_RX_DATA_SKB(desc) ((desc)->skb)
#define QDF_IPA_RX_DATA_SKB_LEN(desc) ((desc)->skb->len)
#define QDF_IPA_RX_DATA_DMA_ADDR(desc) ((desc)->dma_addr)

static inline void qdf_ipa_free_skb(qdf_ipa_rx_data_t *desc)
{
	if (!desc)
		return;
	dev_kfree_skb_any(desc->skb);
	kfree(desc);
}

typedef struct ipa_ipacm_event qdf_ipa_msg_meta_t;

typedef struct {
	char name[IPA_RESOURCE_NAME_MAX];
	u8 mac_addr[IPA_MAC_ADDR_SIZE];
} qdf_ipa_wlan_msg_t;

typedef struct {
	u32 attrib_type;
	u8 offset;
	union {
		u8 mac_addr[IPA_MAC_ADDR_SIZE];
		u8 sta_id;
	} u;
} qdf_ipa_wlan_hdr_attrib_val_t;

typedef struct {
	char name[IPA_RESOURCE_NAME_MAX];
	u8 num_of_attribs;
	qdf_ipa_wlan_hdr_attrib_val_t attribs[];
} qdf_ipa_wlan_msg_ex_t;

#define QDF_IPA_MSG_META_MSG_TYPE(meta) ((meta)->msg_type)
#define QDF_IPA_MSG_META_MSG_LEN(meta) ((meta)->msg_len)
#define QDF_IPA_WLAN_MSG_NAME(msg) ((msg)->name)
#define QDF_IPA_WLAN_MSG_MAC_ADDR(msg) ((msg)->mac_addr)
#define QDF_IPA_SET_META_MSG_TYPE(meta, type) qdf_ipa_set_msg_type(meta, type)

typedef struct {
	const u8 *hdr;
	u8 hdr_len;
	u8 dst_mac_addr_offset;
	u32 hdr_type;
} qdf_ipa_wdi_hdr_info_t;

typedef struct {
	const char *netdev_name;
	qdf_ipa_wdi_hdr_info_t hdr_info[IPA_IP_MAX];
	qdf_ipa_client_type_t alt_dst_pipe;
	u8 is_meta_data_valid;
	__be32 meta_data;
	__be32 meta_data_mask;
} qdf_ipa_wdi_reg_intf_in_params_t;

#define QDF_IPA_WDI_HDR_INFO_HDR(info) ((info)->hdr)
#define QDF_IPA_WDI_HDR_INFO_HDR_LEN(info) ((info)->hdr_len)
#define QDF_IPA_WDI_HDR_INFO_DST_MAC_ADDR_OFFSET(info) ((info)->dst_mac_addr_offset)
#define QDF_IPA_WDI_HDR_INFO_HDR_TYPE(info) ((info)->hdr_type)
#define QDF_IPA_WDI_REG_INTF_IN_PARAMS_NETDEV_NAME(in) ((in)->netdev_name)
#define QDF_IPA_WDI_REG_INTF_IN_PARAMS_HDR_INFO(in) ((in)->hdr_info)
#define QDF_IPA_WDI_REG_INTF_IN_PARAMS_ALT_DST_PIPE(in) ((in)->alt_dst_pipe)
#define QDF_IPA_WDI_REG_INTF_IN_PARAMS_IS_META_DATA_VALID(in) ((in)->is_meta_data_valid)
#define QDF_IPA_WDI_REG_INTF_IN_PARAMS_META_DATA(in) ((in)->meta_data)
#define QDF_IPA_WDI_REG_INTF_IN_PARAMS_META_DATA_MASK(in) ((in)->meta_data_mask)

typedef void (*qdf_ipa_receive_t)(void *priv, qdf_ipa_dp_evt_type_t event,
				 unsigned long data);

int qdf_ipa_wdi_connect(struct device *dev, const struct ipa_wdi2_pipe *tx,
			const struct ipa_wdi2_pipe *rx, u32 *tx_doorbell,
			u32 *rx_doorbell, qdf_ipa_receive_t receive, void *priv);
int qdf_ipa_wdi_disconn_pipes(void);
int qdf_ipa_wdi_enable_pipes(void);
int qdf_ipa_wdi_disable_pipes(void);
int qdf_ipa_wdi_set_bandwidth(u32 mbps);
int qdf_ipa_wdi_map_buffers(bool map, u32 count, qdf_mem_info_t *buffers);
int qdf_ipa_wdi_init(struct device *dev);
void qdf_ipa_wdi_cleanup(void);
int qdf_ipa_wdi_set_ready_handler(void (*handler)(void *), void *priv);
bool qdf_ipa_wdi_present(void);

int qdf_ipa_wdi_reg_intf(const qdf_ipa_wdi_reg_intf_in_params_t *in);
int qdf_ipa_wdi_dereg_intf(const char *name);
void qdf_ipa_set_msg_type(qdf_ipa_msg_meta_t *meta, qdf_ipa_wlan_event event);
int qdf_ipa_send_msg(const qdf_ipa_msg_meta_t *meta, void *buf,
		     void (*free_buf)(void *buf, u32 len, u32 type));

static inline bool qdf_ipa_get_lan_rx_napi(void)
{
	return false;
}

#endif
