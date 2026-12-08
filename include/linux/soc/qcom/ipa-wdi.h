/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_QCOM_IPA_WDI_H__
#define __LINUX_SOC_QCOM_IPA_WDI_H__

#include <linux/types.h>

struct device;
struct ipa_wdi2;
struct sg_table;
struct sk_buff;

/* Directions are relative to the WLAN device. */
enum ipa_wdi2_direction {
	IPA_WDI2_TX,
	IPA_WDI2_RX,
};

struct ipa_wdi2_ring {
	const struct sg_table *sgt;
	phys_addr_t phys;
	u32 length;
};

/**
 * struct ipa_wdi2_pipe - WLAN rings shared with the IPA microcontroller
 * @ring: TX completion ring or RX ready ring
 * @companion: TX copy-engine source ring or RX ready completion ring
 * @doorbell: TX copy-engine doorbell physical address
 * @ring_pointer: RX ready ring read pointer physical address
 * @companion_pointer: RX completion ring write pointer physical address
 * @tx_buffers: number of buffers shared by the TX rings
 * @header_length: length of the header associated with this pipe
 *
 * Keep the rings and their backing allocations live until disconnect
 * succeeds. The IPA allocator owns their separate microcontroller mappings.
 */
struct ipa_wdi2_pipe {
	struct ipa_wdi2_ring ring;
	struct ipa_wdi2_ring companion;
	phys_addr_t doorbell;
	phys_addr_t ring_pointer;
	phys_addr_t companion_pointer;
	u16 tx_buffers;
	u8 header_length;
};

struct ipa_wdi2 *ipa_wdi2_get(struct device *dev);
void ipa_wdi2_put(struct ipa_wdi2 *wdi);
/* Borrow the IPA provider device for the duration of the WDI2 reference. */
struct device *ipa_wdi2_device(struct ipa_wdi2 *wdi);
bool ipa_wdi2_ready(struct ipa_wdi2 *wdi);
int ipa_wdi2_set_ready_handler(struct ipa_wdi2 *wdi, void (*ready)(void *),
			       void *priv);
/* @receive takes ownership of the skb and runs in RX poll context. */
int ipa_wdi2_set_rx_handler(struct ipa_wdi2 *wdi,
			   void (*receive)(void *, struct sk_buff *, u32),
			   void *priv);
int ipa_wdi2_connect(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction,
		     const struct ipa_wdi2_pipe *pipe, phys_addr_t *doorbell);
int ipa_wdi2_enable(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction);
int ipa_wdi2_resume(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction);
int ipa_wdi2_suspend(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction);
int ipa_wdi2_disable(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction);
int ipa_wdi2_disconnect(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction);
int ipa_wdi2_set_bandwidth(struct ipa_wdi2 *wdi, u32 mbps);
int ipa_wdi2_map_buffer(struct ipa_wdi2 *wdi, dma_addr_t wlan_iova, phys_addr_t phys,
			size_t len);
int ipa_wdi2_unmap_buffer(struct ipa_wdi2 *wdi, dma_addr_t wlan_iova,
			  phys_addr_t phys, size_t len);

#endif /* __LINUX_SOC_QCOM_IPA_WDI_H__ */
