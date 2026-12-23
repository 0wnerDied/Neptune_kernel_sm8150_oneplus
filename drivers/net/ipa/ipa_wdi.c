// SPDX-License-Identifier: GPL-2.0-only
/*
 * WDI2 WLAN offload for IPA v4.1.
 * Firmware ABI from the Qualcomm msm-4.14 IPA microcontroller driver.
 * Copyright (c) 2012-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/iommu.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/soc/qcom/ipa-wdi.h>
#include <linux/xarray.h>

#include "ipa.h"
#include "ipa_power.h"
#include "ipa_qmi.h"
#include "ipa_uc.h"
#include "ipa_wdi.h"

/* The WDI feature occupies opcode block 3 in the uC protocol. */
enum ipa_wdi2_command {
	IPA_WDI2_TX_SETUP	= 0x60,
	IPA_WDI2_RX_SETUP	= 0x61,
	IPA_WDI2_RX_EXT_CFG	= 0x62,
	IPA_WDI2_ENABLE		= 0x63,
	IPA_WDI2_DISABLE	= 0x64,
	IPA_WDI2_SUSPEND	= 0x65,
	IPA_WDI2_RESUME		= 0x66,
	IPA_WDI2_TEARDOWN	= 0x67,
};

#define IPA_WDI2_SUCCESS	0x60
#define IPA_WDI2_RX_DOORBELL	0x320c0
#define IPA_WDI2_TX_DOORBELL	0x320c8
#define IPA_WDI2_RING_ALIGN	8

enum ipa_wdi2_state {
	IPA_WDI2_DISCONNECTED,
	IPA_WDI2_CONNECTED,
	IPA_WDI2_ENABLED,
	IPA_WDI2_RUNNING,
	IPA_WDI2_FAULTED,
};

struct ipa_wdi2_tx_setup {
	__le64 completion_ring;
	__le16 completion_size;
	__le16 reserved1;
	__le64 ce_ring;
	__le16 ce_size;
	__le16 reserved2;
	__le64 ce_doorbell;
	__le16 tx_buffers;
	u8 endpoint;
	u8 reserved3;
} __packed;

struct ipa_wdi2_rx_setup {
	__le64 ready_ring;
	__le32 ready_size;
	__le64 ready_read_pointer;
	__le64 completion_ring;
	__le32 completion_size;
	__le64 completion_write_pointer;
	u8 endpoint;
} __packed;

static_assert(sizeof(struct ipa_wdi2_tx_setup) == 36);
static_assert(sizeof(struct ipa_wdi2_rx_setup) == 41);

struct ipa_wdi2_ring_map {
	struct sg_table sgt;
	dma_addr_t iova;
	size_t length;
};

struct ipa_wdi2_channel {
	enum ipa_wdi2_state state;
	struct ipa_wdi2_ring_map ring;
	struct ipa_wdi2_ring_map companion;
	dma_addr_t doorbell;
	dma_addr_t ring_pointer;
	dma_addr_t companion_pointer;
	void *setup;
	dma_addr_t setup_dma;
	size_t setup_size;
	bool doorbell_mapped;
	bool ring_pointer_mapped;
	bool companion_pointer_mapped;
	bool active_vote;
	bool force_clear;
};

struct ipa_wdi2_rx_handler {
	void (*receive)(void *priv, struct sk_buff *skb, u32 metadata);
	void *priv;
};

struct ipa_wdi2 {
	struct ipa *ipa;
	struct mutex lock;
	struct device *wlan;
	struct iommu_domain *domain;
	struct iommu_domain *wlan_domain;
	u32 iova_start;
	u32 iova_size;
	phys_addr_t reg_base;
	struct xarray buffer_pages;
	struct ipa_wdi2_channel channels[IPA_WDI2_RX + 1];
	struct work_struct ready_work;
	void (*ready_handler)(void *priv);
	void *ready_priv;
	struct ipa_wdi2_rx_handler __rcu *rx_handler;
};

static struct ipa_endpoint *ipa_wdi2_endpoint(struct ipa_wdi2 *wdi,
					     enum ipa_wdi2_direction direction)
{
	enum ipa_endpoint_name name = direction == IPA_WDI2_RX ?
				      IPA_ENDPOINT_UC_WLAN_TX :
				      IPA_ENDPOINT_UC_WLAN_RX;

	return wdi->ipa->name_map[name];
}

bool ipa_wdi2_ready(struct ipa_wdi2 *wdi)
{
	return READ_ONCE(wdi->ipa->setup_complete) &&
	       READ_ONCE(wdi->ipa->uc_loaded) &&
	       !READ_ONCE(wdi->ipa->uc_faulted);
}
EXPORT_SYMBOL_GPL(ipa_wdi2_ready);

static void ipa_wdi2_ready_work(struct work_struct *work)
{
	struct ipa_wdi2 *wdi = container_of(work, struct ipa_wdi2, ready_work);
	void (*ready)(void *);
	void *priv;

	scoped_guard(mutex, &wdi->lock) {
		if (!ipa_wdi2_ready(wdi))
			return;

		ready = wdi->ready_handler;
		priv = wdi->ready_priv;
		wdi->ready_handler = NULL;
		wdi->ready_priv = NULL;
	}
	if (ready)
		ready(priv);
}

void ipa_wdi2_notify_ready(struct ipa *ipa)
{
	if (ipa->wdi2 && ipa_wdi2_ready(ipa->wdi2))
		schedule_work(&ipa->wdi2->ready_work);
}

int ipa_wdi2_set_ready_handler(struct ipa_wdi2 *wdi, void (*ready)(void *),
			      void *priv)
{
	scoped_guard(mutex, &wdi->lock) {
		if (ready && wdi->ready_handler)
			return -EBUSY;
		wdi->ready_handler = ready;
		wdi->ready_priv = priv;
	}

	if (ready)
		ipa_wdi2_notify_ready(wdi->ipa);
	else
		cancel_work_sync(&wdi->ready_work);

	return 0;
}
EXPORT_SYMBOL_GPL(ipa_wdi2_set_ready_handler);

int ipa_wdi2_set_rx_handler(struct ipa_wdi2 *wdi,
			   void (*receive)(void *, struct sk_buff *, u32),
			   void *priv)
{
	struct ipa_wdi2_rx_handler *handler = NULL;
	struct ipa_wdi2_rx_handler *old;

	if (receive) {
		handler = kmalloc_obj(*handler);
		if (!handler)
			return -ENOMEM;
		handler->receive = receive;
		handler->priv = priv;
	}

	scoped_guard(mutex, &wdi->lock)
		old = rcu_replace_pointer(wdi->rx_handler, handler,
					  lockdep_is_held(&wdi->lock));

	if (old) {
		synchronize_rcu();
		kfree(old);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(ipa_wdi2_set_rx_handler);

bool ipa_wdi2_rx_is_source(struct ipa *ipa, u32 endpoint)
{
	const struct ipa_endpoint *source = ipa->name_map[IPA_ENDPOINT_UC_WLAN_TX];

	return source && source->endpoint_id == endpoint;
}

int ipa_wdi2_write_qmap_id(struct ipa *ipa, u32 endpoint, u8 qmap_id)
{
	struct ipa_wdi2 *wdi = ipa->wdi2;
	struct ipa_wdi2_channel *channel;
	u32 param;
	int ret;

	if (!wdi || !ipa_wdi2_rx_is_source(ipa, endpoint))
		return -EINVAL;

	guard(mutex)(&wdi->lock);
	channel = &wdi->channels[IPA_WDI2_RX];
	if (channel->state == IPA_WDI2_DISCONNECTED ||
	    channel->state == IPA_WDI2_FAULTED)
		return 0;

	ret = pm_runtime_resume_and_get(ipa->dev);
	if (ret < 0)
		return ret;

	param = (endpoint & 0xff) | ((u32)qmap_id << 8);
	ret = ipa_uc_command(ipa, IPA_WDI2_RX_EXT_CFG, param, IPA_WDI2_SUCCESS);
	pm_runtime_mark_last_busy(ipa->dev);
	pm_runtime_put_autosuspend(ipa->dev);
	if (ret)
		dev_warn_ratelimited(ipa->dev,
				     "failed to write WDI2 QMAP ID %u on ep %u: %d\n",
				     qmap_id, endpoint, ret);
	return 0;
}

void ipa_wdi2_rx(struct ipa *ipa, const void *data, u32 len, u32 metadata)
{
	const struct ipa_wdi2_rx_handler *handler;
	struct sk_buff *skb;

	if (len < ETH_HLEN)
		return;

	guard(rcu)();
	handler = rcu_dereference(ipa->wdi2->rx_handler);
	if (!handler)
		return;

	skb = netdev_alloc_skb_ip_align(NULL, len);
	if (skb) {
		skb_put_data(skb, data, len);
		handler->receive(handler->priv, skb, metadata);
	}
}

/* The WLAN firmware puts its original buffer IOVAs into WDI descriptors. */
static bool ipa_wdi2_iova_reserved(struct device *dev, u32 start, u32 length)
{
	const struct iommu_resv_region *region;
	LIST_HEAD(reservations);
	bool found = false;

	iommu_get_resv_regions(dev, &reservations);
	list_for_each_entry(region, &reservations, list) {
		if (region->type == IOMMU_RESV_RESERVED && region->start == start &&
		    region->length == length) {
			found = true;
			break;
		}
	}
	iommu_put_resv_regions(dev, &reservations);

	return found;
}

struct ipa_wdi2 *ipa_wdi2_get(struct device *dev)
{
	struct iommu_domain *wlan_domain;
	struct platform_device *pdev;
	struct device_node *node;
	struct ipa_wdi2 *wdi;
	u32 range[2];
	u32 last;
	int ret;

	node = of_parse_phandle(dev->of_node, "qcom,ipa", 0);
	if (!node)
		return ERR_PTR(-ENODEV);
	if (!of_device_is_compatible(node, "qcom,sm8150-ipa")) {
		of_node_put(node);
		return ERR_PTR(-ENODEV);
	}
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	device_lock(&pdev->dev);
	if (!device_is_bound(&pdev->dev)) {
		ret = -EPROBE_DEFER;
		goto err_unlock;
	}
	wdi = ((struct ipa *)platform_get_drvdata(pdev))->wdi2;
	if (!wdi) {
		ret = -ENODEV;
		goto err_unlock;
	}
	ret = of_property_read_u32_array(dev->of_node, "qcom,wlan-iova-ranges",
					 range, ARRAY_SIZE(range));
	if (ret)
		goto err_unlock;
	wlan_domain = iommu_get_domain_for_dev(dev);
	if (!wlan_domain || !range[1] ||
	    check_add_overflow(range[0], range[1] - 1, &last) ||
	    !IS_ALIGNED(range[0] | range[1], PAGE_SIZE) ||
	    !ipa_wdi2_iova_reserved(wdi->ipa->dev, range[0], range[1])) {
		ret = -EINVAL;
		goto err_unlock;
	}

	scoped_guard(mutex, &wdi->lock) {
		if (wdi->wlan) {
			ret = -EBUSY;
			goto err_unlock;
		}
		if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
			ret = -ENOMEM;
			goto err_unlock;
		}
		wdi->wlan = get_device(dev);
		wdi->wlan_domain = wlan_domain;
		wdi->iova_start = range[0];
		wdi->iova_size = range[1];
	}
	device_unlock(&pdev->dev);
	return wdi;

err_unlock:
	device_unlock(&pdev->dev);
	put_device(&pdev->dev);
	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(ipa_wdi2_get);

void ipa_wdi2_put(struct ipa_wdi2 *wdi)
{
	struct device *wlan;

	ipa_wdi2_set_ready_handler(wdi, NULL, NULL);
	ipa_wdi2_set_rx_handler(wdi, NULL, NULL);

	scoped_guard(mutex, &wdi->lock) {
		if (WARN_ON(wdi->channels[IPA_WDI2_TX].state != IPA_WDI2_DISCONNECTED ||
			    wdi->channels[IPA_WDI2_RX].state != IPA_WDI2_DISCONNECTED ||
			    !xa_empty(&wdi->buffer_pages)))
			return;
		wlan = wdi->wlan;
		wdi->wlan = NULL;
		wdi->wlan_domain = NULL;
		ipa_power_set_memory_bandwidth(wdi->ipa, 0);
	}
	put_device(wlan);
	put_device(wdi->ipa->dev);
}
EXPORT_SYMBOL_GPL(ipa_wdi2_put);

struct device *ipa_wdi2_device(struct ipa_wdi2 *wdi)
{
	return wdi->ipa->dev;
}
EXPORT_SYMBOL_GPL(ipa_wdi2_device);

int ipa_wdi2_init(struct ipa *ipa, struct platform_device *pdev)
{
	const struct resource *reg;
	struct ipa_wdi2 *wdi;

	if (ipa->version != IPA_VERSION_4_1 ||
	    !of_property_read_bool(pdev->dev.of_node, "qcom,ipa-wdi2"))
		return 0;

	reg = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ipa-reg");
	if (!reg)
		return -EINVAL;

	wdi = devm_kzalloc(&pdev->dev, sizeof(*wdi), GFP_KERNEL);
	if (!wdi)
		return -ENOMEM;

	wdi->domain = iommu_get_domain_for_dev(&pdev->dev);
	if (!wdi->domain || !iommu_is_dma_domain(wdi->domain))
		return -ENODEV;

	wdi->ipa = ipa;
	wdi->reg_base = reg->start;
	mutex_init(&wdi->lock);
	xa_init_flags(&wdi->buffer_pages, XA_FLAGS_LOCK_IRQ);
	INIT_WORK(&wdi->ready_work, ipa_wdi2_ready_work);
	ipa->wdi2 = wdi;
	return 0;
}

void ipa_wdi2_exit(struct ipa *ipa)
{
	struct ipa_wdi2 *wdi = ipa->wdi2;

	if (!wdi)
		return;

	ipa_wdi2_set_ready_handler(wdi, NULL, NULL);
	ipa_wdi2_set_rx_handler(wdi, NULL, NULL);
	WARN_ON(wdi->wlan);
	WARN_ON(!xa_empty(&wdi->buffer_pages));
	xa_destroy(&wdi->buffer_pages);
	ipa->wdi2 = NULL;
}

static int ipa_wdi2_buffer_range(struct ipa_wdi2 *wdi, dma_addr_t iova,
				phys_addr_t phys, size_t len)
{
	dma_addr_t end;
	phys_addr_t last;

	if (!READ_ONCE(wdi->wlan_domain))
		return -ENODEV;
	if (!len || check_add_overflow(iova, len - 1, &end) ||
	    check_add_overflow(phys, len - 1, &last) ||
	    offset_in_page(iova) != offset_in_page(phys) ||
	    iova < wdi->iova_start || end - wdi->iova_start >= wdi->iova_size ||
	    !pfn_valid(PHYS_PFN(phys)) || !pfn_valid(PHYS_PFN(last)))
		return -EINVAL;

	return 0;
}

static inline void *ipa_wdi2_encode_page(phys_addr_t phys, unsigned int refs)
{
	return xa_mk_value((unsigned long)(phys & PAGE_MASK) | ((unsigned long)refs << 1));
}

static inline phys_addr_t ipa_wdi2_entry_phys(const void *entry)
{
	return (phys_addr_t)(xa_to_value(entry) & PAGE_MASK);
}

static inline unsigned int ipa_wdi2_entry_refs(const void *entry)
{
	return (xa_to_value(entry) & ~PAGE_MASK) >> 1;
}

static void ipa_wdi2_put_buffer_page(struct ipa_wdi2 *wdi, dma_addr_t iova)
{
	struct xarray *pages = &wdi->buffer_pages;
	unsigned long pfn = iova >> PAGE_SHIFT;
	void *entry = xa_load(pages, pfn);
	phys_addr_t pa = ipa_wdi2_entry_phys(entry);
	unsigned int refs = ipa_wdi2_entry_refs(entry);

	if (refs <= 1) {
		__xa_erase(pages, pfn);
		WARN_ON_ONCE(iommu_unmap(wdi->domain, iova, PAGE_SIZE) != PAGE_SIZE);
	} else {
		__xa_store(pages, pfn, ipa_wdi2_encode_page(pa, refs - 1), GFP_ATOMIC);
	}
}

int ipa_wdi2_map_buffer(struct ipa_wdi2 *wdi, dma_addr_t wlan_iova, phys_addr_t phys,
			size_t len)
{
	struct xarray *pages = &wdi->buffer_pages;
	dma_addr_t iova, last;
	unsigned long flags;
	phys_addr_t pa;
	int ret;

	ret = ipa_wdi2_buffer_range(wdi, wlan_iova, phys, len);
	if (ret)
		return ret;

	last = (wlan_iova + len - 1) & PAGE_MASK;
	wlan_iova &= PAGE_MASK;
	phys &= PAGE_MASK;

	/* The SM8150 apps SMMU has no runtime PM domain. */
	xa_lock_irqsave(pages, flags);
	for (iova = wlan_iova, pa = phys; iova <= last;
	     iova += PAGE_SIZE, pa += PAGE_SIZE) {
		unsigned long pfn = iova >> PAGE_SHIFT;
		void *entry;

		if (iommu_iova_to_phys(wdi->wlan_domain, iova) != pa) {
			ret = -EINVAL;
			goto unwind;
		}
		entry = xa_load(pages, pfn);
		if (entry) {
			unsigned int refs;

			if (ipa_wdi2_entry_phys(entry) != pa) {
				ret = -EBUSY;
				goto unwind;
			}
			refs = ipa_wdi2_entry_refs(entry);
			if (refs + 1 >= (PAGE_SIZE >> 1)) {
				ret = -EOVERFLOW;
				goto unwind;
			}
			__xa_store(pages, pfn, ipa_wdi2_encode_page(pa, refs + 1),
				   GFP_ATOMIC);
			continue;
		}

		if (pa > (phys_addr_t)(LONG_MAX & PAGE_MASK)) {
			ret = -ERANGE;
			goto unwind;
		}
		ret = __xa_insert(pages, pfn, ipa_wdi2_encode_page(pa, 1), GFP_ATOMIC);
		if (ret)
			goto unwind;
		ret = iommu_map(wdi->domain, iova, pa, PAGE_SIZE,
				IOMMU_READ | IOMMU_WRITE, GFP_ATOMIC);
		if (ret) {
			__xa_erase(pages, pfn);
			goto unwind;
		}
	}
	xa_unlock_irqrestore(pages, flags);
	return 0;

unwind:
	while (iova > wlan_iova) {
		iova -= PAGE_SIZE;
		ipa_wdi2_put_buffer_page(wdi, iova);
	}
	xa_unlock_irqrestore(pages, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(ipa_wdi2_map_buffer);

int ipa_wdi2_unmap_buffer(struct ipa_wdi2 *wdi, dma_addr_t wlan_iova, phys_addr_t phys,
			  size_t len)
{
	struct xarray *pages = &wdi->buffer_pages;
	dma_addr_t iova, last;
	unsigned long flags;
	phys_addr_t pa;
	int ret;

	ret = ipa_wdi2_buffer_range(wdi, wlan_iova, phys, len);
	if (ret)
		return ret;

	last = (wlan_iova + len - 1) & PAGE_MASK;
	wlan_iova &= PAGE_MASK;
	phys &= PAGE_MASK;

	xa_lock_irqsave(pages, flags);
	for (iova = wlan_iova, pa = phys; iova <= last;
	     iova += PAGE_SIZE, pa += PAGE_SIZE) {
		const void *entry = xa_load(pages, iova >> PAGE_SHIFT);

		if (!entry || ipa_wdi2_entry_phys(entry) != pa) {
			ret = -ENOENT;
			goto unlock;
		}
	}
	for (iova = wlan_iova; iova <= last; iova += PAGE_SIZE)
		ipa_wdi2_put_buffer_page(wdi, iova);
unlock:
	xa_unlock_irqrestore(pages, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(ipa_wdi2_unmap_buffer);

static int ipa_wdi2_map_phys(struct device *dev, phys_addr_t phys,
			    size_t length, dma_addr_t *iova)
{
	if (!phys || !pfn_valid(PHYS_PFN(phys)))
		return -EINVAL;

	*iova = dma_map_page_attrs(dev, pfn_to_page(PHYS_PFN(phys)),
				  offset_in_page(phys), length, DMA_BIDIRECTIONAL,
				  DMA_ATTR_SKIP_CPU_SYNC);
	return dma_mapping_error(dev, *iova) ? -EIO : 0;
}

static void ipa_wdi2_unmap_phys(struct device *dev, dma_addr_t iova, size_t length)
{
	dma_unmap_page_attrs(dev, iova, length, DMA_BIDIRECTIONAL,
			     DMA_ATTR_SKIP_CPU_SYNC);
}

static int ipa_wdi2_map_ring(struct device *dev, const struct ipa_wdi2_ring *ring,
			    struct ipa_wdi2_ring_map *map)
{
	struct scatterlist *source, *dest;
	unsigned int i;
	size_t bytes;
	int ret;

	if (!ring->sgt) {
		ret = ipa_wdi2_map_phys(dev, ring->phys, ring->length, &map->iova);
		if (!ret)
			map->length = ring->length;

		return ret;
	}

	ret = sg_alloc_table(&map->sgt, ring->sgt->orig_nents, GFP_KERNEL);
	if (ret)
		return ret;

	dest = map->sgt.sgl;
	for_each_sgtable_sg(ring->sgt, source, i) {
		sg_set_page(dest, sg_page(source), source->length, source->offset);
		dest = sg_next(dest);
	}

	ret = dma_map_sgtable(dev, &map->sgt, DMA_BIDIRECTIONAL, DMA_ATTR_SKIP_CPU_SYNC);
	if (ret)
		goto err_free;

	map->iova = sg_dma_address(map->sgt.sgl);
	bytes = 0;
	for_each_sgtable_dma_sg(&map->sgt, dest, i) {
		if (sg_dma_address(dest) != map->iova + bytes) {
			ret = -EINVAL;
			goto err_unmap;
		}
		bytes += sg_dma_len(dest);
	}

	if (bytes < ring->length) {
		ret = -EINVAL;
		goto err_unmap;
	}

	map->length = ring->length;
	return 0;

err_unmap:
	dma_unmap_sgtable(dev, &map->sgt, DMA_BIDIRECTIONAL, DMA_ATTR_SKIP_CPU_SYNC);
err_free:
	sg_free_table(&map->sgt);
	return ret;
}

static void ipa_wdi2_unmap_ring(struct device *dev, struct ipa_wdi2_ring_map *map)
{
	if (!map->length)
		return;

	if (map->sgt.sgl) {
		dma_unmap_sgtable(dev, &map->sgt, DMA_BIDIRECTIONAL, DMA_ATTR_SKIP_CPU_SYNC);
		sg_free_table(&map->sgt);
	} else {
		ipa_wdi2_unmap_phys(dev, map->iova, map->length);
	}
	map->length = 0;
}

static void ipa_wdi2_release(struct device *dev, struct ipa_wdi2_channel *channel)
{
	if (channel->setup)
		dma_free_coherent(dev, channel->setup_size, channel->setup, channel->setup_dma);
	if (channel->doorbell_mapped)
		dma_unmap_resource(dev, channel->doorbell, sizeof(u32), DMA_FROM_DEVICE, 0);
	if (channel->ring_pointer_mapped)
		ipa_wdi2_unmap_phys(dev, channel->ring_pointer, sizeof(u32));
	if (channel->companion_pointer_mapped)
		ipa_wdi2_unmap_phys(dev, channel->companion_pointer, sizeof(u32));
	ipa_wdi2_unmap_ring(dev, &channel->companion);
	ipa_wdi2_unmap_ring(dev, &channel->ring);
	memset(channel, 0, sizeof(*channel));
}

static int ipa_wdi2_prepare_tx(struct ipa_wdi2 *wdi, struct ipa_wdi2_channel *channel,
			       const struct ipa_wdi2_pipe *pipe, unsigned int endpoint)
{
	struct device *dev = wdi->ipa->dev;
	const struct resource *resource;
	struct ipa_wdi2_tx_setup *setup;

	resource = platform_get_resource_byname(to_platform_device(wdi->wlan),
						IORESOURCE_MEM, "membase");
	if (!resource || !IS_ALIGNED(pipe->doorbell, sizeof(u32)) ||
	    pipe->doorbell < resource->start ||
	    pipe->doorbell > resource->end - sizeof(u32) + 1)
		return -EINVAL;

	channel->doorbell = dma_map_resource(dev, pipe->doorbell, sizeof(u32),
					     DMA_FROM_DEVICE, 0);
	if (dma_mapping_error(dev, channel->doorbell))
		return -EIO;
	channel->doorbell_mapped = true;

	channel->setup_size = sizeof(*setup);
	setup = dma_alloc_coherent(dev, sizeof(*setup), &channel->setup_dma, GFP_KERNEL);
	if (!setup)
		return -ENOMEM;
	channel->setup = setup;
	*setup = (struct ipa_wdi2_tx_setup) {
		.completion_ring = cpu_to_le64(channel->ring.iova),
		.completion_size = cpu_to_le16(pipe->ring.length),
		.ce_ring = cpu_to_le64(channel->companion.iova),
		.ce_size = cpu_to_le16(pipe->companion.length),
		.ce_doorbell = cpu_to_le64(channel->doorbell),
		.tx_buffers = cpu_to_le16(pipe->tx_buffers),
		.endpoint = endpoint,
	};

	return 0;
}

static int ipa_wdi2_prepare_rx(struct device *dev, struct ipa_wdi2_channel *channel,
			       const struct ipa_wdi2_pipe *pipe, unsigned int endpoint)
{
	struct ipa_wdi2_rx_setup *setup;
	int ret;

	if (!IS_ALIGNED(pipe->ring_pointer | pipe->companion_pointer, sizeof(u32)))
		return -EINVAL;

	ret = ipa_wdi2_map_phys(dev, pipe->ring_pointer, sizeof(u32),
				&channel->ring_pointer);
	if (ret)
		return ret;
	channel->ring_pointer_mapped = true;
	ret = ipa_wdi2_map_phys(dev, pipe->companion_pointer, sizeof(u32),
				&channel->companion_pointer);
	if (ret)
		return ret;
	channel->companion_pointer_mapped = true;

	channel->setup_size = sizeof(*setup);
	setup = dma_alloc_coherent(dev, sizeof(*setup), &channel->setup_dma, GFP_KERNEL);
	if (!setup)
		return -ENOMEM;
	channel->setup = setup;
	*setup = (struct ipa_wdi2_rx_setup) {
		.ready_ring = cpu_to_le64(channel->ring.iova),
		.ready_size = cpu_to_le32(pipe->ring.length),
		.ready_read_pointer = cpu_to_le64(channel->ring_pointer),
		.completion_ring = cpu_to_le64(channel->companion.iova),
		.completion_size = cpu_to_le32(pipe->companion.length),
		.completion_write_pointer = cpu_to_le64(channel->companion_pointer),
		.endpoint = endpoint,
	};

	return 0;
}

int ipa_wdi2_connect(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction,
		     const struct ipa_wdi2_pipe *pipe, phys_addr_t *doorbell)
{
	struct device *dev = wdi->ipa->dev;
	struct ipa_wdi2_channel *channel;
	struct ipa_endpoint *endpoint;
	bool tx = direction == IPA_WDI2_TX;
	int ret;

	if ((direction != IPA_WDI2_RX && !tx) || !pipe || !doorbell ||
	    !pipe->ring.length || !pipe->companion.length ||
	    pipe->header_length < ETH_HLEN || pipe->header_length > 63 ||
	    (tx && (!pipe->tx_buffers || pipe->ring.length > U16_MAX ||
		    pipe->companion.length > U16_MAX)))
		return -EINVAL;

	guard(mutex)(&wdi->lock);
	if (!ipa_wdi2_ready(wdi))
		return -EAGAIN;

	channel = &wdi->channels[direction];
	if (channel->state != IPA_WDI2_DISCONNECTED)
		return -EBUSY;

	ret = ipa_wdi2_map_ring(dev, &pipe->ring, &channel->ring);
	if (ret)
		return ret;
	ret = ipa_wdi2_map_ring(dev, &pipe->companion, &channel->companion);
	if (ret)
		goto err_release;
	if (!IS_ALIGNED(channel->ring.iova | channel->companion.iova, IPA_WDI2_RING_ALIGN)) {
		ret = -EINVAL;
		goto err_release;
	}

	endpoint = ipa_wdi2_endpoint(wdi, direction);
	if (tx)
		ret = ipa_wdi2_prepare_tx(wdi, channel, pipe, endpoint->endpoint_id);
	else
		ret = ipa_wdi2_prepare_rx(dev, channel, pipe, endpoint->endpoint_id);
	if (ret)
		goto err_release;
	if (upper_32_bits(channel->setup_dma)) {
		ret = -ERANGE;
		goto err_release;
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto err_release;

	ipa_endpoint_wdi2_gate(endpoint, true);
	ret = ipa_uc_command(wdi->ipa, tx ? IPA_WDI2_TX_SETUP : IPA_WDI2_RX_SETUP,
			     lower_32_bits(channel->setup_dma), IPA_WDI2_SUCCESS);
	if (ret) {
		pm_runtime_mark_last_busy(dev);
		pm_runtime_put_autosuspend(dev);
		if (ret == -ETIMEDOUT) {
			/* The uC can still own the setup buffer after loss of its ACK. */
			channel->state = IPA_WDI2_FAULTED;
			return ret;
		}
		goto err_release;
	}

	dma_free_coherent(dev, channel->setup_size, channel->setup, channel->setup_dma);
	channel->setup = NULL;
	ipa_endpoint_wdi2_configure(endpoint, pipe->header_length);
	ipa_endpoint_wdi2_gate(endpoint, true);
	*doorbell = wdi->reg_base + (tx ? IPA_WDI2_TX_DOORBELL : IPA_WDI2_RX_DOORBELL);
	channel->state = IPA_WDI2_CONNECTED;
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);

	return 0;

err_release:
	ipa_wdi2_release(dev, channel);
	return ret;
}
EXPORT_SYMBOL_GPL(ipa_wdi2_connect);

static void ipa_wdi2_restore_flow(struct ipa_wdi2 *wdi, struct ipa_endpoint *endpoint,
				  struct ipa_wdi2_channel *channel)
{
	int ret;

	if (!channel->force_clear)
		return;

	ret = ipa_qmi_wdi2_force_clear(wdi->ipa, endpoint->endpoint_id, false);
	if (!ret || ret == -ENOTCONN || !READ_ONCE(wdi->ipa->qmi.modem_ready) ||
	    ret == -EPIPE || ret == -ECANCELED || ret == -ECONNRESET ||
	    ret == -ETIMEDOUT) {
		channel->force_clear = false;
		if (ret && ret != -ENOTCONN)
			dev_warn_ratelimited(wdi->ipa->dev,
					     "clearing WDI2 flow control after modem error: %d\n",
					     ret);
	} else {
		dev_warn_ratelimited(wdi->ipa->dev,
				     "failed to restore WDI2 flow control: %d\n", ret);
	}
}

static int ipa_wdi2_transition(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction,
			       enum ipa_wdi2_state from, enum ipa_wdi2_state to,
			       enum ipa_wdi2_command command)
{
	struct device *dev = wdi->ipa->dev;
	struct ipa_wdi2_channel *channel;
	struct ipa_endpoint *endpoint;
	int ret;

	if (direction != IPA_WDI2_TX && direction != IPA_WDI2_RX)
		return -EINVAL;

	guard(mutex)(&wdi->lock);
	channel = &wdi->channels[direction];
	if (to < from && channel->state <= to)
		return 0;
	if (channel->state != from)
		return -EINVAL;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	endpoint = ipa_wdi2_endpoint(wdi, direction);

	if (command == IPA_WDI2_DISABLE) {
		ipa_endpoint_wdi2_gate(endpoint, direction == IPA_WDI2_TX);
		if (direction == IPA_WDI2_RX) {
			ipa_endpoint_wdi2_gate(ipa_wdi2_endpoint(wdi, IPA_WDI2_TX), true);
			usleep_range(10000, 10500);
		}
	}
	if (command == IPA_WDI2_SUSPEND && direction == IPA_WDI2_RX) {
		ret = ipa_qmi_wdi2_force_clear(wdi->ipa, endpoint->endpoint_id, true);
		if (!ret || ret == -ETIMEDOUT)
			channel->force_clear = true;
		if (ret)
			ipa_endpoint_wdi2_clear_secondary_delay(endpoint);
	}
	if (command == IPA_WDI2_RESUME || command == IPA_WDI2_TEARDOWN) {
		ipa_wdi2_restore_flow(wdi, endpoint, channel);
		if (channel->force_clear) {
			ret = -EBUSY;
			goto out_put;
		}
	}

	ret = ipa_uc_command(wdi->ipa, command, endpoint->endpoint_id, IPA_WDI2_SUCCESS);
	if (command == IPA_WDI2_SUSPEND)
		ipa_wdi2_restore_flow(wdi, endpoint, channel);
	if (ret) {
		if (command == IPA_WDI2_DISABLE && direction == IPA_WDI2_RX)
			ipa_endpoint_wdi2_gate(endpoint, true);
		goto out_put;
	}

	channel->state = to;
	if (command == IPA_WDI2_ENABLE && direction == IPA_WDI2_TX)
		ipa_endpoint_wdi2_gate(endpoint, false);
	if (command == IPA_WDI2_DISABLE && direction == IPA_WDI2_RX)
		ipa_endpoint_wdi2_gate(endpoint, true);

	if (to == IPA_WDI2_RUNNING) {
		ipa_endpoint_wdi2_gate(endpoint, false);
		channel->active_vote = true;
		return 0;
	}
	if (from == IPA_WDI2_RUNNING) {
		if (direction == IPA_WDI2_RX)
			ipa_endpoint_wdi2_gate(endpoint, true);
		if (channel->active_vote) {
			pm_runtime_mark_last_busy(dev);
			pm_runtime_put_autosuspend(dev);
		}
		channel->active_vote = false;
	}
	if (to == IPA_WDI2_DISCONNECTED)
		ipa_wdi2_release(dev, channel);

out_put:
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);
	return ret;
}

int ipa_wdi2_enable(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction)
{
	return ipa_wdi2_transition(wdi, direction, IPA_WDI2_CONNECTED,
				   IPA_WDI2_ENABLED, IPA_WDI2_ENABLE);
}
EXPORT_SYMBOL_GPL(ipa_wdi2_enable);

int ipa_wdi2_resume(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction)
{
	return ipa_wdi2_transition(wdi, direction, IPA_WDI2_ENABLED,
				   IPA_WDI2_RUNNING, IPA_WDI2_RESUME);
}
EXPORT_SYMBOL_GPL(ipa_wdi2_resume);

int ipa_wdi2_suspend(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction)
{
	return ipa_wdi2_transition(wdi, direction, IPA_WDI2_RUNNING,
				   IPA_WDI2_ENABLED, IPA_WDI2_SUSPEND);
}
EXPORT_SYMBOL_GPL(ipa_wdi2_suspend);

int ipa_wdi2_disable(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction)
{
	return ipa_wdi2_transition(wdi, direction, IPA_WDI2_ENABLED,
				   IPA_WDI2_CONNECTED, IPA_WDI2_DISABLE);
}
EXPORT_SYMBOL_GPL(ipa_wdi2_disable);

int ipa_wdi2_disconnect(struct ipa_wdi2 *wdi, enum ipa_wdi2_direction direction)
{
	int ret;

	ret = ipa_wdi2_suspend(wdi, direction);
	if (ret)
		return ret;
	ret = ipa_wdi2_disable(wdi, direction);
	if (ret)
		return ret;

	return ipa_wdi2_transition(wdi, direction, IPA_WDI2_CONNECTED,
				   IPA_WDI2_DISCONNECTED, IPA_WDI2_TEARDOWN);
}
EXPORT_SYMBOL_GPL(ipa_wdi2_disconnect);

int ipa_wdi2_set_bandwidth(struct ipa_wdi2 *wdi, u32 mbps)
{
	u32 bandwidth;

	if (check_mul_overflow(mbps, 125U, &bandwidth))
		return -ERANGE;

	return ipa_power_set_memory_bandwidth(wdi->ipa, bandwidth);
}
EXPORT_SYMBOL_GPL(ipa_wdi2_set_bandwidth);
