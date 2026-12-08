// SPDX-License-Identifier: GPL-2.0-only
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/iommu.h>
#include <linux/ioport.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/oneplus/sm8150.h>

#include "icnss_smmu.h"

struct icnss_ipa_mapping {
	struct list_head list;
	phys_addr_t addr;
	unsigned long iova;
	size_t size;
};

struct icnss_smmu {
	struct device *dev;
	struct iommu_domain *domain;
	struct mutex lock;
	struct list_head maps;
	size_t page_size;
	u64 next;
	u64 end;
};

/*
 * The DMA allocator must leave the IPA window and the rest of 32-bit IOVA
 * space outside the WLAN aperture available for their declared purposes.
 */
static bool icnss_smmu_has_reservations(struct device *dev,
					const struct resource *dma,
					size_t page_size)
{
	struct iommu_resv_region *region;
	LIST_HEAD(regions);
	bool below = false;
	bool above = false;

	iommu_get_resv_regions(dev, &regions);
	list_for_each_entry(region, &regions, list) {
		phys_addr_t end;

		if (region->type != IOMMU_RESV_RESERVED || !region->length ||
		    check_add_overflow(region->start, region->length - 1, &end))
			continue;

		if (region->start <= page_size && end == dma->start - 1)
			below = true;
		if (region->start == dma->end + 1 && end >= DMA_BIT_MASK(32))
			above = true;
	}
	iommu_put_resv_regions(dev, &regions);
	return below && above;
}

static void icnss_smmu_release(void *data)
{
	struct icnss_smmu *smmu = data;
	struct icnss_ipa_mapping *map, *next;

	mutex_lock(&smmu->lock);
	list_for_each_entry_safe(map, next, &smmu->maps, list) {
		if (iommu_unmap(smmu->domain, map->iova, map->size) != map->size)
			dev_warn(smmu->dev, "failed to unmap IPA IOVA %#lx\n", map->iova);
		list_del(&map->list);
		kfree(map);
	}
	mutex_unlock(&smmu->lock);
}

struct icnss_smmu *icnss_smmu_init(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct resource *dma, *ipa;
	struct resource dma_range, ipa_range;
	struct iommu_domain *domain;
	struct icnss_smmu *smmu;
	size_t page_size;
	int ret;

	domain = iommu_get_domain_for_dev(dev);
	if (of_property_present(dev->of_node, "qcom,smmu-s1-bypass")) {
		/* No translated IPA doorbell or WLAN IOVA pool in this mode. */
		if (!oneplus_op7_pro_machine() ||
		    !of_device_is_compatible(dev->of_node, "qcom,sm8150-icnss") ||
		    of_property_present(dev->of_node, "qcom,ipa") || !domain ||
		    domain->type != IOMMU_DOMAIN_IDENTITY)
			return ERR_PTR(-EOPNOTSUPP);

		ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
		return ret ? ERR_PTR(ret) : NULL;
	}

	if (!domain || !iommu_is_dma_domain(domain) || !domain->pgsize_bitmap)
		return ERR_PTR(-ENODEV);
	page_size = BIT(__ffs(domain->pgsize_bitmap));

	if (of_property_present(dev->of_node, "qcom,wlan-iova-ranges")) {
		u32 ranges[4];

		ret = of_property_read_variable_u32_array(dev->of_node,
							  "qcom,wlan-iova-ranges",
							  ranges, 4, 4);
		if (ret < 0)
			return ERR_PTR(ret);
		if (!ranges[1] || !ranges[3])
			return ERR_PTR(-EINVAL);

		dma_range.start = ranges[0];
		dma_range.end = dma_range.start + ranges[1] - 1;
		ipa_range.start = ranges[2];
		ipa_range.end = ipa_range.start + ranges[3] - 1;
		dma = &dma_range;
		ipa = &ipa_range;
	} else {
		dma = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   "smmu_iova_base");
		ipa = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   "smmu_iova_ipa");
	}

	if (!dma || !ipa || dma->start < page_size || dma->end < dma->start ||
	    ipa->start <= dma->end || ipa->end < ipa->start ||
	    ipa->end > DMA_BIT_MASK(32) ||
	    !IS_ALIGNED(dma->start | resource_size(dma) |
			ipa->start | resource_size(ipa), page_size) ||
	    dma->start < domain->geometry.aperture_start ||
	    ipa->end > domain->geometry.aperture_end)
		return ERR_PTR(-EINVAL);
	if (!icnss_smmu_has_reservations(dev, dma, page_size))
		return ERR_PTR(-EINVAL);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ERR_PTR(ret);

	smmu = devm_kzalloc(dev, sizeof(*smmu), GFP_KERNEL);
	if (!smmu)
		return ERR_PTR(-ENOMEM);

	smmu->dev = dev;
	smmu->domain = domain;
	smmu->page_size = page_size;
	smmu->next = ipa->start;
	smmu->end = ipa->end + 1;
	mutex_init(&smmu->lock);
	INIT_LIST_HEAD(&smmu->maps);

	ret = devm_add_action_or_reset(dev, icnss_smmu_release, smmu);
	if (ret)
		return ERR_PTR(ret);

	return smmu;
}

struct iommu_domain *icnss_smmu_domain(struct icnss_smmu *smmu)
{
	return smmu->domain;
}

int icnss_smmu_map_doorbell(struct icnss_smmu *smmu, phys_addr_t addr,
			   u32 *iova, size_t size)
{
	struct icnss_ipa_mapping *map;
	size_t len, offset = addr & (smmu->page_size - 1);
	phys_addr_t last;
	int ret;

	if (!iova || !size || check_add_overflow(addr, size - 1, &last))
		return -EINVAL;
	if (check_add_overflow(size, offset, &len) ||
	    check_add_overflow(len, smmu->page_size - 1, &len))
		return -EOVERFLOW;

	addr -= offset;
	len = round_down(len, smmu->page_size);

	guard(mutex)(&smmu->lock);
	list_for_each_entry(map, &smmu->maps, list) {
		if (map->addr == addr && map->size >= len) {
			*iova = map->iova + offset;
			return 0;
		}
	}
	if (len > smmu->end - smmu->next)
		return -ENOSPC;

	map = kmalloc_obj(*map);
	if (!map)
		return -ENOMEM;
	ret = iommu_map(smmu->domain, smmu->next, addr, len,
			IOMMU_READ | IOMMU_WRITE | IOMMU_MMIO, GFP_KERNEL);
	if (ret) {
		kfree(map);
		return ret;
	}

	map->addr = addr;
	map->iova = smmu->next;
	map->size = len;
	list_add_tail(&map->list, &smmu->maps);
	smmu->next += len;
	*iova = map->iova + offset;
	return 0;
}
