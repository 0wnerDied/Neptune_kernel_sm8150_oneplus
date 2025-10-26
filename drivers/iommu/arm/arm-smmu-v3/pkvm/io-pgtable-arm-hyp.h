/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef IO_PGTABLE_ARM_HYP_H_
#define IO_PGTABLE_ARM_HYP_H_

#include <asm/kvm_mmu.h>
#include <nvhe/alloc.h>
#include <nvhe/memory.h>
#include <nvhe/iommu.h>

#include "arm-smmu-v3-module.h"

#undef WARN_ONCE
#define WARN_ONCE(condition, format...) WARN_ON(condition)

/*
 * The identity map allocates from the pool reserved for it, the other domains
 * from the pool topped up by the host on request.
 */
static inline void *__arm_lpae_alloc_dma(struct io_pgtable_cfg *cfg, int nid,
					 gfp_t gfp, size_t size)
{
	if (cfg->quirks & IO_PGTABLE_QUIRK_IDMAP)
		return pkvm_iommu_alloc_pages_atomic(get_order(size));

	return pkvm_iommu_alloc_pages(get_order(size));
}

static inline void __arm_lpae_free_dma(struct io_pgtable_cfg *cfg, void *virt,
				       size_t size)
{
	if (cfg->quirks & IO_PGTABLE_QUIRK_IDMAP)
		pkvm_iommu_free_pages_atomic(virt);
	else
		pkvm_iommu_free_pages(virt);
}

static inline void *__arm_lpae_alloc_data(struct io_pgtable_cfg *cfg, size_t size)
{
	void *p;

	if (cfg->quirks & IO_PGTABLE_QUIRK_IDMAP)
		return pkvm_iommu_alloc_pages_atomic(get_order(size));

	p = hyp_alloc(size);
	if (!p)
		pkvm_iommu_request_hyp_alloc();
	return p;
}

static inline void arm_lpae_free_data(struct io_pgtable_cfg *cfg, void *p)
{
	if (cfg->quirks & IO_PGTABLE_QUIRK_IDMAP)
		pkvm_iommu_free_pages_atomic(p);
	else
		hyp_free(p);
}

#define arm_lpae_alloc_data(cfg, obj)	__arm_lpae_alloc_data(cfg, sizeof(obj))

#undef phys_to_virt
#define phys_to_virt(x)		hyp_phys_to_virt(x)

#undef virt_to_phys
#define virt_to_phys(x)		hyp_virt_to_phys(x)

/* Stubs used by io-pgtable-arm but no relevant for hypervisor object. */
#undef dma_map_single
#define dma_map_single(d, p, s, dir) \
	({ (void)(d); (void)(s); (void)(dir); virt_to_phys(p); })

#undef dma_unmap_single
#define dma_unmap_single(d, a, s, r) \
	do { (void)(d); (void)(a); (void)(s); (void)(r); } while (0)

/* Only called for a non-coherent walk, @a is the physical address of the PTEs. */
#define dma_sync_single_for_device(d, a, s, r) \
	({ (void)(d); (void)(r); kvm_flush_dcache_to_poc(phys_to_virt(a), s); })

#undef dma_mapping_error
#define dma_mapping_error(...) (0)

#undef dev_err
#define dev_err(dev, format, ...) \
	({ (void)(dev); no_printk(format, ##__VA_ARGS__); })

#undef iommu_dirty_bitmap_record
#define iommu_dirty_bitmap_record(d, i, l) \
	do { (void)(d); (void)(i); (void)(l); } while (0)

/*
 * __arm_lpae_alloc_pages() and __arm_lpae_free_pages() bypass the DMA API
 * in the hypervisor.
 */
static inline int iommu_pages_start_incoherent(void *virt, struct device *dma_dev)
{
	WARN_ON(1);
	return -EINVAL;
}

static inline void iommu_pages_free_incoherent(void *virt,
					       struct device *dma_dev)
{
	WARN_ON(1);
}

static inline void iommu_pages_flush_incoherent(struct device *dma_dev,
						void *virt, size_t offset,
						size_t len)
{
	kvm_flush_dcache_to_poc(virt + offset, len);
}

static inline const struct io_pgtable_init_fns *
pkvm_io_pgtable_init_fns(enum io_pgtable_fmt fmt)
{
	switch (fmt) {
	case ARM_64_LPAE_S1:
		return &io_pgtable_arm_64_lpae_s1_init_fns;
	case ARM_64_LPAE_S2:
		return &io_pgtable_arm_64_lpae_s2_init_fns;
	default:
		return NULL;
	}
}

static inline struct io_pgtable_ops *pkvm_alloc_io_pgtable_ops(enum io_pgtable_fmt fmt,
							       struct io_pgtable_cfg *cfg,
							       void *cookie)
{
	const struct io_pgtable_init_fns *fns = pkvm_io_pgtable_init_fns(fmt);
	struct io_pgtable *iop;

	if (!fns)
		return NULL;

	iop = fns->alloc(cfg, cookie);
	if (!iop)
		return NULL;

	iop->fmt	= fmt;
	iop->cookie	= cookie;
	iop->cfg	= *cfg;

	return &iop->ops;
}

static inline void pkvm_free_io_pgtable_ops(struct io_pgtable_ops *ops)
{
	struct io_pgtable *iop = io_pgtable_ops_to_pgtable(ops);

	io_pgtable_tlb_flush_all(iop);
	pkvm_io_pgtable_init_fns(iop->fmt)->free(iop);
}
#endif /* IO_PGTABLE_ARM_HYP_H_ */
