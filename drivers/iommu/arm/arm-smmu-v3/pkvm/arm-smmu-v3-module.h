/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Redirect the hypervisor services the pKVM SMMUv3 drivers use to the module
 * ops when built as a pKVM module. Include last, after the hypervisor headers.
 */
#ifndef __ARM_SMMU_V3_MODULE_H
#define __ARM_SMMU_V3_MODULE_H

#if defined(__KVM_NVHE_HYPERVISOR__) && defined(MODULE)

#include <asm/kvm_pkvm_module.h>

extern const struct pkvm_module_ops *mod_ops;

#define CALL_FROM_OPS(fn, ...)			mod_ops->fn(__VA_ARGS__)

#undef kvm_flush_dcache_to_poc
#undef memset
#undef memcpy
#undef hyp_smp_processor_id

#define pkvm_iommu_alloc_pages_atomic(x)	CALL_FROM_OPS(iommu_alloc_pages_atomic, x)
#define pkvm_iommu_free_pages_atomic(x)		CALL_FROM_OPS(iommu_free_pages_atomic, x)
#define pkvm_iommu_alloc_pages(x)		CALL_FROM_OPS(iommu_alloc_pages, x)
#define pkvm_iommu_free_pages(x)		CALL_FROM_OPS(iommu_free_pages, x)
#define kvm_flush_dcache_to_poc(x, y)		CALL_FROM_OPS(flush_dcache_to_poc, x, y)
#define ___pkvm_host_donate_hyp_prot(x, y, z, w) CALL_FROM_OPS(host_donate_hyp_prot, x, y, z, w)
#define __pkvm_host_donate_hyp(x, y)		CALL_FROM_OPS(host_donate_hyp, x, y)
#define __pkvm_hyp_donate_host(x, y)		CALL_FROM_OPS(hyp_donate_host, x, y)
#define __pkvm_host_donate_hyp_mmio(x, y, z)	CALL_FROM_OPS(host_donate_hyp_mmio, x, y, z)
#define __pkvm_hyp_donate_host_mmio(x, y, z)	CALL_FROM_OPS(hyp_donate_host_mmio, x, y, z)
#define __pkvm_host_share_hyp(x, y)		CALL_FROM_OPS(host_share_hyp, x, y)
#define __pkvm_host_unshare_hyp(x, y)		CALL_FROM_OPS(host_unshare_hyp, x, y)
#define hyp_pin_shared_mem(x, y)		CALL_FROM_OPS(pin_shared_mem, x, y)
#define hyp_unpin_shared_mem(x, y)		CALL_FROM_OPS(unpin_shared_mem, x, y)
#define hyp_alloc(x)				CALL_FROM_OPS(hyp_alloc, x)
#define hyp_free(x)				CALL_FROM_OPS(hyp_free, x)
#define pkvm_iommu_request_hyp_alloc()		CALL_FROM_OPS(request_hyp_alloc)
#define pkvm_iommu_iotlb_gather_add_page(x, y, z, w) \
	CALL_FROM_OPS(iommu_iotlb_gather_add_page, x, y, z, w)
#define __pkvm_host_use_dma(x, y)		CALL_FROM_OPS(host_use_dma, x, y)
#define __pkvm_host_unuse_dma(x, y)		CALL_FROM_OPS(host_unuse_dma, x, y)
#define hyp_smp_processor_id()			CALL_FROM_OPS(hyp_smp_processor_id)
#define pkvm_iommu_register_pviommu_drv(x)	CALL_FROM_OPS(iommu_register_pviommu_drv, x)

#endif

#endif /* __ARM_SMMU_V3_MODULE_H */
