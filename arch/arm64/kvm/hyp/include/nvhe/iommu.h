/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __ARM64_KVM_NVHE_IOMMU_H__
#define __ARM64_KVM_NVHE_IOMMU_H__

#include <linux/iommu.h>

#include <asm/kvm_host.h>
#include <asm/kvm_pgtable.h>

/*
 * One of the KVM_IOMMU_MAX_DOMAINS static domains, shared by all IOMMUs.
 * @refs is 0 when free, 1 once allocated, plus one per attached device.
 */
struct pkvm_iommu_ops;
struct pkvm_hyp_vm;

struct kvm_hyp_iommu_domain {
	atomic_t		refs;
	pkvm_handle_t		domain_id;
	void			*priv;
	/* The driver that allocated the domain, set while it is allocated. */
	struct pkvm_iommu_ops	*driver;
	void			*owner;
};

int pkvm_iommu_dev_block_dma(pkvm_handle_t iommu_id, u32 endpoint_id, bool host_to_guest);

int pkvm_iommu_force_free_domain(pkvm_handle_t domain_id, struct pkvm_hyp_vm *vm);
int pkvm_iommu_id_to_token(pkvm_handle_t smmu_id, u64 *out_token);

struct pkvm_iommu_ops {
	int (*init)(pkvm_handle_t drv_id);
	/*
	 * Mirror [start, end) of the host stage-2 with IOMMU_* @prot, where 0
	 * unmaps. Called with host_mmu.lock held. A range may already be mapped
	 * with the same @prot, which must succeed.
	 */
	int (*host_stage2_idmap)(phys_addr_t start, phys_addr_t end, int prot);
	/*
	 * Emulate a host data abort on MMIO @addr
	 * @esr has a valid instruction syndrome and @regs holds the host x0-x30,
	 * SRT 31 is the zero register. Return true if the access was emulated,
	 * which would skip the instruction.
	 */
	bool (*dabt_handler)(struct user_pt_regs *regs, u64 esr, u64 addr);
	/*
	 * Optional. Called with host_mmu.lock held after a batch of
	 * host_stage2_idmap() calls; @map says whether the batch mapped or unmapped.
	 */
	void (*host_stage2_idmap_complete)(bool map);
	/*
	 * Set up @domain of @type on @iommu_id, @domain->priv is the driver's.
	 * Both called with the domain lock held.
	 */
	int (*alloc_domain)(pkvm_handle_t iommu_id, struct kvm_hyp_iommu_domain *domain,
			    unsigned int type);
	void (*free_domain)(struct kvm_hyp_iommu_domain *domain);
	/*
	 * Attach endpoint @dev of @iommu to @domain, or detach it. Called with
	 * the domain lock held, @domain is allocated. detach_dev() must fail if
	 * the endpoint is not attached to @domain, the domain reference is
	 * dropped on success.
	 */
	int (*attach_dev)(pkvm_handle_t iommu, struct kvm_hyp_iommu_domain *domain,
			  unsigned int dev, u32 pasid, u32 pasid_bits, unsigned long flags);
	int (*detach_dev)(pkvm_handle_t iommu, struct kvm_hyp_iommu_domain *domain,
			  unsigned int dev, u32 pasid);
	/*
	 * Page table operations on an allocated @domain, called without the
	 * domain lock, arguments validated. map_pages() sets @mapped to the bytes
	 * mapped before a failure and returns -ENOMEM with a pending request when
	 * the host must top up the IOMMU pool. The driver calls
	 * pkvm_iommu_use_dma() before mapping and pkvm_iommu_unuse_dma() after
	 * unmapping and invalidating the TLBs. unmap_pages() batches the
	 * invalidations in @gather with pkvm_iommu_iotlb_gather_add_page(),
	 * iotlb_sync() issues them.
	 */
	int (*map_pages)(struct kvm_hyp_iommu_domain *domain,
			 unsigned long iova, phys_addr_t paddr, size_t pgsize,
			 size_t pgcount, int prot, unsigned long *mapped);
	size_t (*unmap_pages)(struct kvm_hyp_iommu_domain *domain, unsigned long iova,
			      size_t pgsize, size_t pgcount,
			      struct iommu_iotlb_gather *gather);
	void (*iotlb_sync)(struct kvm_hyp_iommu_domain *domain,
			   struct iommu_iotlb_gather *gather);
	phys_addr_t (*iova_to_phys)(struct kvm_hyp_iommu_domain *domain, unsigned long iova);
	/*
	 * Put endpoint @dev in (@on) or out of the identity mapping, outside of
	 * the domain tracking: the host keeps attach/detach for domains only.
	 */
	int (*set_identity)(pkvm_handle_t iommu, u32 dev, bool on, unsigned long flags);
	/* Optional, as iommu_domain_ops iotlb_sync_map() on an allocated @domain */
	int (*iotlb_sync_map)(struct kvm_hyp_iommu_domain *domain,
			      unsigned long iova, size_t size);
	int (*dev_block_dma)(pkvm_handle_t iommu, u32 endpoint_id,
			     bool is_host_to_guest);
	int (*get_iommu_token_by_id)(pkvm_handle_t smmu_id, u64 *out_token);
};

int pkvm_iommu_init(void *pool_base, unsigned int nr_pages);
int pkvm_iommu_register_ops(struct pkvm_iommu_ops *ops, pkvm_handle_t *drv_id);
int pkvm_iommu_init_atomic_pool(struct kvm_hyp_memcache *atomic_mc);

/* PKVM_TOPUP_HYP_IOMMU handlers for the pool filled by the host */
int pkvm_iommu_topup(struct kvm_hyp_memcache *host_mc);
void pkvm_iommu_reclaim(struct kvm_hyp_memcache *host_mc, unsigned long target);
unsigned long pkvm_iommu_reclaimable(void);

int pkvm_iommu_host_stage2_idmap(phys_addr_t start, phys_addr_t end,
				 enum kvm_pgtable_prot prot);
void pkvm_iommu_host_stage2_idmap_complete(bool map);

/*
 * Allocate pages from the IOMMU carveout, returns zeroed memory. The carveout
 * is sized at boot, so this cannot be topped up from the host.
 */
void *pkvm_iommu_alloc_pages_atomic(u8 order);
/* Free pages from pkvm_iommu_alloc_pages_atomic(). */
void pkvm_iommu_free_pages_atomic(void *ptr);
/* Same from the pool topped up by the host, see refill_hyp_pool(). */
void *pkvm_iommu_alloc_pages(u8 order);
void pkvm_iommu_free_pages(void *ptr);

/* IOMMU variants for drivers which are clueless about VCPUs. */
int pkvm_iommu_use_dma(u64 phys_addr, size_t size);
int pkvm_iommu_unuse_dma(u64 phys_addr, size_t size);

bool pkvm_iommu_host_dabt_handler(struct user_pt_regs *regs, u64 esr, u64 addr);

/* Hypercall handlers */
int pkvm_iommu_alloc_domain(pkvm_handle_t drv_id, pkvm_handle_t iommu_id,
			    pkvm_handle_t domain_id, unsigned int type);
int pkvm_iommu_free_domain(pkvm_handle_t domain_id);
int pkvm_iommu_attach_dev(pkvm_handle_t iommu_id, pkvm_handle_t domain_id,
			  u32 endpoint_id, u32 pasid, u32 pasid_bits,
			  unsigned long flags);
int pkvm_iommu_detach_dev(pkvm_handle_t iommu_id, pkvm_handle_t domain_id,
			  u32 endpoint_id, u32 pasid);
int pkvm_iommu_map_pages(pkvm_handle_t domain_id,
			 unsigned long iova, phys_addr_t paddr, size_t pgsize,
			 size_t pgcount, int prot, unsigned long *mapped);
size_t pkvm_iommu_unmap_pages(pkvm_handle_t domain_id, unsigned long iova,
			      size_t pgsize, size_t pgcount);
phys_addr_t pkvm_iommu_iova_to_phys(pkvm_handle_t domain_id, unsigned long iova);
int pkvm_iommu_set_identity(pkvm_handle_t drv_id, pkvm_handle_t iommu, u32 dev,
			    bool on, unsigned long flags);
size_t pkvm_iommu_map_sg(pkvm_handle_t domain_id, unsigned long iova, struct pkvm_iommu_sg *sg,
			 unsigned int nent, unsigned int prot);
int pkvm_iommu_iotlb_sync_map(pkvm_handle_t domain_id,
			      unsigned long iova, size_t size);

/* For drivers, same as iommu_iotlb_gather_add_page() with iotlb_sync() */
void pkvm_iommu_iotlb_gather_add_page(struct kvm_hyp_iommu_domain *domain,
				      struct iommu_iotlb_gather *gather,
				      unsigned long iova, size_t size);
/* For drivers, see the request_hyp_alloc module op */
int pkvm_iommu_request_hyp_alloc(void);

int pkvm_iommu_register_pviommu_drv(pkvm_handle_t iommu_id);

extern pkvm_handle_t pviommu_drv_id;
#endif /* __ARM64_KVM_NVHE_IOMMU_H__ */
