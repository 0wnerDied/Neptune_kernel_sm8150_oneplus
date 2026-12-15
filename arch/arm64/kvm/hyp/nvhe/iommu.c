// SPDX-License-Identifier: GPL-2.0
/*
 * IOMMU operations for pKVM
 *
 * Copyright (C) 2022 Linaro Ltd.
 */
#include <linux/iommu.h>
#include <kvm/device.h>
#include <linux/log2.h>
#include <asm/kvm_hyp.h>
#include <asm/kvm_hypevents.h>
#include <asm/kvm_pkvm.h>

#include <nvhe/alloc.h>
#include <nvhe/iommu.h>
#include <nvhe/mem_protect.h>
#include <nvhe/pkvm.h>
#include <nvhe/rwlock.h>
#include <nvhe/spinlock.h>

/*
 * Registered by __pkvm_iommu_register_ops before de-privilege, so none of
 * this can be __ro_after_init. Both protected by pkvm_iommu_reg_lock, a slot
 * is reserved before the driver init and filled once its idmap is complete,
 * for_each_drv() skips empty slots.
 */
#define KVM_IOMMU_MAX_DRV	5
static DEFINE_HYP_RWLOCK(pkvm_iommu_reg_lock);
static size_t nr_drivers;
static struct pkvm_iommu_ops *pkvm_iommu_drivers[KVM_IOMMU_MAX_DRV];

static struct hyp_pool iommu_pages_pool_atomic;

/* Hypervisor is non-preemptable, so cur_context can be per cpu. */
DEFINE_PER_CPU(struct pkvm_hyp_vm *, __cur_context);
#define cur_context (*this_cpu_ptr(&__cur_context))

/*
 * Filled by the host on request, see refill_hyp_pool(). The size only bounds
 * the order: 6.
 */
static struct hyp_pool iommu_host_pool;
#define IOMMU_HOST_POOL_ORDER_PAGES	64
/* Set by pkvm_iommu_init() once both pools are initialised. */
static bool iommu_pools_ready;

/*
 * We support multiple drivers for the host kernel, but only one for the guest,
 * this can be registered from the driver.
 */
pkvm_handle_t pviommu_drv_id = KVM_IOMMU_MAX_DRV;

int pkvm_iommu_topup(struct kvm_hyp_memcache *host_mc)
{
	if (!iommu_pools_ready)
		return -EINVAL;

	return refill_hyp_pool(&iommu_host_pool, host_mc);
}

void pkvm_iommu_reclaim(struct kvm_hyp_memcache *host_mc, unsigned long target)
{
	if (!iommu_pools_ready)
		return;

	reclaim_hyp_pool(&iommu_host_pool, host_mc, target);
}

unsigned long pkvm_iommu_reclaimable(void)
{
	if (!iommu_pools_ready)
		return 0;

	return hyp_pool_free_pages(&iommu_host_pool);
}

static struct kvm_hyp_iommu_domain pkvm_iommu_domains[KVM_IOMMU_MAX_DOMAINS];

/* Protects domains in pkvm_iommu_domains */
static DEFINE_HYP_SPINLOCK(pkvm_iommu_domain_lock);

#define IOMMU_PROT_ALLOWLIST KVM_PGTABLE_PROT_RWX

#define for_each_drv(drv) \
	for (typeof(pkvm_iommu_drivers[0]) *_pp = (pkvm_iommu_drivers); \
	     _pp < &pkvm_iommu_drivers[nr_drivers] && ((drv) = *_pp, true); \
	     _pp++) \
		if (drv)

static void pkvm_iommu_drv_lock(void)
{
	hyp_read_lock(&pkvm_iommu_reg_lock);
}

static void pkvm_iommu_drv_unlock(void)
{
	hyp_read_unlock(&pkvm_iommu_reg_lock);
}

static struct pkvm_iommu_ops *get_drv(pkvm_handle_t drv_id)
{
	struct pkvm_iommu_ops *drv = NULL;

	pkvm_iommu_drv_lock();
	if (drv_id < nr_drivers) {
		drv_id = array_index_nospec(drv_id, nr_drivers);
		drv = pkvm_iommu_drivers[drv_id];
	}
	pkvm_iommu_drv_unlock();
	return drv;
}

static inline int pkvm_to_iommu_prot(enum kvm_pgtable_prot prot)
{
	int iommu_prot = 0;

	/* We don't understand that, might be dangerous. */
	WARN_ON((prot & IOMMU_PROT_ALLOWLIST) != prot);

	if (!prot)
		return 0;

	if (prot & KVM_PGTABLE_PROT_R)
		iommu_prot |= IOMMU_READ;
	if (prot & KVM_PGTABLE_PROT_W)
		iommu_prot |= IOMMU_WRITE;

	/* KVM_PGTABLE_PROT_UX is irrelevant for DMA operations, ignore it. */
	if (!(prot & KVM_PGTABLE_PROT_PX))
		iommu_prot |= IOMMU_NOEXEC;

	return iommu_prot;
}

struct pkvm_iommu_snapshot_arg {
	struct pkvm_iommu_ops *ops;
	bool is_memory;
};

static int pkvm_iommu_snapshot_walker(const struct kvm_pgtable_visit_ctx *ctx,
				      enum kvm_pgtable_walk_flags visit)
{
	struct pkvm_iommu_snapshot_arg *arg = ctx->arg;
	bool is_memory = arg->is_memory;
	kvm_pte_t pte = ctx->old;
	u64 start = ctx->addr;
	u64 block_end, end;
	int prot;

	block_end = ALIGN_DOWN(ctx->addr, kvm_granule_size(ctx->level)) +
			kvm_granule_size(ctx->level);
	end = min(ctx->end, block_end);
	/*
	 * Annotated PTEs stay unmapped. Everything else is mapped, including
	 * PTEs the host has not faulted in yet (0) to avoid page faults.
	 */
	if (pte && !kvm_pte_valid(pte))
		return 0;

	/* The software bits of a valid PTE carry page state, not permissions. */
	if (kvm_pte_valid(pte))
		prot = pkvm_to_iommu_prot(kvm_pgtable_stage2_pte_prot(pte) &
					  KVM_PGTABLE_PROT_RWX);
	else
		prot = IOMMU_READ | IOMMU_WRITE;

	if (!is_memory)
		prot |= IOMMU_MMIO | IOMMU_NOEXEC;

	return arg->ops->host_stage2_idmap(start, end, prot);
}

static int pkvm_iommu_snapshot_host_stage2(struct pkvm_iommu_ops *ops,
					   pkvm_handle_t drv_id)
{
	struct kvm_pgtable *pgt = &host_mmu.pgt;
	struct pkvm_iommu_snapshot_arg arg = {
		.ops = ops,
	};
	struct kvm_pgtable_walker walker = {
		.cb	= pkvm_iommu_snapshot_walker,
		.flags	= KVM_PGTABLE_WALK_LEAF,
		.arg	= &arg,
	};
	int ret = 0, i;
	u64 start = 0;

	hyp_spin_lock(&host_mmu.lock);
	for (i = 0; i < hyp_memblock_nr; i++) {
		struct memblock_region *reg = &hyp_memory[i];

		if (start < reg->base) {
			arg.is_memory = false;
			ret = kvm_pgtable_walk(pgt, start, reg->base - start, &walker);
			if (ret)
				goto out_unlock;
		}

		arg.is_memory = true;
		ret = kvm_pgtable_walk(pgt, reg->base, reg->size, &walker);
		if (ret)
			goto out_unlock;

		start = reg->base + reg->size;
	}

	if (start < BIT(pgt->ia_bits)) {
		arg.is_memory = false;
		ret = kvm_pgtable_walk(pgt, start, BIT(pgt->ia_bits) - start, &walker);
		if (ret)
			goto out_unlock;
	}

	if (ops->host_stage2_idmap_complete)
		ops->host_stage2_idmap_complete(true);

	/*
	 * Publish under host_mmu.lock so no stage-2 update is missed after the
	 * snapshot, and nest pkvm_iommu_reg_lock inside host_mmu.lock to match
	 * pkvm_iommu_host_stage2_idmap().
	 */
	hyp_write_lock(&pkvm_iommu_reg_lock);
	pkvm_iommu_drivers[drv_id] = ops;
	hyp_write_unlock(&pkvm_iommu_reg_lock);

out_unlock:
	hyp_spin_unlock(&host_mmu.lock);
	return ret;
}

int pkvm_iommu_init_atomic_pool(struct kvm_hyp_memcache *atomic_mc)
{
	int ret;

	/* Can not use this HVC with kvm-arm.iommu_pgt_mem != 0 */
	if (iommu_pages_pool_atomic.max_order)
		return -EINVAL;

	ret = hyp_pool_init_empty(&iommu_pages_pool_atomic, 1024 /* order = 10 */);
	if (ret)
		return ret;

	return refill_hyp_pool(&iommu_pages_pool_atomic, atomic_mc);
}

int pkvm_iommu_init(void *pool_base, unsigned int nr_pages)
{
	int ret;

	if (nr_pages) {
		ret = hyp_pool_init(&iommu_pages_pool_atomic, hyp_virt_to_pfn(pool_base),
				    nr_pages, 0);
		if (ret)
			return ret;
	}

	ret = hyp_pool_init_empty(&iommu_host_pool, IOMMU_HOST_POOL_ORDER_PAGES);
	if (ret)
		return ret;

	iommu_pools_ready = true;
	return 0;
}

int pkvm_iommu_register_ops(struct pkvm_iommu_ops *ops, pkvm_handle_t *drv_id)
{
	int ret;

	*drv_id = 0;

	if (!ops || !ops->init || !ops->host_stage2_idmap)
		return -ENODEV;

	hyp_write_lock(&pkvm_iommu_reg_lock);
	if (nr_drivers == KVM_IOMMU_MAX_DRV) {
		hyp_write_unlock(&pkvm_iommu_reg_lock);
		return -EBUSY;
	}
	*drv_id = nr_drivers++;
	hyp_write_unlock(&pkvm_iommu_reg_lock);

	/*
	 * Init may require donation which has to be done outside the reg lock.
	 * The driver spot is already reserved so no race can happen on it.
	 */
	ret = ops->init(*drv_id);
	if (ret)
		return ret;

	return pkvm_iommu_snapshot_host_stage2(ops, *drv_id);
}

int pkvm_iommu_host_stage2_idmap(phys_addr_t start, phys_addr_t end,
				 enum kvm_pgtable_prot prot)
{
	struct pkvm_iommu_ops *pkvm_iommu_ops;
	int ret = 0;

	hyp_assert_lock_held(&host_mmu.lock);

	trace_iommu_idmap(start, end, prot);
	pkvm_iommu_drv_lock();
	for_each_drv(pkvm_iommu_ops) {
		/*
		 * A failure after the first driver cannot be rolled back, the
		 * previous prot is unknown. The caller treats it as fatal.
		 */
		ret = pkvm_iommu_ops->host_stage2_idmap(start, end, pkvm_to_iommu_prot(prot));
		if (ret)
			break;
	}
	pkvm_iommu_drv_unlock();
	return ret;
}

void pkvm_iommu_host_stage2_idmap_complete(bool map)
{
	struct pkvm_iommu_ops *pkvm_iommu_ops;

	hyp_assert_lock_held(&host_mmu.lock);

	trace_iommu_idmap_complete(map);
	pkvm_iommu_drv_lock();
	for_each_drv(pkvm_iommu_ops) {
		if (pkvm_iommu_ops->host_stage2_idmap_complete)
			pkvm_iommu_ops->host_stage2_idmap_complete(map);
	}
	pkvm_iommu_drv_unlock();
}

/*
 * Returns current running vcpu, this is only called if the CPU is running
 * and needed when the vcpu context is required, as for the per-cpu requests.
 */
static struct pkvm_hyp_vcpu *__get_vcpu(void)
{
	struct kvm_vcpu *vcpu = host_data_ptr(host_ctxt)->__hyp_running_vcpu;

	return vcpu ? container_of(vcpu, struct pkvm_hyp_vcpu, vcpu) : NULL;
}

/*
 * Returns current context, that also include teardown of a VM, this is needed
 * as the core hypervisor can free guest domains after a guest dies.
 * However the teardown has to be done from the VM context so the memory go
 * back to the correct pool.
 */
static struct pkvm_hyp_vm *__get_vm(void)
{
	struct pkvm_hyp_vcpu *hyp_vcpu = __get_vcpu();

	if (hyp_vcpu)
		return pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);

	/* Maybe guest is not loaded but we are in teardown context. */
	return cur_context;
}

/*
 * The request the host reads back: the one of the running vCPU, or the one of
 * this CPU for a host hypercall. NULL in a teardown context: no vCPU exit
 * follows that could serve a request.
 */
static struct pkvm_hyp_req *__get_hyp_req(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	if (hyp_vcpu)
		return &hyp_vcpu->host_vcpu->arch.pkvm_hyp_req;
	if (cur_context)
		return NULL;
	return this_cpu_ptr(&host_hyp_reqs);
}

static void *__pkvm_iommu_alloc_pages(struct hyp_pool *pool, u8 order)
{
	struct pkvm_hyp_req *req = __get_hyp_req(__get_vcpu());
	void *p;

	p = hyp_alloc_pages(pool, order);
	if (p)
		return p;

	if (req) {
		req->type = PKVM_HYP_REQ_IOMMU_ALLOC;
		req->mem.nr_pages = 1 << order;
	}
	return NULL;
}

static void __pkvm_iommu_free_pages(struct hyp_pool *pool, void *ptr)
{
	hyp_put_page(pool, ptr);
}

void *pkvm_iommu_alloc_pages(u8 order)
{
	struct pkvm_hyp_vm *vm = __get_vm();
	struct hyp_pool *pool;

	if (vm)
		pool = &vm->iommu_pool;
	else
		pool = &iommu_host_pool;

	return __pkvm_iommu_alloc_pages(pool, order);
}

void pkvm_iommu_free_pages(void *ptr)
{
	struct pkvm_hyp_vm *vm = __get_vm();
	struct hyp_pool *pool;

	if (vm)
		pool = &vm->iommu_pool;
	else
		pool = &iommu_host_pool;

	__pkvm_iommu_free_pages(pool, ptr);
}

void *pkvm_iommu_alloc_pages_atomic(u8 order)
{
	return hyp_alloc_pages(&iommu_pages_pool_atomic, order);
}

void pkvm_iommu_free_pages_atomic(void *ptr)
{
	hyp_put_page(&iommu_pages_pool_atomic, ptr);
}

bool pkvm_iommu_host_dabt_handler(struct user_pt_regs *regs, u64 esr, u64 addr)
{
	struct pkvm_iommu_ops *pkvm_iommu_ops;
	bool handled = false;

	pkvm_iommu_drv_lock();
	for_each_drv(pkvm_iommu_ops) {
		if (pkvm_iommu_ops->dabt_handler &&
		    pkvm_iommu_ops->dabt_handler(regs, esr, addr)) {
			handled = true;
			break;
		}
	}
	pkvm_iommu_drv_unlock();
	return handled;
}

static struct kvm_hyp_iommu_domain *handle_to_domain(pkvm_handle_t domain_id)
{
	if (domain_id >= KVM_IOMMU_MAX_DOMAINS)
		return NULL;

	domain_id = array_index_nospec(domain_id, KVM_IOMMU_MAX_DOMAINS);

	return &pkvm_iommu_domains[domain_id];
}

/*
 * Take a reference on an allocated domain.
 * Pairs with the release in alloc_domain().
 */
static int domain_get(struct kvm_hyp_iommu_domain *domain)
{
	int refs = atomic_read_acquire(&domain->refs);
	struct pkvm_hyp_vm *vm = __get_vm();

	/*
	 * The host has the lower half of the IDs. A reference it takes on a
	 * guest domain races with pkvm_iommu_force_free_domain().
	 */
	if (!vm && domain - pkvm_iommu_domains >= KVM_IOMMU_MAX_HOST_DOMAINS)
		return -EPERM;

	do {
		if (refs <= 0 || refs == INT_MAX)
			return -EINVAL;
		/* A non-owner must not change the count, the owner's free tests it. */
		if (READ_ONCE(domain->owner) != vm)
			return -EPERM;
	} while (!atomic_try_cmpxchg_acquire(&domain->refs, &refs, refs + 1));

	/* check done after refcount is elevated to avoid race with alloc_domain */
	if (domain->owner != vm) {
		atomic_dec_return_release(&domain->refs);
		return -EPERM;
	}

	return 0;
}

static void domain_put(struct kvm_hyp_iommu_domain *domain)
{
	struct pkvm_hyp_vm *vm = __get_vm();

	/* The domain can be freed once the reference is dropped. */
	WARN_ON(domain->owner != vm);
	BUG_ON(atomic_dec_return_release(&domain->refs) <= 0);
}

int pkvm_iommu_alloc_domain(pkvm_handle_t drv_id, pkvm_handle_t iommu_id,
			    pkvm_handle_t domain_id, unsigned int type)
{
	struct pkvm_hyp_vm *vm = __get_vm();
	struct kvm_hyp_iommu_domain *domain;
	struct pkvm_iommu_ops *pkvm_iommu_ops = get_drv(drv_id);
	int ret = -EINVAL;

	if (!pkvm_iommu_ops || !pkvm_iommu_ops->alloc_domain)
		return -ENODEV;

	/*
	 * Host only has access to the lower half of the domain IDs.
	 * Guest ID space is managed by the hypervisor, so it is trusted.
	 */
	if (!vm && (domain_id >= (KVM_IOMMU_MAX_DOMAINS >> 1)))
		return -EINVAL;

	domain = handle_to_domain(domain_id);
	if (!domain)
		return -ENOMEM;

	hyp_spin_lock(&pkvm_iommu_domain_lock);
	if (atomic_read(&domain->refs))
		goto out_unlock;

	domain->domain_id = domain_id;
	ret = pkvm_iommu_ops->alloc_domain(iommu_id, domain, type);
	if (ret)
		goto out_unlock;

	domain->driver = pkvm_iommu_ops;
	domain->owner = vm;

	atomic_set_release(&domain->refs, 1);
out_unlock:
	hyp_spin_unlock(&pkvm_iommu_domain_lock);
	return ret;
}

int pkvm_iommu_free_domain(pkvm_handle_t domain_id)
{
	struct kvm_hyp_iommu_domain *domain;
	struct pkvm_iommu_ops *pkvm_iommu_ops;
	struct pkvm_hyp_vm *vm = __get_vm();
	int ret = 0, refs;

	domain = handle_to_domain(domain_id);
	if (!domain)
		return -EINVAL;

	hyp_spin_lock(&pkvm_iommu_domain_lock);
	if (domain->owner != vm) {
		ret = -EPERM;
		goto out_unlock;
	}

	refs = atomic_cmpxchg_acquire(&domain->refs, 1, 0);
	if (refs != 1) {
		/* Not allocated, or devices still attached */
		ret = refs ? -EBUSY : -EINVAL;
		goto out_unlock;
	}

	pkvm_iommu_ops = domain->driver;
	if (!pkvm_iommu_ops || !pkvm_iommu_ops->free_domain) {
		atomic_set_release(&domain->refs, 1);
		ret = -ENODEV;
		goto out_unlock;
	}

	pkvm_iommu_ops->free_domain(domain);
	memset(domain, 0, sizeof(*domain));
out_unlock:
	hyp_spin_unlock(&pkvm_iommu_domain_lock);

	return ret;
}

int pkvm_iommu_force_free_domain(pkvm_handle_t domain_id, struct pkvm_hyp_vm *vm)
{
	struct kvm_hyp_iommu_domain *domain = handle_to_domain(domain_id);
	struct pkvm_iommu_ops *pkvm_iommu_ops;
	int ret = 0;

	BUG_ON(!domain);
	cur_context = vm;

	hyp_spin_lock(&pkvm_iommu_domain_lock);
	pkvm_iommu_ops = domain->driver;
	if (!pkvm_iommu_ops || !pkvm_iommu_ops->free_domain) {
		ret = -ENODEV;
		goto out_unlock;
	}

	atomic_set(&domain->refs, 0);
	pkvm_iommu_ops->free_domain(domain);
	memset(domain, 0, sizeof(*domain));

out_unlock:
	hyp_spin_unlock(&pkvm_iommu_domain_lock);
	cur_context = NULL;

	return ret;
}

int pkvm_iommu_attach_dev(pkvm_handle_t iommu_id, pkvm_handle_t domain_id,
			  u32 endpoint_id, u32 pasid, u32 pasid_bits, unsigned long flags)
{
	int ret;
	struct kvm_hyp_iommu_domain *domain;
	struct pkvm_iommu_ops *pkvm_iommu_ops;
	struct pkvm_hyp_vm *vm = __get_vm();

	/*
	 * Make sure device can't transition to/from VMs while in the middle of attach.
	 */
	ret = pkvm_devices_get_context(iommu_id, endpoint_id, vm);
	if (ret)
		return ret;

	hyp_spin_lock(&pkvm_iommu_domain_lock);
	domain = handle_to_domain(domain_id);
	if (!domain || domain_get(domain)) {
		ret = -EINVAL;
		goto out_unlock;
	}

	pkvm_iommu_ops = domain->driver;
	if (!pkvm_iommu_ops || !pkvm_iommu_ops->attach_dev) {
		ret = -ENODEV;
		domain_put(domain);
		goto out_unlock;
	}

	ret = pkvm_iommu_ops->attach_dev(iommu_id, domain,
					 endpoint_id, pasid, pasid_bits, flags);
	if (ret)
		domain_put(domain);
out_unlock:
	hyp_spin_unlock(&pkvm_iommu_domain_lock);
	pkvm_devices_put_context(iommu_id, endpoint_id);

	return ret;
}

int pkvm_iommu_detach_dev(pkvm_handle_t iommu_id, pkvm_handle_t domain_id,
			  u32 endpoint_id, u32 pasid)
{
	int ret;
	struct kvm_hyp_iommu_domain *domain;
	struct pkvm_iommu_ops *pkvm_iommu_ops;
	struct pkvm_hyp_vm *vm = __get_vm();

	/* See pkvm_iommu_attach_dev(). */
	ret = pkvm_devices_get_context(iommu_id, endpoint_id, vm);
	if (ret)
		return ret;

	hyp_spin_lock(&pkvm_iommu_domain_lock);
	domain = handle_to_domain(domain_id);
	if (!domain || atomic_read(&domain->refs) <= 1) {
		ret = -EINVAL;
		goto out_unlock;
	}

	if (domain->owner != vm) {
		ret = -EPERM;
		goto out_unlock;
	}

	pkvm_iommu_ops = domain->driver;
	if (!pkvm_iommu_ops || !pkvm_iommu_ops->detach_dev) {
		ret = -ENODEV;
		goto out_unlock;
	}

	ret = pkvm_iommu_ops->detach_dev(iommu_id, domain, endpoint_id, pasid);
	if (ret)
		goto out_unlock;
	domain_put(domain);
out_unlock:
	hyp_spin_unlock(&pkvm_iommu_domain_lock);
	pkvm_devices_put_context(iommu_id, endpoint_id);
	return ret;
}

#define IOMMU_PROT_MASK (IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE |\
			 IOMMU_NOEXEC | IOMMU_MMIO | IOMMU_PRIV)

int pkvm_iommu_map_pages(pkvm_handle_t domain_id,
			 unsigned long iova, phys_addr_t paddr, size_t pgsize,
			 size_t pgcount, int prot, unsigned long *mapped)
{
	size_t size;
	int ret;
	struct kvm_hyp_iommu_domain *domain;
	struct pkvm_iommu_ops *pkvm_iommu_ops;

	*mapped = 0;

	if (prot & ~IOMMU_PROT_MASK)
		return -EOPNOTSUPP;

	if (__builtin_mul_overflow(pgsize, pgcount, &size) ||
	    iova + size < iova || paddr + size < paddr)
		return -E2BIG;

	if (!is_power_of_2(pgsize) || !pgcount || !IS_ALIGNED(iova | paddr, pgsize))
		return -EINVAL;

	domain = handle_to_domain(domain_id);
	if (!domain || domain_get(domain))
		return -ENOENT;

	pkvm_iommu_ops = domain->driver;
	if (!pkvm_iommu_ops || !pkvm_iommu_ops->map_pages) {
		domain_put(domain);
		return -ENODEV;
	}

	ret = pkvm_iommu_ops->map_pages(domain, iova, paddr, pgsize, pgcount,
				       prot, mapped);
	domain_put(domain);
	return ret;
}

static void pkvm_iommu_iotlb_sync(struct kvm_hyp_iommu_domain *domain,
				  struct iommu_iotlb_gather *gather)
{
	if (domain->driver->iotlb_sync)
		domain->driver->iotlb_sync(domain, gather);

	iommu_iotlb_gather_init(gather);
}

void pkvm_iommu_iotlb_gather_add_page(struct kvm_hyp_iommu_domain *domain,
				      struct iommu_iotlb_gather *gather,
				      unsigned long iova, size_t size)
{
	/*
	 * As iommu_iotlb_gather_add_page(): a page disjoint from the gathered
	 * range, or of another size, flushes it first.
	 */
	if ((gather->pgsize && gather->pgsize != size) ||
	    iommu_iotlb_gather_is_disjoint(gather, iova, size))
		pkvm_iommu_iotlb_sync(domain, gather);

	gather->pgsize = size;
	iommu_iotlb_gather_add_range(gather, iova, size);
}

size_t pkvm_iommu_unmap_pages(pkvm_handle_t domain_id, unsigned long iova,
			      size_t pgsize, size_t pgcount)
{
	struct kvm_hyp_iommu_domain *domain;
	struct pkvm_iommu_ops *pkvm_iommu_ops;
	struct iommu_iotlb_gather gather;
	size_t size;
	size_t unmapped;

	if (!is_power_of_2(pgsize) || !pgcount || !IS_ALIGNED(iova, pgsize))
		return 0;

	if (__builtin_mul_overflow(pgsize, pgcount, &size) ||
	    iova + size < iova)
		return 0;

	domain = handle_to_domain(domain_id);
	if (!domain || domain_get(domain))
		return 0;

	pkvm_iommu_ops = domain->driver;
	if (!pkvm_iommu_ops || !pkvm_iommu_ops->unmap_pages) {
		domain_put(domain);
		return 0;
	}

	iommu_iotlb_gather_init(&gather);
	unmapped = pkvm_iommu_ops->unmap_pages(domain, iova, pgsize, pgcount, &gather);
	pkvm_iommu_iotlb_sync(domain, &gather);
	domain_put(domain);
	return unmapped;
}

phys_addr_t pkvm_iommu_iova_to_phys(pkvm_handle_t domain_id, unsigned long iova)
{
	phys_addr_t phys = 0;
	struct kvm_hyp_iommu_domain *domain;
	struct pkvm_iommu_ops *pkvm_iommu_ops;

	domain = handle_to_domain(domain_id);
	if (!domain || domain_get(domain))
		return 0;

	pkvm_iommu_ops = domain->driver;
	if (!pkvm_iommu_ops || !pkvm_iommu_ops->iova_to_phys) {
		domain_put(domain);
		return 0;
	}

	phys = pkvm_iommu_ops->iova_to_phys(domain, iova);
	domain_put(domain);
	return phys;
}

int pkvm_iommu_request_hyp_alloc(void)
{
	struct pkvm_hyp_req *req = __get_hyp_req(__get_vcpu());
	u32 nr_pages = hyp_alloc_topup_needed();

	if (!nr_pages)
		return -ENOENT;

	if (!req)
		return -EINVAL;

	if (req->type != PKVM_HYP_NO_REQ)
		return -EBUSY;

	req->type = PKVM_HYP_REQ_HYP_ALLOC;
	req->mem.nr_pages = nr_pages;
	return 0;
}

int pkvm_iommu_set_identity(pkvm_handle_t drv_id, pkvm_handle_t iommu, u32 dev,
			    bool on, unsigned long flags)
{
	struct pkvm_iommu_ops *pkvm_iommu_ops = get_drv(drv_id);
	int ret;

	if (!pkvm_iommu_ops || !pkvm_iommu_ops->set_identity)
		return -ENODEV;

	/* set_identity not exposed to guests. */
	ret = pkvm_devices_get_context(iommu, dev, NULL);
	if (ret)
		return ret;
	ret = pkvm_iommu_ops->set_identity(iommu, dev, on, flags);
	pkvm_devices_put_context(iommu, dev);
	return ret;
}

size_t pkvm_iommu_map_sg(pkvm_handle_t domain_id, unsigned long iova, struct pkvm_iommu_sg *sg,
			 unsigned int nent, unsigned int prot)
{
	int ret;
	size_t total_mapped = 0, mapped;
	struct kvm_hyp_iommu_domain *domain;
	phys_addr_t phys;
	size_t size, pgsize, pgcount;
	unsigned int orig_nent = nent;
	struct pkvm_iommu_sg *orig_sg = sg;
	struct pkvm_iommu_ops *pkvm_iommu_ops;

	if (prot & ~IOMMU_PROT_MASK)
		return 0;

	domain = handle_to_domain(domain_id);
	if (!domain || domain_get(domain))
		return 0;

	pkvm_iommu_ops = domain->driver;
	if (!pkvm_iommu_ops || !pkvm_iommu_ops->map_pages)
		goto out_put_domain;

	ret = hyp_pin_shared_mem(sg, sg + nent);
	if (ret)
		goto out_put_domain;

	while (nent--) {
		phys = READ_ONCE(sg->phys);
		pgsize = READ_ONCE(sg->pgsize);
		pgcount = READ_ONCE(sg->pgcount);

		if (__builtin_mul_overflow(pgsize, pgcount, &size) ||
		    iova + size < iova || phys + size < phys)
			goto out_unpin_sg;

		if (!is_power_of_2(pgsize) || !pgcount || !IS_ALIGNED(iova | phys, pgsize))
			goto out_unpin_sg;

		mapped = 0;
		pkvm_iommu_ops->map_pages(domain, iova, phys, pgsize, pgcount, prot, &mapped);
		total_mapped += mapped;
		iova += mapped;
		/* Might need memory */
		if (mapped != size)
			break;
		sg++;
	}

out_unpin_sg:
	hyp_unpin_shared_mem(orig_sg, orig_sg + orig_nent);
out_put_domain:
	domain_put(domain);
	return total_mapped;
}

int pkvm_iommu_iotlb_sync_map(pkvm_handle_t domain_id,
			      unsigned long iova, size_t size)
{
	struct kvm_hyp_iommu_domain *domain;
	struct pkvm_iommu_ops *pkvm_iommu_ops;
	int ret;

	if (!size || (iova + size < iova))
		return -EINVAL;

	domain = handle_to_domain(domain_id);
	if (!domain || domain_get(domain))
		return -ENOENT;

	pkvm_iommu_ops = domain->driver;
	if (!pkvm_iommu_ops || !pkvm_iommu_ops->iotlb_sync_map) {
		domain_put(domain);
		return -ENODEV;
	}

	/*
	 * Currently map does not build gather, only sync everything.
	 *
	 * When the gather stops being discarded, we will need to change
	 * this API to pass a domain to iotlb_sync and handle correctly the
	 * tracking of IOVAs.
	 */
	ret = pkvm_iommu_ops->iotlb_sync_map(domain, iova, size);
	domain_put(domain);
	return ret;
}

int pkvm_iommu_register_pviommu_drv(pkvm_handle_t drv_id)
{
	return cmpxchg_release(&pviommu_drv_id, KVM_IOMMU_MAX_DRV, drv_id) ==
		KVM_IOMMU_MAX_DRV ? 0 : -EBUSY;
}

int pkvm_iommu_dev_block_dma(pkvm_handle_t iommu_id, u32 endpoint_id, bool host_to_guest)
{
	struct pkvm_iommu_ops *pkvm_iommu_ops = get_drv(pviommu_drv_id);

	if (!pkvm_iommu_ops || !pkvm_iommu_ops->dev_block_dma)
		return -ENODEV;

	return pkvm_iommu_ops->dev_block_dma(iommu_id, endpoint_id, host_to_guest);
}

int pkvm_iommu_use_dma(u64 phys_addr, size_t size)
{
	return __pkvm_use_dma(phys_addr, size, __get_vm());
}

int pkvm_iommu_unuse_dma(u64 phys_addr, size_t size)
{
	return __pkvm_unuse_dma(phys_addr, size, __get_vm());
}

int pkvm_iommu_id_to_token(pkvm_handle_t id, u64 *out_token)
{
	struct pkvm_iommu_ops *pkvm_iommu_ops = get_drv(pviommu_drv_id);

	if (!pkvm_iommu_ops || !pkvm_iommu_ops->get_iommu_token_by_id)
		return -ENODEV;
	return pkvm_iommu_ops->get_iommu_token_by_id(id, out_token);
}
