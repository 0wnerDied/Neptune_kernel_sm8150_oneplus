// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Google LLC
 * Author: Mostafa Saleh <smostafa@google.com>
 */

#include <linux/kvm_host.h>

#include <asm/kvm_mmu.h>
#include <asm/kvm_pkvm.h>

static DEFINE_MUTEX(pkvm_iommu_reg_lock);
/* Both protected by pkvm_iommu_reg_lock until pkvm_iommu_init_driver(). */
static LIST_HEAD(pkvm_iommu_drivers);
static unsigned int requested_pool_pages;

/**
 * pkvm_iommu_register_driver() - Register the kernel side of an IOMMU driver
 * @kern_ops: Kernel side of the driver, called from pkvm_iommu_init_driver().
 * @nr_pages: Number of pages the driver needs from the IOMMU pool, see
 *            kvm-arm.iommu_pgt_mem. The pool must hold the pages of all the
 *            registered drivers. Zero when kvm-arm.iommu_pgt_mem is zero and
 *            the driver fills the pool with pkvm_iommu_init_atomic_pool().
 *
 * Call before pKVM is finalised, from an initcall or from a module loaded by
 * pkvm_load_early_modules(). The hypervisor ops are registered from
 * init_driver() with pkvm_iommu_register_hyp_ops().
 *
 * Return: 0 on success.
 */
int pkvm_iommu_register_driver(struct pkvm_iommu_driver *kern_ops,
			       unsigned int nr_pages)
{
	guard(mutex)(&pkvm_iommu_reg_lock);

	if (!is_protected_kvm_enabled() ||
	    static_branch_likely(&kvm_protected_mode_initialized))
		return -EPERM;

	if (!kern_ops)
		return -ENODEV;

	/*
	 * A driver that asks for no pages uses pkvm_iommu_init_atomic_pool(),
	 * which needs an empty boot pool.
	 */
	if (!nr_pages && pkvm_iommu_pages())
		return -EINVAL;

	if (nr_pages + requested_pool_pages > pkvm_iommu_pages()) {
		kvm_err("IOMMU pool needs kvm-arm.iommu_pgt_mem=%luK or more\n",
			(nr_pages + requested_pool_pages) * PAGE_SIZE / SZ_1K);
		return -ENOMEM;
	}

	list_add(&kern_ops->node, &pkvm_iommu_drivers);
	requested_pool_pages += nr_pages;
	return 0;
}
EXPORT_SYMBOL(pkvm_iommu_register_driver);

/**
 * pkvm_iommu_register_hyp_ops() - Register the hypervisor IOMMU driver
 * @hyp_ops: Hypervisor address of the ops.
 * @drv_id: Set to the driver id on success, for pkvm_iommu_alloc_domain()
 *          and pkvm_iommu_set_identity().
 *
 * The hypervisor runs the driver init and mirrors the host stage-2. Only
 * available before de-privilege, call from init_driver().
 *
 * Return: 0 on success.
 */
int pkvm_iommu_register_hyp_ops(struct pkvm_iommu_ops *hyp_ops, pkvm_handle_t *drv_id)
{
	int ret;

	if (!hyp_ops)
		return -ENODEV;

	ret = kvm_call_hyp_nvhe(__pkvm_iommu_register_ops, hyp_ops);
	if (ret < 0)
		return ret;

	*drv_id = ret;
	return 0;
}
EXPORT_SYMBOL(pkvm_iommu_register_hyp_ops);

/**
 * pkvm_iommu_init_atomic_pool() - Initialise the IOMMU atomic pool from a memcache
 * @atomic_mc: Pages for the pool. Each one is allocated as a whole, the pool
 *             does not split or merge them.
 *
 * Alternative to kvm-arm.iommu_pgt_mem, which must be zero, for a driver
 * registered with no pages. Only available before de-privilege, call from
 * init_driver(). The hypervisor owns the pages it has taken, including on
 * failure, so do not free @atomic_mc afterwards.
 *
 * Return: 0 on success.
 */
int pkvm_iommu_init_atomic_pool(struct kvm_hyp_memcache *atomic_mc)
{
	return kvm_call_hyp_nvhe(__pkvm_iommu_init_atomic_pool,
				 atomic_mc->head, atomic_mc->nr_pages);
}
EXPORT_SYMBOL(pkvm_iommu_init_atomic_pool);

/*
 * Called from finalize_pkvm() after the early modules are loaded and before
 * de-privilege.
 */
int __init pkvm_iommu_init_driver(void)
{
	struct pkvm_iommu_driver *driver;
	int ret = 0;

	guard(mutex)(&pkvm_iommu_reg_lock);

	if (list_empty(&pkvm_iommu_drivers)) {
		/* Not an error, so that pVMs can run during bring-up. */
		kvm_err("pKVM enabled without an IOMMU driver, do not run confidential workloads in virtual machines\n");
		return 0;
	}

	list_for_each_entry(driver, &pkvm_iommu_drivers, node) {
		if (driver->init_driver) {
			ret = driver->init_driver();
			if (ret)
				break;
		}
	}

	if (ret)
		kvm_err("Failed to init iommu driver: %d\n", ret);
	return ret;
}

static int __init early_iommu_pgt_mem(char *arg)
{
	unsigned long long requested_size;

	if (!arg)
		return -EINVAL;

	requested_size = memparse(arg, NULL);

	/* hyp_pool_init() computes nr_pages << PAGE_SHIFT in an unsigned int. */
	if (requested_size > (UINT_MAX & PAGE_MASK)) {
		kvm_err("kvm-arm.iommu_pgt_mem is too large\n");
		return -EINVAL;
	}

	kvm_nvhe_sym(hyp_iommu_pages) = DIV_ROUND_UP(requested_size, PAGE_SIZE);
	return 0;
}
early_param("kvm-arm.iommu_pgt_mem", early_iommu_pgt_mem);

/*
 * The map and unmap hypercalls return a byte count in x1 and, when the count
 * is short, a hypervisor request in x2 and x3 (see pkvm_hyp_req_to_smccc()).
 * Resolve the request with @gfp. Returns 1 when a request was resolved and
 * the caller retries the remainder, 0 when there was none (a short count is
 * then final) or a negative error.
 */
static int pkvm_iommu_hvc_count(struct arm_smccc_res *res, gfp_t gfp)
{
	struct pkvm_hyp_req req;
	int ret;

	if (WARN_ON(res->a0 != SMCCC_RET_SUCCESS))
		return -EINVAL;

	if (!smccc_to_pkvm_hyp_req(&req, res))
		return 0;

	ret = pkvm_handle_hyp_req(&req, NULL, &gfp);
	return ret ?: 1;
}

/* Hypercall wrappers for the kernel IOMMU driver */
int pkvm_iommu_attach_dev(pkvm_handle_t iommu_id, pkvm_handle_t domain_id,
			  unsigned int endpoint, unsigned int pasid,
			  unsigned int ssid_bits, unsigned long flags)
{
	return pkvm_call_hyp_req(__pkvm_host_iommu_attach_dev, iommu_id, domain_id,
				 endpoint, pasid, ssid_bits, flags);
}
EXPORT_SYMBOL(pkvm_iommu_attach_dev);

int pkvm_iommu_detach_dev(pkvm_handle_t iommu_id, pkvm_handle_t domain_id,
			  unsigned int endpoint, unsigned int pasid)
{
	return kvm_call_hyp_nvhe(__pkvm_host_iommu_detach_dev, iommu_id, domain_id,
				 endpoint, pasid);
}
EXPORT_SYMBOL(pkvm_iommu_detach_dev);

int pkvm_iommu_alloc_domain(pkvm_handle_t drv_id, pkvm_handle_t iommu_id,
			    pkvm_handle_t domain_id, unsigned int type)
{
	return pkvm_call_hyp_req(__pkvm_host_iommu_alloc_domain, drv_id, iommu_id,
				 domain_id, type);
}
EXPORT_SYMBOL(pkvm_iommu_alloc_domain);

int pkvm_iommu_free_domain(pkvm_handle_t domain_id)
{
	return kvm_call_hyp_nvhe(__pkvm_host_iommu_free_domain, domain_id);
}
EXPORT_SYMBOL(pkvm_iommu_free_domain);

int pkvm_iommu_map_pages(pkvm_handle_t domain_id, unsigned long iova,
			 phys_addr_t paddr, size_t pgsize, size_t pgcount,
			 int prot, gfp_t gfp, size_t *total_mapped)
{
	struct arm_smccc_res res;
	size_t mapped;
	int ret;

	do {
		arm_smccc_1_1_hvc(KVM_HOST_SMCCC_FUNC(__pkvm_host_iommu_map_pages),
				  domain_id, iova, paddr, pgsize, pgcount, prot,
				  &res);
		ret = pkvm_iommu_hvc_count(&res, gfp);
		mapped = res.a1;
		if (WARN_ON(mapped % pgsize || mapped > pgcount * pgsize))
			return -EINVAL;

		iova += mapped;
		paddr += mapped;
		pgcount -= mapped / pgsize;
		*total_mapped += mapped;
	} while (pgcount && ret > 0);

	if (ret < 0)
		return ret;

	/* The hypervisor does not report why it refused the rest. */
	return pgcount ? -EINVAL : 0;
}
EXPORT_SYMBOL(pkvm_iommu_map_pages);

size_t pkvm_iommu_unmap_pages(pkvm_handle_t domain_id, unsigned long iova,
			      size_t pgsize, size_t pgcount)
{
	size_t unmapped, total_unmapped = 0;
	struct arm_smccc_res res;
	int ret;

	do {
		arm_smccc_1_1_hvc(KVM_HOST_SMCCC_FUNC(__pkvm_host_iommu_unmap_pages),
				  domain_id, iova, pgsize, pgcount, &res);
		ret = pkvm_iommu_hvc_count(&res, GFP_ATOMIC);
		unmapped = res.a1;
		if (WARN_ON(unmapped % pgsize || unmapped > pgcount * pgsize))
			break;

		iova += unmapped;
		pgcount -= unmapped / pgsize;
		total_unmapped += unmapped;
		/* A short count without a request is final unless it made progress */
	} while (pgcount && ret >= 0 && (unmapped || ret));

	return total_unmapped;
}
EXPORT_SYMBOL(pkvm_iommu_unmap_pages);

phys_addr_t pkvm_iommu_iova_to_phys(pkvm_handle_t domain_id, unsigned long iova)
{
	return kvm_call_hyp_nvhe(__pkvm_host_iommu_iova_to_phys, domain_id, iova);
}
EXPORT_SYMBOL(pkvm_iommu_iova_to_phys);

int pkvm_iommu_suspend(int device_id)
{
	return kvm_call_hyp_nvhe(__pkvm_host_hvc_pd, device_id, 0);
}
EXPORT_SYMBOL(pkvm_iommu_suspend);

int pkvm_iommu_resume(int device_id)
{
	return kvm_call_hyp_nvhe(__pkvm_host_hvc_pd, device_id, 1);
}
EXPORT_SYMBOL(pkvm_iommu_resume);

int pkvm_iommu_set_identity(pkvm_handle_t drv_id, pkvm_handle_t iommu, u32 dev,
			    bool on, unsigned long flags)
{
	return pkvm_call_hyp_req(__pkvm_host_iommu_set_identity, drv_id, iommu, dev, on,
				 flags);
}
EXPORT_SYMBOL(pkvm_iommu_set_identity);

int pkvm_iommu_share_hyp_sg(struct pkvm_iommu_sg *sg, unsigned int nents)
{
	size_t nr_pages = PAGE_ALIGN(sizeof(*sg) * nents) >> PAGE_SHIFT;
	phys_addr_t sg_pfn = virt_to_phys(sg) >> PAGE_SHIFT;
	int i;
	int ret = 0;

	for (i = 0 ; i < nr_pages ; ++i) {
		ret = kvm_call_hyp_nvhe(__pkvm_host_share_hyp, sg_pfn + i);
		if (ret)
			break;
	}

	if (ret) {
		while (i--)
			kvm_call_hyp_nvhe(__pkvm_host_unshare_hyp, sg_pfn + i);
	}
	return ret;
}
EXPORT_SYMBOL(pkvm_iommu_share_hyp_sg);

int pkvm_iommu_unshare_hyp_sg(struct pkvm_iommu_sg *sg, unsigned int nents)
{
	size_t nr_pages = PAGE_ALIGN(sizeof(*sg) * nents) >> PAGE_SHIFT;
	phys_addr_t sg_pfn = virt_to_phys(sg) >> PAGE_SHIFT;
	int i;
	int ret;

	for (i = 0 ; i < nr_pages ; ++i) {
		ret = kvm_call_hyp_nvhe(__pkvm_host_unshare_hyp, sg_pfn + i);
		if (ret)
			return ret;
	}

	return 0;
}
EXPORT_SYMBOL(pkvm_iommu_unshare_hyp_sg);

size_t pkvm_iommu_map_sg(pkvm_handle_t domain_id, struct pkvm_iommu_sg *sg,
			 unsigned long iova, unsigned int nent,
			 unsigned int prot, gfp_t gfp)
{
	size_t mapped, total_mapped = 0;
	struct arm_smccc_res res;
	int ret;

	do {
		arm_smccc_1_1_hvc(KVM_HOST_SMCCC_FUNC(__pkvm_host_iommu_map_sg),
				  domain_id, iova, sg, nent, prot, &res);
		ret = pkvm_iommu_hvc_count(&res, gfp);
		mapped = res.a1;
		iova += mapped;
		total_mapped += mapped;
		/* Skip mapped */
		while (mapped) {
			if (mapped < (sg->pgsize * sg->pgcount)) {
				sg->phys += mapped;
				sg->pgcount -= mapped / sg->pgsize;
				mapped = 0;
			} else {
				mapped -= sg->pgsize * sg->pgcount;
				sg++;
				nent--;
			}
		}
	} while (nent && ret > 0);

	return total_mapped;
}
EXPORT_SYMBOL(pkvm_iommu_map_sg);

int pkvm_get_iommu_id_by_of(struct device_node *np, pkvm_handle_t *out_id)
{
	int ret = -ENODEV;
	struct pkvm_iommu_driver *driver;

	/* Find a driver that handles this device */
	mutex_lock(&pkvm_iommu_reg_lock);
	list_for_each_entry(driver, &pkvm_iommu_drivers, node) {
		if (driver->get_iommu_id_by_of) {
			ret = driver->get_iommu_id_by_of(np, out_id);
			if (ret == 0)
				break;
		}
	}

	mutex_unlock(&pkvm_iommu_reg_lock);
	return ret;
}

int pkvm_get_iommu_endpoint(struct of_phandle_args *iommu_spec, u64 *out_endpoint)
{
	int ret = -ENODEV;
	struct pkvm_iommu_driver *driver;

	/* Find a driver that handles this device */
	mutex_lock(&pkvm_iommu_reg_lock);
	list_for_each_entry(driver, &pkvm_iommu_drivers, node) {
		if (driver->get_iommu_endpoint) {
			ret = driver->get_iommu_endpoint(iommu_spec, out_endpoint);
			if (ret == 0)
				break;
		}
	}

	mutex_unlock(&pkvm_iommu_reg_lock);
	return ret;
}

int pkvm_iommu_device_num_ids(struct device *dev)
{
	int ret = 0;
	struct pkvm_iommu_driver *driver;

	mutex_lock(&pkvm_iommu_reg_lock);
	list_for_each_entry(driver, &pkvm_iommu_drivers, node) {
		if (driver->get_device_iommu_num_ids) {
			ret = driver->get_device_iommu_num_ids(dev);
			if (ret)
				break;
		}
	}

	mutex_unlock(&pkvm_iommu_reg_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(pkvm_iommu_device_num_ids);

int pkvm_iommu_device_id(struct device *dev, u32 idx,
			 pkvm_handle_t *out_iommu, u32 *out_sid)
{
	int ret = -ENODEV;
	struct pkvm_iommu_driver *driver;

	mutex_lock(&pkvm_iommu_reg_lock);
	list_for_each_entry(driver, &pkvm_iommu_drivers, node) {
		if (driver->get_device_iommu_id) {
			ret = driver->get_device_iommu_id(dev, idx, out_iommu, out_sid);
			if (ret == 0)
				break;
		}
	}

	mutex_unlock(&pkvm_iommu_reg_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(pkvm_iommu_device_id);

int pkvm_iommu_guest_alloc_mc(struct kvm_hyp_memcache *mc, u32 pgsize, u32 nr_pages)
{
	return topup_hyp_memcache(mc, nr_pages, get_order(pgsize));
}

void pkvm_iommu_guest_free_mc(struct kvm_hyp_memcache *mc)
{
	free_hyp_memcache(mc);
}
