// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Google LLC
 * Author: Mostafa Saleh <smostafa@google.com>
 */

#include <linux/kvm_host.h>

#include <asm/kvm_mmu.h>
#include <asm/kvm_pkvm.h>

static DEFINE_MUTEX(pkvm_iommu_reg_lock);
/* Protected by pkvm_iommu_reg_lock until pkvm_iommu_init_driver(). */
static struct pkvm_iommu_driver *iommu_driver;

/**
 * pkvm_iommu_register_driver() - Register the kernel side of the IOMMU driver
 * @kern_ops: Kernel side of the driver, called from pkvm_iommu_init_driver().
 * @nr_pages: Number of pages the driver needs from the IOMMU pool, see
 *            kvm-arm.iommu_pgt_mem.
 *
 * Only one driver can be registered. Call before pKVM is finalised, from an
 * initcall or from a module loaded by pkvm_load_early_modules(). The
 * hypervisor ops are registered from init_driver() with
 * pkvm_iommu_register_hyp_ops().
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

	if (iommu_driver)
		return -EBUSY;

	if (!nr_pages)
		return -EINVAL;

	if (nr_pages > pkvm_iommu_pages()) {
		kvm_err("IOMMU pool needs kvm-arm.iommu_pgt_mem=%luK or more\n",
			nr_pages * PAGE_SIZE / SZ_1K);
		return -ENOMEM;
	}

	iommu_driver = kern_ops;
	return 0;
}
EXPORT_SYMBOL(pkvm_iommu_register_driver);

/**
 * pkvm_iommu_register_hyp_ops() - Register the hypervisor IOMMU driver
 * @hyp_ops: Hypervisor address of the ops.
 *
 * The hypervisor runs the driver init and mirrors the host stage-2. Only
 * available before de-privilege, call from init_driver().
 *
 * Return: 0 on success.
 */
int pkvm_iommu_register_hyp_ops(struct pkvm_iommu_ops *hyp_ops)
{
	if (!hyp_ops)
		return -ENODEV;

	return kvm_call_hyp_nvhe(__pkvm_iommu_register_ops, hyp_ops);
}
EXPORT_SYMBOL(pkvm_iommu_register_hyp_ops);

/*
 * Called from finalize_pkvm() after the early modules are loaded and before
 * de-privilege.
 */
int __init pkvm_iommu_init_driver(void)
{
	struct pkvm_iommu_driver *driver;

	guard(mutex)(&pkvm_iommu_reg_lock);

	driver = iommu_driver;
	if (!driver) {
		kvm_err("pKVM enabled without an IOMMU driver, do not run confidential workloads in virtual machines\n");
		return -ENODEV;
	}

	if (driver->init_driver)
		return driver->init_driver();

	return 0;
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
