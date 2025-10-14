// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Google LLC
 * Author: Mostafa Saleh <smostafa@google.com>
 */
#include <asm/kvm_mmu.h>
#include <asm/kvm_pkvm.h>

#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include "arm-smmu-v3.h"
#include "pkvm/arm-smmu-v3-hyp.h"

/* Hypervisor address of a symbol of the EL2 driver. */
#ifdef MODULE
int kvm_nvhe_sym(smmu_init_hyp_module)(const struct pkvm_module_ops *ops);

#define ksym_ref_addr_nvhe(x) \
	((typeof(kvm_nvhe_sym(x)) *)pkvm_el2_mod_va(&kvm_nvhe_sym(x)))
#else
#define ksym_ref_addr_nvhe(x) \
	((typeof(kvm_nvhe_sym(x)) *)kern_hyp_va(kvm_ksym_ref(&kvm_nvhe_sym(x))))
#endif

static pkvm_handle_t hyp_drv_id;

static size_t smmu_hyp_pgt_pages(void)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "arm,smmu-v3");

	if (!np)
		return 0;
	of_node_put(np);

	/*
	 * For modules, we can't use host_s2_pgtable_pages(), so we return 1 page,
	 * and rely on the vendor passing the right commandline arg.
	 */
	if (IS_MODULE(CONFIG_ARM_SMMU_V3_PKVM_PV))
		return 1;

	return host_s2_pgtable_pages();
}

static int kvm_arm_smmu_probe(struct platform_device *pdev)
{
	return -ENOSYS;
}

static void kvm_arm_smmu_remove(struct platform_device *pdev)
{
}

static const struct of_device_id arm_smmu_of_match[] = {
	{ .compatible = "arm,smmu-v3", },
	{ },
};

static struct platform_driver kvm_arm_smmu_driver = {
	.driver = {
		.name = "kvm-arm-smmu-v3",
		.of_match_table = arm_smmu_of_match,
		.suppress_bind_attrs	= true,
	},
	.remove = kvm_arm_smmu_remove,
};

static int kvm_arm_smmu_v3_init_drv(void)
{
	int ret;

	ret = platform_driver_probe(&kvm_arm_smmu_driver, kvm_arm_smmu_probe);
	if (ret)
		return ret;

#ifdef MODULE
	ret = pkvm_load_el2_module(kvm_nvhe_sym(smmu_init_hyp_module));
	if (ret) {
		pr_err("Failed to load SMMUv3 IOMMU EL2 module: %d\n", ret);
		return ret;
	}
#endif

	return pkvm_iommu_register_hyp_ops(ksym_ref_addr_nvhe(smmu_pv_ops), &hyp_drv_id);
}

static struct pkvm_iommu_driver kvm_smmu_v3_ops = {
	.init_driver = kvm_arm_smmu_v3_init_drv,
};

static int kvm_arm_smmu_v3_register(void)
{
	size_t nr_pages = smmu_hyp_pgt_pages();

	if (!is_protected_kvm_enabled() || !nr_pages)
		return 0;

	return pkvm_iommu_register_driver(&kvm_smmu_v3_ops, nr_pages);
}

/*
 * Register must run before de-privilege, before pkvm_iommu_init_driver().
 * A module must be loaded through the pKVM early loading, which loads it
 * before this point. Built-in drivers use core_initcall.
 */
#ifdef MODULE
module_init(kvm_arm_smmu_v3_register);
#else
core_initcall(kvm_arm_smmu_v3_register);
#endif
MODULE_DESCRIPTION("pKVM SMMUv3 para-virtual IOMMU driver");
MODULE_LICENSE("GPL");
