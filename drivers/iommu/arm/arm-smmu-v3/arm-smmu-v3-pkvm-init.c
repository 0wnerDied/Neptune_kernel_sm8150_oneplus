// SPDX-License-Identifier: GPL-2.0
/*
 * pKVM host driver for the Arm SMMUv3
 *
 * Copyright (C) 2022 Linaro Ltd.
 * Copyright (C) 2025 Google LLC
 */
#include <asm/kvm_mmu.h>
#include <asm/kvm_pkvm.h>
#include <asm/kvm_pkvm_module.h>

#include <linux/auxiliary_bus.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include "arm-smmu-v3.h"
#include "pkvm/arm-smmu-v3-hyp.h"

#define SMMU_KVM_CMDQ_ORDER		get_order(MAX(SZ_64K, PAGE_SIZE))
/*
 * Use the max value of L1 the kernel uses, that also covers the worst case
 * for linear tables as it is mandatory according to the spec to support 2
 * lvl tables if SIDSIZE >= 7
 */
#define SMMU_KVM_STRTAB_ORDER		(get_order(STRTAB_MAX_L1_ENTRIES * \
					 sizeof(struct arm_smmu_strtab_l1)))

static size_t kvm_arm_smmu_count;
static struct hyp_arm_smmu_v3_nested_device *kvm_arm_smmu_array;
static size_t kvm_arm_smmu_cur;

/* Hypervisor address of a symbol of the EL2 driver. */
#ifdef MODULE
int kvm_nvhe_sym(smmu_init_hyp_module)(const struct pkvm_module_ops *ops);

#define ksym_ref_addr_nvhe(x) \
	((typeof(kvm_nvhe_sym(x)) *)pkvm_el2_mod_va(&kvm_nvhe_sym(x)))
#else
#define ksym_ref_addr_nvhe(x) \
	((typeof(kvm_nvhe_sym(x)) *)kern_hyp_va(kvm_ksym_ref(&kvm_nvhe_sym(x))))
#endif

static void __init kvm_arm_smmu_array_free(void)
{
	int order;
	int i;

	for (i = 0 ; i < kvm_arm_smmu_cur ; ++i) {
		struct hyp_arm_smmu_v3_nested_device *smmu = &kvm_arm_smmu_array[i];

		if (smmu->common.cmdq.base_dma)
			free_pages((unsigned long)phys_to_virt(smmu->common.cmdq.base_dma),
				   SMMU_KVM_CMDQ_ORDER);
		if (smmu->strtab_dma)
			free_pages((unsigned long)phys_to_virt(smmu->strtab_dma),
				   SMMU_KVM_STRTAB_ORDER);
	}

	order = get_order(kvm_arm_smmu_count * sizeof(*kvm_arm_smmu_array));
	free_pages((unsigned long)kvm_arm_smmu_array, order);
}

static int __init kvm_arm_smmu_array_alloc(void)
{
	int smmu_order;
	struct device_node *np;

	for_each_compatible_node(np, NULL, "arm,smmu-v3")
		kvm_arm_smmu_count++;

	if (!kvm_arm_smmu_count)
		return -ENODEV;
	smmu_order = get_order(kvm_arm_smmu_count * sizeof(*kvm_arm_smmu_array));
	kvm_arm_smmu_array = (void *)__get_free_pages(GFP_KERNEL | __GFP_ZERO, smmu_order);
	if (!kvm_arm_smmu_array)
		return -ENOMEM;
	return 0;
}

static unsigned int __init smmu_hyp_pgt_pages(void)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "arm,smmu-v3");

	if (!np)
		return 0;
	of_node_put(np);

	/*
	 * Minimum for mirroring the host stage-2 at page granularity. The pool
	 * itself is sized by kvm-arm.iommu_pgt_mem, which must also cover the
	 * stream tables.
	 * A module cannot use host_s2_pgtable_pages(), so it only checks that
	 * a pool exists and relies on kvm-arm.iommu_pgt_mem being sized by the
	 * platform.
	 */
	if (IS_MODULE(CONFIG_ARM_SMMU_V3_PKVM))
		return 1;

	return host_s2_pgtable_pages();
}

static struct platform_driver smmuv3_nesting_driver;
static int __init smmuv3_nesting_probe(struct platform_device *pdev)
{
	struct hyp_arm_smmu_v3_nested_device *smmu;
	struct device *dev = &pdev->dev;
	void *cmdq_base, *strtab;
	struct resource *res;

	/* Only device tree, ACPI not supported. */
	if (!dev->of_node)
		return -EINVAL;

	if (WARN_ON(kvm_arm_smmu_cur >= kvm_arm_smmu_count))
		return -ENOSPC;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;

	if (of_property_read_bool(dev->of_node, "cavium,cn9900-broken-page1-regspace")) {
		dev_err(dev, "cavium,cn9900-broken-page1-regspace is not supported\n");
		return -EINVAL;
	}

	if (resource_size(res) < SZ_128K ||
	    !PAGE_ALIGNED(res->start | resource_size(res))) {
		dev_err(dev, "unsupported MMIO region %pr\n", res);
		return -EINVAL;
	}

	smmu = &kvm_arm_smmu_array[kvm_arm_smmu_cur];
	smmu->common.mmio_addr = res->start;
	smmu->common.mmio_size = resource_size(res);

	/*
	 * Allocate the shadow command queue, it doesn't have to be the same
	 * size as the host.
	 * Only populate base_dma and llq.max_n_shift, the hypervisor will init
	 * the rest.
	 */
	cmdq_base = (void *)__get_free_pages(GFP_KERNEL | __GFP_ZERO, SMMU_KVM_CMDQ_ORDER);
	if (!cmdq_base)
		return -ENOMEM;

	smmu->common.cmdq.base_dma = virt_to_phys(cmdq_base);
	smmu->common.cmdq.llq.max_n_shift = SMMU_KVM_CMDQ_ORDER + PAGE_SHIFT - CMDQ_ENT_SZ_SHIFT;

	strtab = (void *)__get_free_pages(GFP_KERNEL | __GFP_ZERO, SMMU_KVM_STRTAB_ORDER);
	if (!strtab) {
		free_pages((unsigned long)cmdq_base, SMMU_KVM_CMDQ_ORDER);
		return -ENOMEM;
	}

	smmu->strtab_dma = virt_to_phys(strtab);
	smmu->strtab_size = PAGE_SIZE << SMMU_KVM_STRTAB_ORDER;

	if (of_dma_is_coherent(dev->of_node))
		smmu->common.features |= ARM_SMMU_FEAT_COHERENCY;

	kvm_arm_smmu_cur++;
	return 0;
}

static int kvm_arm_smmu_v3_post_init(void);

static int kvm_arm_smmu_v3_init(void)
{
	pkvm_handle_t hyp_drv_id;
	int ret;

#ifdef MODULE
	ret = pkvm_load_el2_module(kvm_nvhe_sym(smmu_init_hyp_module));
	if (ret) {
		pr_err("Failed to load SMMUv3 IOMMU EL2 module: %d\n", ret);
		return ret;
	}
#endif

	ret = pkvm_iommu_register_hyp_ops(ksym_ref_addr_nvhe(smmu_ops), &hyp_drv_id);
	if (ret)
		return ret;

	/* For built-in, this runs from late_initcall() as the stage-2 must be enabled. */
	if (IS_MODULE(CONFIG_ARM_SMMU_V3_PKVM))
		return kvm_arm_smmu_v3_post_init();

	return 0;
}

static struct pkvm_iommu_driver kvm_smmu_v3_ops = {
	.init_driver = kvm_arm_smmu_v3_init,
};

static int __init kvm_arm_smmu_v3_register(void)
{
	size_t nr_pages = smmu_hyp_pgt_pages();
	int ret;

	if (!is_protected_kvm_enabled() || !nr_pages)
		return 0;

	ret = kvm_arm_smmu_array_alloc();
	if (ret)
		goto out_err;

	ret = platform_driver_probe(&smmuv3_nesting_driver, smmuv3_nesting_probe);
	if (ret)
		goto out_free;

	ret = pkvm_iommu_register_driver(&kvm_smmu_v3_ops, nr_pages);
	if (ret)
		goto out_unregister;

	/*
	 * These variables are stored in the nVHE image, and won't be accessible
	 * after KVM initialization. Ownership of kvm_arm_smmu_array will be
	 * transferred to the hypervisor as well.
	 */
	kvm_hyp_arm_smmu_v3_smmus = kvm_arm_smmu_array;
	kvm_hyp_arm_smmu_v3_count = kvm_arm_smmu_cur;
	return ret;

out_unregister:
	platform_driver_unregister(&smmuv3_nesting_driver);
out_free:
	kvm_arm_smmu_array_free();
out_err:
	kvm_arm_smmu_count = 0;
	kvm_arm_smmu_array = NULL;
	return ret;
}

/*
 * Not __init: as a module this runs from the init_driver() callback, after
 * module init.
 */
static int smmu_create_aux_device(struct device *dev, void *data)
{
	static int dev_id;
	struct auxiliary_device *auxdev;

	auxdev = __devm_auxiliary_device_create(dev, "protected_kvm",
						"smmu_v3_emu", NULL, dev_id++);
	if (!auxdev)
		return -ENODEV;
	return 0;
}

static int kvm_arm_smmu_v3_post_init(void)
{
	if (!kvm_arm_smmu_count)
		return 0;

	/*
	 * If KVM failed to initialise, the host stage-2 is never enabled and
	 * the SMMUs are driven natively through the same path.
	 */
	WARN_ON(driver_for_each_device(&smmuv3_nesting_driver.driver, NULL,
				       NULL, smmu_create_aux_device));

	return 0;
}

static const struct of_device_id smmuv3_nested_of_match[] = {
	{ .compatible = "arm,smmu-v3", },
	{ },
};

static struct platform_driver smmuv3_nesting_driver = {
	.driver = {
		.name = "smmuv3-nesting",
		.of_match_table = smmuv3_nested_of_match,
		.suppress_bind_attrs = true,
	},
};
subsys_initcall(kvm_arm_smmu_v3_register);
#ifndef MODULE
late_initcall(kvm_arm_smmu_v3_post_init);
#endif

MODULE_DESCRIPTION("pKVM SMMUv3 nested trap and emulate IOMMU driver");
MODULE_LICENSE("GPL");
