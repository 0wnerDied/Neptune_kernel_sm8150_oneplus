// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Google LLC
 * Author: Mostafa Saleh <smostafa@google.com>
 */
#include <asm/kvm_hyp.h>
#include <nvhe/iommu.h>
#include <nvhe/mem_protect.h>
#include <nvhe/trace/trace.h>

#include "../arm-smmu-v3-hyp.h"
#include "../arm-smmu-v3-lib-hyp.h"
#include "../arm-smmu-v3-module.h"

#ifdef MODULE
const struct pkvm_module_ops *mod_ops;

void *memset(void *dst, int c, size_t count)
{
	return CALL_FROM_OPS(memset, dst, c, count);
}

void *__memset(void *dst, int c, size_t count)
{
	return memset(dst, c, count);
}

void *memcpy(void *dst, const void *src, size_t count)
{
	return CALL_FROM_OPS(memcpy, dst, src, count);
}

#ifdef CONFIG_NVHE_EL2_TRACING
void trace___hyp_printk(u16 fmt_id, int nr_args, u64 *args)
{
	CALL_FROM_OPS(tracing_mod_hyp_printk, fmt_id, nr_args, args);
}
#endif
#endif /* MODULE */

size_t __ro_after_init kvm_hyp_arm_smmu_v3_pv_count;
struct hyp_arm_smmu_v3_device_pv *kvm_hyp_arm_smmu_v3_pv_smmus;

#define for_each_smmu(smmu) \
	for ((smmu) = kvm_hyp_arm_smmu_v3_pv_smmus; \
	     (smmu) != &kvm_hyp_arm_smmu_v3_pv_smmus[kvm_hyp_arm_smmu_v3_pv_count]; \
	     (smmu)++)

static int smmu_write_cr0(struct hyp_arm_smmu_v3_device *smmu, u32 val)
{
	writel_relaxed(val, smmu->base + ARM_SMMU_CR0);
	return smmu_wait(false, readl_relaxed(smmu->base + ARM_SMMU_CR0ACK) == val);
}

static int smmu_init_registers(struct hyp_arm_smmu_v3_device *smmu)
{
	u64 val, old;
	int ret;

	if (!(readl_relaxed(smmu->base + ARM_SMMU_GBPA) & GBPA_ABORT))
		return -EINVAL;

	/* Initialize all RW registers that will be read by the SMMU */
	ret = smmu_write_cr0(smmu, 0);
	if (ret)
		return ret;

	val = FIELD_PREP(CR1_TABLE_SH, ARM_SMMU_SH_ISH) |
	      FIELD_PREP(CR1_TABLE_OC, CR1_CACHE_WB) |
	      FIELD_PREP(CR1_TABLE_IC, CR1_CACHE_WB) |
	      FIELD_PREP(CR1_QUEUE_SH, ARM_SMMU_SH_ISH) |
	      FIELD_PREP(CR1_QUEUE_OC, CR1_CACHE_WB) |
	      FIELD_PREP(CR1_QUEUE_IC, CR1_CACHE_WB);
	writel_relaxed(val, smmu->base + ARM_SMMU_CR1);
	writel_relaxed(CR2_PTM | CR2_RECINVSID, smmu->base + ARM_SMMU_CR2);

	val = readl_relaxed(smmu->base + ARM_SMMU_GERROR);
	old = readl_relaxed(smmu->base + ARM_SMMU_GERRORN);
	/* Service Failure Mode is fatal */
	if ((val ^ old) & GERROR_SFM_ERR)
		return -EIO;
	/* Clear pending errors */
	writel_relaxed(val, smmu->base + ARM_SMMU_GERRORN);

	return 0;
}

static void smmu_deinit_device(struct hyp_arm_smmu_v3_device_pv *smmu)
{
	WARN_ON(__pkvm_hyp_donate_host_mmio(hyp_phys_to_pfn(smmu->common.mmio_addr),
					    smmu->common.mmio_size >> PAGE_SHIFT,
					    (unsigned long)smmu->common.base));
	smmu->common.base = NULL;
}

static int smmu_init_device(struct hyp_arm_smmu_v3_device_pv *smmu)
{
	unsigned long haddr;
	int ret;

	if (!PAGE_ALIGNED(smmu->common.mmio_addr | smmu->common.mmio_size))
		return -EINVAL;

	kvm_smmu_lock_init(&smmu->common);

	ret = __pkvm_host_donate_hyp_mmio(hyp_phys_to_pfn(smmu->common.mmio_addr),
					  smmu->common.mmio_size >> PAGE_SHIFT, &haddr);
	if (ret)
		return ret;

	smmu->common.base = (void __iomem *)haddr;
	ret = smmu_init_registers(&smmu->common);
	if (ret)
		goto out_deinit;

	return 0;

out_deinit:
	smmu_deinit_device(smmu);
	return ret;
}

static int smmu_init(void)
{
	size_t smmu_arr_size = PAGE_ALIGN(sizeof(*kvm_hyp_arm_smmu_v3_pv_smmus) *
					  kvm_hyp_arm_smmu_v3_pv_count);
	struct hyp_arm_smmu_v3_device_pv *smmu;
	u64 pfn, nr_pages;
	int ret;

	if (!PAGE_ALIGNED(kvm_hyp_arm_smmu_v3_pv_smmus))
		return -EINVAL;

	ret = smmu_init_clock();
	if (ret)
		return ret;

	kvm_hyp_arm_smmu_v3_pv_smmus = kern_hyp_va(kvm_hyp_arm_smmu_v3_pv_smmus);
	pfn = hyp_virt_to_pfn(kvm_hyp_arm_smmu_v3_pv_smmus);
	nr_pages = smmu_arr_size >> PAGE_SHIFT;

	ret = __pkvm_host_donate_hyp(pfn, nr_pages);
	if (ret)
		return ret;

	for_each_smmu(smmu) {
		ret = smmu_init_device(smmu);
		if (ret)
			goto out_reclaim_smmu;
	}
	return 0;

out_reclaim_smmu:
	while (smmu != kvm_hyp_arm_smmu_v3_pv_smmus)
		smmu_deinit_device(--smmu);
	WARN_ON(__pkvm_hyp_donate_host(pfn, nr_pages));
	return ret;
}

static int smmu_host_stage2_idmap(phys_addr_t start, phys_addr_t end, int prot)
{
	return 0;
}

#ifdef MODULE
int smmu_init_hyp_module(const struct pkvm_module_ops *ops)
{
	if (!ops)
		return -EINVAL;

	mod_ops = ops;
	return 0;
}
#endif

/* Shared with the kernel driver in EL1 */
struct pkvm_iommu_ops smmu_pv_ops = {
	.init				= smmu_init,
	.host_stage2_idmap		= smmu_host_stage2_idmap,
};
