// SPDX-License-Identifier: GPL-2.0
/*
 * pKVM hyp driver for the Arm SMMUv3
 *
 * Copyright (C) 2022 Linaro Ltd.
 * Copyright (C) 2025 Google LLC
 */
#include <asm/kvm_hyp.h>

#include <nvhe/iommu.h>
#include <nvhe/mem_protect.h>
#include <nvhe/trap_handler.h>

#include "arm-smmu-v3-hyp.h"
#include "../arm-smmu-v3.h"
#include "../arm-smmu-v3-common-lib.h"

size_t __ro_after_init kvm_hyp_arm_smmu_v3_count;
struct hyp_arm_smmu_v3_device *kvm_hyp_arm_smmu_v3_smmus;

#define for_each_smmu(smmu) \
	for ((smmu) = kvm_hyp_arm_smmu_v3_smmus; \
	     (smmu) != &kvm_hyp_arm_smmu_v3_smmus[kvm_hyp_arm_smmu_v3_count]; \
	     (smmu)++)

/* Put the device in a state that can be probed by the host driver. */
static void smmu_deinit_device(struct hyp_arm_smmu_v3_device *smmu)
{
	WARN_ON(__pkvm_hyp_donate_host_mmio(hyp_phys_to_pfn(smmu->mmio_addr),
					    smmu->mmio_size >> PAGE_SHIFT,
					    (unsigned long)smmu->base));
	smmu->base = NULL;
}

/*
 * Mini-probe and validation for the hypervisor.
 */
static int smmu_probe(struct hyp_arm_smmu_v3_device *smmu)
{
	u32 reg;
	int ret;

	/* Not supported yet. */
	if (!(smmu->features & ARM_SMMU_FEAT_COHERENCY))
		return -ENXIO;

	ret = arm_smmu_device_idr0_probe(smmu, true, &reg);
	if (ret)
		return ret;

	/*
	 * Core code clears FEAT_ATS with !CONFIG_PCI_ATS, but the hypervisor
	 * must know if it is actually supported for CR0 emulation.
	 */
	if (reg & IDR0_ATS)
		smmu->features |= ARM_SMMU_FEAT_ATS;

	/* Firmware says coherent, the hardware must agree. */
	if (!(reg & IDR0_COHACC))
		return -ENXIO;

	ret = arm_smmu_device_idr1_probe(smmu, &reg);
	if (ret)
		return ret;

	arm_smmu_device_idr3_probe(smmu);
	arm_smmu_device_idr5_probe(smmu);
	arm_smmu_device_iidr_probe(smmu);

	if (!(smmu->features & ARM_SMMU_FEAT_NESTING))
		return -ENXIO;

	return 0;
}

static int smmu_init_device(struct hyp_arm_smmu_v3_device *smmu)
{
	unsigned long haddr;
	int ret;

	if (!PAGE_ALIGNED(smmu->mmio_addr | smmu->mmio_size))
		return -EINVAL;

	hyp_spin_lock_init(&smmu->lock);
	hyp_spin_lock_init(&smmu->hw_lock);

	ret = __pkvm_host_donate_hyp_mmio(hyp_phys_to_pfn(smmu->mmio_addr),
					  smmu->mmio_size >> PAGE_SHIFT, &haddr);
	if (ret)
		return ret;

	smmu->base = (void __iomem *)haddr;
	ret = smmu_probe(smmu);
	if (ret)
		smmu_deinit_device(smmu);

	return ret;
}

/* Called while the host is still trusted. */
static int smmu_init(void)
{
	size_t smmu_arr_size = PAGE_ALIGN(sizeof(*kvm_hyp_arm_smmu_v3_smmus) *
					  kvm_hyp_arm_smmu_v3_count);
	struct hyp_arm_smmu_v3_device *smmu;
	u64 pfn, nr_pages;
	int ret;

	if (!PAGE_ALIGNED(kvm_hyp_arm_smmu_v3_smmus))
		return -EINVAL;

	kvm_hyp_arm_smmu_v3_smmus = kern_hyp_va(kvm_hyp_arm_smmu_v3_smmus);
	pfn = hyp_virt_to_pfn(kvm_hyp_arm_smmu_v3_smmus);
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
	while (smmu != kvm_hyp_arm_smmu_v3_smmus)
		smmu_deinit_device(--smmu);
	WARN_ON(__pkvm_hyp_donate_host(pfn, nr_pages));
	return ret;
}

static bool smmu_dabt_device(struct hyp_arm_smmu_v3_device *smmu,
			     struct user_pt_regs *regs,
			     u64 esr, u32 off)
{
	bool is_write = esr & ESR_ELx_WNR;
	unsigned int len = BIT((esr & ESR_ELx_SAS) >> ESR_ELx_SAS_SHIFT);
	int rd = (esr & ESR_ELx_SRT_MASK) >> ESR_ELx_SRT_SHIFT;
	const u64 read_write = -1ULL;
	const u64 no_access = 0;
	u64 mask = no_access;
	const u64 read_only = is_write ? no_access : read_write;
	bool is_xzr = (rd == 31);
	u64 val = is_xzr ? 0 : regs->regs[rd];

	switch (off) {
	case ARM_SMMU_IDR0:
		if (len != sizeof(u32))
			break;
		/*
		 * Clear stage-2 support, hide MSI to avoid write back to cmdq,
		 * and hide ATS as it is not emulated or handled in TLB invalidation.
		 */
		mask = read_only & ~(IDR0_S2P | IDR0_VMID16 | IDR0_MSI | IDR0_HYP | IDR0_ATS);
		break;
	/* Passthrough the register access for bisectability, handled later */
	case ARM_SMMU_CMDQ_BASE:
	case ARM_SMMU_CMDQ_PROD:
	case ARM_SMMU_CMDQ_CONS:
	case ARM_SMMU_STRTAB_BASE:
	case ARM_SMMU_STRTAB_BASE_CFG:
	case ARM_SMMU_GBPA:
		mask = read_write;
		break;
	case ARM_SMMU_CR0:
		if (len != sizeof(u32))
			break;

		if (is_write) {
			/* Enforce ATS checks. */
			if (smmu->features & ARM_SMMU_FEAT_ATS)
				val |= CR0_ATSCHK;
			mask = read_write;
		} else {
			mask = read_write & ~CR0_ATSCHK;
		}
		break;
	case ARM_SMMU_CR0ACK:
		if (len != sizeof(u32))
			break;
		mask = read_only & ~CR0_ATSCHK;
		break;
	case ARM_SMMU_CR1:
		if (len != sizeof(u32))
			break;
		/* Don't mess with shareability/cacheability. */
		if (is_write &&
		    (val != (FIELD_PREP(CR1_TABLE_SH, ARM_SMMU_SH_ISH) |
			     FIELD_PREP(CR1_TABLE_OC, CR1_CACHE_WB) |
			     FIELD_PREP(CR1_TABLE_IC, CR1_CACHE_WB) |
			     FIELD_PREP(CR1_QUEUE_SH, ARM_SMMU_SH_ISH) |
			     FIELD_PREP(CR1_QUEUE_OC, CR1_CACHE_WB) |
			     FIELD_PREP(CR1_QUEUE_IC, CR1_CACHE_WB))))
			break;

		mask = read_write;
		break;
	/* Allowed 32 bit registers. */
	case ARM_SMMU_EVTQ_IRQ_CFG1:
	case ARM_SMMU_EVTQ_IRQ_CFG2:
	case ARM_SMMU_GERROR_IRQ_CFG1:
	case ARM_SMMU_GERROR_IRQ_CFG2:
	case ARM_SMMU_PRIQ_IRQ_CFG1:
	case ARM_SMMU_PRIQ_IRQ_CFG2:
		/* These are RES0 as MSI support is hidden. */
		val = 0;
		if (!is_write)
			goto out_update_regs;
		fallthrough;
	case ARM_SMMU_EVTQ_PROD + SZ_64K:
	case ARM_SMMU_EVTQ_CONS + SZ_64K:
	case ARM_SMMU_PRIQ_PROD + SZ_64K:
	case ARM_SMMU_PRIQ_CONS + SZ_64K:
	case ARM_SMMU_GERRORN:
	case ARM_SMMU_IRQ_CTRL:
	case ARM_SMMU_CR2:
		if (len != sizeof(u32))
			break;
		mask = read_write;
		break;
	/* Allowed 64 bit registers. */
	case ARM_SMMU_EVTQ_IRQ_CFG0:
	case ARM_SMMU_PRIQ_IRQ_CFG0:
	case ARM_SMMU_GERROR_IRQ_CFG0:
		/* These are RES0 as MSI support is hidden. */
		val = 0;
		if (!is_write)
			goto out_update_regs;
		fallthrough;
	case ARM_SMMU_EVTQ_BASE:
	case ARM_SMMU_PRIQ_BASE:
		if (len != sizeof(u64))
			break;
		mask = read_write;
		break;
	/* Allowed RO 32 bit registers. */
	case ARM_SMMU_IIDR:
	case ARM_SMMU_IDR5:
	case ARM_SMMU_IDR3:
	case ARM_SMMU_IDR1:
	case ARM_SMMU_IRQ_CTRLACK:
	case ARM_SMMU_GERROR:
		if (len != sizeof(u32))
			break;
		mask = read_only;
		break;
	}

	if (WARN_ON(!mask))
		goto out_ret;

	hyp_spin_lock(&smmu->hw_lock);
	if (is_write) {
		if (len == sizeof(u64))
			writeq_relaxed(val & mask, smmu->base + off);
		else
			writel_relaxed(val & mask, smmu->base + off);

		hyp_spin_unlock(&smmu->hw_lock);
		return true;
	}

	if (len == sizeof(u64))
		val = readq_relaxed(smmu->base + off) & mask;
	else
		val = readl_relaxed(smmu->base + off) & mask;
	hyp_spin_unlock(&smmu->hw_lock);
out_update_regs:
	/*
	 * Device might be read sensitive, so do it but ignore writing
	 * back for xzr.
	 */
	if (!is_xzr)
		regs->regs[rd] = val;

out_ret:
	return true;
}

static bool smmu_dabt_handler(struct user_pt_regs *regs, u64 esr, u64 addr)
{
	struct hyp_arm_smmu_v3_device *smmu;
	bool ret;

	for_each_smmu(smmu) {
		if (addr < smmu->mmio_addr || addr >= smmu->mmio_addr + smmu->mmio_size)
			continue;
		hyp_spin_lock(&smmu->lock);
		ret = smmu_dabt_device(smmu, regs, esr, addr - smmu->mmio_addr);
		hyp_spin_unlock(&smmu->lock);
		return ret;
	}
	return false;
}

static int smmu_host_stage2_idmap(phys_addr_t start, phys_addr_t end, int prot)
{
	return 0;
}

/* Shared with the kernel driver in EL1 */
struct pkvm_iommu_ops smmu_ops = {
	.init				= smmu_init,
	.host_stage2_idmap		= smmu_host_stage2_idmap,
	.dabt_handler			= smmu_dabt_handler,
};
