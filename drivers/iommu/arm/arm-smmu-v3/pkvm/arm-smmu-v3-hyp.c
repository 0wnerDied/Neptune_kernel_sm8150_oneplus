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

#define cmdq_size(cmdq)	((1UL << ((cmdq)->llq.max_n_shift)) * CMDQ_ENT_DWORDS * 8)

static u32 timer_freq;

static inline u64 hyp_clock_ns(void)
{
	return mul_u64_u32_div(__arch_counter_get_cntvct(), NSEC_PER_SEC, timer_freq);
}

#define ARM_SMMU_EL2_POLL_TIMEOUT_US	1000
/*
 * Wait until @__cond is true. With @__use_wfe, sleep in WFE between polls:
 * interrupts are masked at EL2, so only the SMMU's SEV or the timer event
 * stream wakes the CPU, and the timeout is only checked once awake.
 * Return 0 on success, or -ETIMEDOUT.
 */
#define smmu_wait(__use_wfe, __cond)					\
({									\
	int __ret = 0;							\
	u64 __start = hyp_clock_ns();					\
	u64 __timeout = ARM_SMMU_EL2_POLL_TIMEOUT_US * NSEC_PER_USEC;	\
									\
	while (!(__cond)) {						\
		if (__use_wfe) {					\
			wfe();						\
		} else {						\
			cpu_relax();					\
		}							\
		if ((hyp_clock_ns() - __start) >= __timeout) {		\
			if (__cond)					\
				break;					\
			__ret = -ETIMEDOUT;				\
			break;						\
		}							\
	}								\
	__ret;								\
})

static bool is_cmdq_enabled(struct hyp_arm_smmu_v3_device *smmu)
{
	return FIELD_GET(CR0_CMDQEN, smmu->cr0);
}

/*
 * Host structures the hypervisor reads (CMDQ, STE) are shared and pinned:
 * - Prevent the host from donating this memory.
 * - Map them in the hypervisor s1 page tables.
 */
static int smmu_share_pages(phys_addr_t addr, size_t size)
{
	size_t nr_pages = PAGE_ALIGN(size + (addr & ~PAGE_MASK)) >> PAGE_SHIFT;
	phys_addr_t base = addr & PAGE_MASK;
	int ret;

	if (__pkvm_host_share_hyp(base >> PAGE_SHIFT, nr_pages))
		return -EPERM;

	ret = hyp_pin_shared_mem(hyp_phys_to_virt(base),
				 hyp_phys_to_virt(base + nr_pages * PAGE_SIZE));
	if (ret)
		__pkvm_host_unshare_hyp(base >> PAGE_SHIFT, nr_pages);

	return ret;
}

static int smmu_unshare_pages(phys_addr_t addr, size_t size)
{
	size_t nr_pages = PAGE_ALIGN(size + (addr & ~PAGE_MASK)) >> PAGE_SHIFT;
	phys_addr_t base = addr & PAGE_MASK;

	hyp_unpin_shared_mem(hyp_phys_to_virt(base),
			     hyp_phys_to_virt(base + nr_pages * PAGE_SIZE));

	return __pkvm_host_unshare_hyp(base >> PAGE_SHIFT, nr_pages);
}

__maybe_unused
static bool smmu_cmdq_has_space(struct arm_smmu_queue *cmdq, u32 n)
{
	struct arm_smmu_ll_queue *llq = &cmdq->llq;

	WRITE_ONCE(llq->cons, readl_relaxed(cmdq->cons_reg));
	return queue_has_space(llq, n);
}

static bool smmu_cmdq_full(struct arm_smmu_queue *cmdq)
{
	struct arm_smmu_ll_queue *llq = &cmdq->llq;

	WRITE_ONCE(llq->cons, readl_relaxed(cmdq->cons_reg));
	return queue_full(llq);
}

static bool smmu_cmdq_empty(struct arm_smmu_queue *cmdq)
{
	struct arm_smmu_ll_queue *llq = &cmdq->llq;

	WRITE_ONCE(llq->cons, readl_relaxed(cmdq->cons_reg));
	return queue_empty(llq);
}

static void smmu_add_cmd_raw(struct hyp_arm_smmu_v3_device *smmu,
			     u64 *cmd)
{
	struct arm_smmu_queue *q = &smmu->cmdq;
	struct arm_smmu_ll_queue *llq = &q->llq;

	queue_write(Q_ENT(q, llq->prod), cmd, CMDQ_ENT_DWORDS);
	llq->prod = queue_inc_prod_n(llq, 1);
}

static int smmu_add_cmd(struct hyp_arm_smmu_v3_device *smmu,
			struct arm_smmu_cmd *cmd)
{
	int ret;

	hyp_assert_lock_held(&smmu->hw_lock);
	ret = smmu_wait(smmu->features & ARM_SMMU_FEAT_SEV,
			!smmu_cmdq_full(&smmu->cmdq));
	if (ret)
		return ret;

	smmu_add_cmd_raw(smmu, cmd->data);
	writel(smmu->cmdq.llq.prod, smmu->cmdq.prod_reg);
	return 0;
}

static int smmu_sync_cmd(struct hyp_arm_smmu_v3_device *smmu)
{
	int ret;
	struct arm_smmu_cmd cmd;

	hyp_assert_lock_held(&smmu->hw_lock);
	cmd = arm_smmu_make_cmd_sync(CMDQ_SYNC_0_CS_SEV, 0);
	ret = smmu_add_cmd(smmu, &cmd);
	if (ret)
		return ret;

	return smmu_wait(false, smmu_cmdq_empty(&smmu->cmdq));
}

__maybe_unused
static int smmu_send_cmd(struct hyp_arm_smmu_v3_device *smmu,
			 struct arm_smmu_cmd *cmd)
{
	int ret;

	hyp_assert_lock_held(&smmu->hw_lock);
	ret = smmu_add_cmd(smmu, cmd);
	if (ret)
		return ret;

	return smmu_sync_cmd(smmu);
}

/* Put the device in a state that can be probed by the host driver. */
static void smmu_deinit_device(struct hyp_arm_smmu_v3_device *smmu)
{
	WARN_ON(__pkvm_hyp_donate_host_mmio(hyp_phys_to_pfn(smmu->mmio_addr),
					    smmu->mmio_size >> PAGE_SHIFT,
					    (unsigned long)smmu->base));
	if (smmu->cmdq.base)
		WARN_ON(__pkvm_hyp_donate_host(smmu->cmdq.base_dma >> PAGE_SHIFT,
					       PAGE_ALIGN(cmdq_size(&smmu->cmdq)) >> PAGE_SHIFT));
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
	smmu->cmdq_max_shift = FIELD_GET(IDR1_CMDQS, reg);

	arm_smmu_device_idr3_probe(smmu);
	arm_smmu_device_idr5_probe(smmu);
	arm_smmu_device_iidr_probe(smmu);

	if (!(smmu->features & ARM_SMMU_FEAT_NESTING))
		return -ENXIO;

	return 0;
}

/*
 * The kernel part of the driver allocates and zeroes the shadow cmdq. Take
 * ownership of it and program it into the hardware.
 */
static int smmu_init_cmdq(struct hyp_arm_smmu_v3_device *smmu)
{
	size_t cmdq_nr_pages;
	int ret;

	smmu->cmdq.llq.max_n_shift = min(smmu->cmdq.llq.max_n_shift, smmu->cmdq_max_shift);
	cmdq_nr_pages = PAGE_ALIGN(cmdq_size(&smmu->cmdq)) >> PAGE_SHIFT;
	ret = __pkvm_host_donate_hyp(smmu->cmdq.base_dma >> PAGE_SHIFT, cmdq_nr_pages);
	if (ret)
		return ret;

	smmu->cmdq.base = hyp_phys_to_virt(smmu->cmdq.base_dma);
	smmu->cmdq.prod_reg = smmu->base + ARM_SMMU_CMDQ_PROD;
	smmu->cmdq.cons_reg = smmu->base + ARM_SMMU_CMDQ_CONS;
	smmu->cmdq.q_base = smmu->cmdq.base_dma |
			    FIELD_PREP(Q_BASE_LOG2SIZE, smmu->cmdq.llq.max_n_shift);
	smmu->cmdq.ent_dwords = CMDQ_ENT_DWORDS;
	writel_relaxed(0, smmu->cmdq.prod_reg);
	writel_relaxed(0, smmu->cmdq.cons_reg);
	writeq_relaxed(smmu->cmdq.q_base, smmu->base + ARM_SMMU_CMDQ_BASE);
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
		goto out_deinit;

	ret = smmu_init_cmdq(smmu);
	if (ret)
		goto out_deinit;

	return 0;

out_deinit:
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

	timer_freq = read_sysreg(cntfrq_el0);
	if (!timer_freq || timer_freq > NSEC_PER_SEC)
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

static void smmu_emulate_cmdq_enable(struct hyp_arm_smmu_v3_device *smmu)
{
	u32 shift = smmu->cmdq_host.q_base & Q_BASE_LOG2SIZE;

	smmu->cmdq_host.llq.max_n_shift = min(shift, smmu->cmdq_max_shift);
	smmu->cmdq_host.base_dma = smmu->cmdq_host.q_base & Q_BASE_ADDR_MASK;
	smmu->cmdq_host.base_dma &= ~(cmdq_size(&smmu->cmdq_host) - 1);
	WARN_ON(smmu_share_pages(smmu->cmdq_host.base_dma,
				 cmdq_size(&smmu->cmdq_host)));
}

static void smmu_emulate_cmdq_disable(struct hyp_arm_smmu_v3_device *smmu)
{
	WARN_ON(smmu_unshare_pages(smmu->cmdq_host.base_dma,
				   cmdq_size(&smmu->cmdq_host)));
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
		if (is_write) {
			/* Not allowed by the architecture */
			if (is_cmdq_enabled(smmu))
				break;
			smmu->cmdq_host.q_base = val;
		}
		mask = read_write;
		break;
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
			bool last_cmdq_en = is_cmdq_enabled(smmu);

			/* Enforce ATS checks. */
			if (smmu->features & ARM_SMMU_FEAT_ATS)
				val |= CR0_ATSCHK;
			smmu->cr0 = val;
			if (!last_cmdq_en && is_cmdq_enabled(smmu))
				smmu_emulate_cmdq_enable(smmu);
			else if (last_cmdq_en && !is_cmdq_enabled(smmu))
				smmu_emulate_cmdq_disable(smmu);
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
