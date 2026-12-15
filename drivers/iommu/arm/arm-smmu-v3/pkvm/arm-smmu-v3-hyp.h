/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __KVM_ARM_SMMU_V3_HYP_H
#define __KVM_ARM_SMMU_V3_HYP_H

#include <asm/kvm_asm.h>
#include <asm/kvm_host.h>

#ifdef __KVM_NVHE_HYPERVISOR__
#include <nvhe/spinlock.h>
#endif

#include <kvm/power_domain.h>

#include "../arm-smmu-v3.h"

/**
 * struct hyp_arm_smmu_v3_device - SMMUv3 instance owned by the hypervisor,
 *				   the part common to the hypervisor drivers
 * @mmio_addr:		Physical address of the SMMU registers
 * @mmio_size:		Size of the register region
 * @base:		Hypervisor virtual address of the registers
 * @features:		ARM_SMMU_FEAT_* bits
 * @options:		ARM_SMMU_OPT_* bits
 * @oas:		Output address size
 * @pgsize_bitmap:	Supported page sizes
 * @sid_bits:		Number of StreamID bits
 * @lock:		Lock to protect SMMU emulation
 *			Order smmu.lock => host_mmu.lock => smmu.hw_lock
 * @cmdq:		CMDQ as observed by HW
 * @strtab_cfg:		Stream table config as seen by HW
 *
 * @mmio_addr, @mmio_size and ARM_SMMU_FEAT_COHERENCY are filled by the host
 * before de-privilege, the rest by the hypervisor driver.
 */
struct hyp_arm_smmu_v3_device {
	phys_addr_t		mmio_addr;
	size_t			mmio_size;
	void __iomem		*base;
	u32			features;
	u32			options;
	unsigned long		oas;
	unsigned long		pgsize_bitmap;
	unsigned int		sid_bits;
	u32			lock;
	struct arm_smmu_queue	cmdq;
	struct arm_smmu_strtab_cfg strtab_cfg;
};

/**
 * struct hyp_arm_smmu_v3_nested_device - SMMUv3 instance of the nested driver
 * @common:		Part shared with the other hypervisor drivers
 * @hw_lock:		Lock to protect SMMU HW (e.g. CMDQ)
 * @cmdq_host:		Host view of the CMDQ, only q_base, base_dma and llq used
 * @cmdq_max_shift:	Max shift for the CMDQ probed from HW
 * @cr0:		Last value of CR0
 * @cmdq_active:	CMDQEN as acknowledged by the hardware, under hw_lock
 * @host_ste_cfg:	Host stream table config
 * @host_ste_base:	Host stream table base
 * @strtab_dma:		Physical address of the shadow stream table
 * @strtab_size:	Size of the shadow stream table
 * @evtq_base:		Host EVTQ_BASE value
 * @priq_base:		Host PRIQ_BASE value
 * @evtq_shared:	Whether the EVTQ was shared
 * @priq_shared:	Whether the PRIQ was shared
 */
struct hyp_arm_smmu_v3_nested_device {
	struct hyp_arm_smmu_v3_device common;
	u32			hw_lock;
	struct arm_smmu_queue	cmdq_host;
	u32			cmdq_max_shift;
	u32			cr0;
	bool			cmdq_active;
	dma_addr_t		strtab_dma;
	size_t			strtab_size;
	u64			host_ste_cfg;
	u64			host_ste_base;
	u64			evtq_base;
	u64			priq_base;
	bool			evtq_shared;
	bool			priq_shared;
};

#if IS_ENABLED(CONFIG_ARM_SMMU_V3_PKVM_PV)
/**
 * struct hyp_arm_smmu_v3_device_pv - SMMUv3 instance of the PV driver
 * @common:		Part shared with the other hypervisor drivers
 * @evtq:		Event queue, owned by the host and shared with the hypervisor
 * @asid_bits:		Number of ASID bits supported by the hardware
 * @vmid_bits:		Number of VMID bits supported by the hardware
 * @ssid_bits:		Number of SubstreamID bits supported by the hardware
 * @power_is_off:	The host turned the power domain off, the registers
 *			must not be touched
 * @power_domain:	Power domain of the SMMU, set by the host
 * @idmap_ref:		Number of endpoints in the identity mapping, its TLB
 *			invalidations are skipped at zero
 */
struct hyp_arm_smmu_v3_device_pv {
	struct hyp_arm_smmu_v3_device common;
	struct arm_smmu_queue	evtq;
	u32			asid_bits;
	u32			vmid_bits;
	u32			ssid_bits;
	bool			power_is_off;
	struct kvm_power_domain	power_domain;
	unsigned long		idmap_ref;
};
#endif

#ifdef __KVM_NVHE_HYPERVISOR__
/* @lock and @hw_lock are opaque u32 so the kernel sees the same struct layout. */
static_assert(sizeof(hyp_spinlock_t) == sizeof(u32));

static inline hyp_spinlock_t *kvm_smmu_get_lock(struct hyp_arm_smmu_v3_device *smmu)
{
	return (hyp_spinlock_t *)&smmu->lock;
}

static inline void kvm_smmu_lock_init(struct hyp_arm_smmu_v3_device *smmu)
{
	hyp_spin_lock_init(kvm_smmu_get_lock(smmu));
}

static inline void kvm_smmu_lock(struct hyp_arm_smmu_v3_device *smmu)
{
	hyp_spin_lock(kvm_smmu_get_lock(smmu));
}

static inline void kvm_smmu_unlock(struct hyp_arm_smmu_v3_device *smmu)
{
	hyp_spin_unlock(kvm_smmu_get_lock(smmu));
}

#if IS_ENABLED(CONFIG_ARM_SMMU_V3_PKVM)
static inline hyp_spinlock_t *kvm_smmu_get_hw_lock(struct hyp_arm_smmu_v3_nested_device *smmu)
{
	return (hyp_spinlock_t *)&smmu->hw_lock;
}

static inline void kvm_smmu_hw_lock_init(struct hyp_arm_smmu_v3_nested_device *smmu)
{
	hyp_spin_lock_init(kvm_smmu_get_hw_lock(smmu));
}

static inline void kvm_smmu_hw_lock(struct hyp_arm_smmu_v3_nested_device *smmu)
{
	hyp_spin_lock(kvm_smmu_get_hw_lock(smmu));
}

static inline void kvm_smmu_hw_unlock(struct hyp_arm_smmu_v3_nested_device *smmu)
{
	hyp_spin_unlock(kvm_smmu_get_hw_lock(smmu));
}
#endif /* CONFIG_ARM_SMMU_V3_PKVM */
#endif /* __KVM_NVHE_HYPERVISOR__ */

struct pkvm_iommu_ops;

#if IS_ENABLED(CONFIG_ARM_SMMU_V3_PKVM)
extern size_t kvm_nvhe_sym(kvm_hyp_arm_smmu_v3_count);
#define kvm_hyp_arm_smmu_v3_count kvm_nvhe_sym(kvm_hyp_arm_smmu_v3_count)

extern struct hyp_arm_smmu_v3_nested_device *kvm_nvhe_sym(kvm_hyp_arm_smmu_v3_smmus);
#define kvm_hyp_arm_smmu_v3_smmus kvm_nvhe_sym(kvm_hyp_arm_smmu_v3_smmus)

extern struct pkvm_iommu_ops kvm_nvhe_sym(smmu_ops);
#endif

#if IS_ENABLED(CONFIG_ARM_SMMU_V3_PKVM_PV)
extern size_t kvm_nvhe_sym(kvm_hyp_arm_smmu_v3_pv_count);
#define kvm_hyp_arm_smmu_v3_pv_count kvm_nvhe_sym(kvm_hyp_arm_smmu_v3_pv_count)

extern struct hyp_arm_smmu_v3_device_pv *kvm_nvhe_sym(kvm_hyp_arm_smmu_v3_pv_smmus);
#define kvm_hyp_arm_smmu_v3_pv_smmus kvm_nvhe_sym(kvm_hyp_arm_smmu_v3_pv_smmus)

extern struct pkvm_iommu_ops kvm_nvhe_sym(smmu_pv_ops);
#endif

enum kvm_arm_smmu_domain_type {
	KVM_ARM_SMMU_DOMAIN_S1 = KVM_IOMMU_DOMAIN_ANY_TYPE,
	KVM_ARM_SMMU_DOMAIN_S2,
	KVM_ARM_SMMU_DOMAIN_MAX,
};

#ifdef MODULE
struct pkvm_module_ops;
int smmu_init_hyp_module(const struct pkvm_module_ops *ops);
#endif

#endif /* __KVM_ARM_SMMU_V3_HYP_H */
