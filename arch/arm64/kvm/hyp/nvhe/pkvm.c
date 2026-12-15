// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2021 Google LLC
 * Author: Fuad Tabba <tabba@google.com>
 */

#include <kvm/arm_hypercalls.h>
#include <kvm/arm_psci.h>
#include <kvm/device.h>

#include <linux/kvm_host.h>
#include <linux/mm.h>

#include <asm/kvm_emulate.h>
#include <asm/kvm_hypevents.h>
#include <asm/spectre.h>

#include <hyp/adjust_pc.h>

#include <nvhe/alloc.h>
#include <nvhe/arm-smccc.h>
#include <nvhe/ffa.h>
#include <nvhe/mem_protect.h>
#include <nvhe/memory.h>
#include <nvhe/modules.h>
#include <nvhe/mm.h>
#include <nvhe/pkvm.h>
#include <nvhe/pviommu.h>
#include <nvhe/pviommu-host.h>
#include <nvhe/trap_handler.h>

/* The host's Spectre mitigation state, for SMCCC_ARCH_FEATURES. */
enum mitigation_state spectre_v2_state;
enum mitigation_state spectre_v4_state;
enum mitigation_state spectre_bhb_state;

/* Used by icache_is_aliasing(). */
unsigned long __icache_flags;

/* Used by kvm_get_vttbr(). */
unsigned int kvm_arm_vmid_bits;

u32 kvm_ipa_limit;

unsigned int kvm_sve_max_vl;
unsigned int kvm_host_sve_max_vl;

/*
 * The currently loaded hyp vCPU for each physical CPU. Used in protected mode
 * for both protected and non-protected VMs.
 */
static DEFINE_PER_CPU(struct pkvm_hyp_vcpu *, loaded_hyp_vcpu);

/* Per VM table entry, the vcpu_idx of the last vCPU of that VM loaded on this CPU. */
static DEFINE_PER_CPU(unsigned int, last_vcpu_ran[KVM_MAX_PVMS]);

static LIST_HEAD(running_vms);

/*
 * The PKVM_HCR_EL2_HOST_{PVM,NPVM} bits of this value come from the host on
 * each entry, and a protected vCPU's TWI and TWE at vCPU load.
 */
static void pkvm_vcpu_reset_hcr(struct kvm_vcpu *vcpu)
{
	vcpu->arch.hcr_el2 = HCR_GUEST_FLAGS;

	if (has_hvhe())
		vcpu->arch.hcr_el2 |= HCR_E2H;

	if (cpus_have_final_cap(ARM64_HAS_RAS_EXTN)) {
		/* route synchronous external abort exceptions to EL2 */
		vcpu->arch.hcr_el2 |= HCR_TEA;
		/* trap error record accesses */
		vcpu->arch.hcr_el2 |= HCR_TERR;
	}

	if (cpus_have_final_cap(ARM64_HAS_STAGE2_FWB))
		vcpu->arch.hcr_el2 |= HCR_FWB;

	/*
	 * Without AArch32 EL1, leave RW set and let the entry fail with an
	 * illegal exception return: the *32_EL2 registers EL2 would otherwise
	 * switch are UNDEFINED there.
	 */
	if (vcpu_has_feature(vcpu, KVM_ARM_VCPU_EL1_32BIT) &&
	    cpus_have_final_cap(ARM64_HAS_32BIT_EL1))
		vcpu->arch.hcr_el2 &= ~HCR_EL2_RW;

	if (vcpu_has_ptrauth(vcpu))
		vcpu->arch.hcr_el2 |= (HCR_API | HCR_APK);
}

static void pvm_init_traps_hcr(struct kvm_vcpu *vcpu)
{
	struct kvm *kvm = vcpu->kvm;
	u64 val = vcpu->arch.hcr_el2;

	/* No support for AArch32. */
	val |= HCR_RW;

	/*
	 * Always trap:
	 * - Feature id registers: to control features exposed to guests
	 * - Implementation-defined features
	 */
	val |= HCR_TACR | HCR_TIDCP | HCR_TID3 | HCR_TID1;

	if (cpus_have_final_cap(ARM64_HAS_EVT) &&
	    !cpus_have_final_cap(ARM64_MISMATCHED_CACHE_TYPE) &&
	    kvm_read_vm_id_reg(kvm, SYS_CTR_EL0) == read_cpuid(CTR_EL0))
		val |= HCR_EL2_TID4;
	else
		val |= HCR_EL2_TID2;

	if (!kvm_has_feat(kvm, ID_AA64PFR0_EL1, RAS, IMP)) {
		val |= HCR_TERR | HCR_TEA;
		val &= ~(HCR_FIEN);
	}

	if (!kvm_has_feat(kvm, ID_AA64PFR0_EL1, AMU, IMP))
		val &= ~(HCR_AMVOFFEN);

	if (!kvm_has_mte(kvm)) {
		val |= HCR_TID5;
		val &= ~(HCR_DCT | HCR_ATA);
	}

	if (!kvm_has_feat(kvm, ID_AA64MMFR1_EL1, LO, IMP))
		val |= HCR_TLOR;

	vcpu->arch.hcr_el2 = val;
}

static void pvm_init_traps_mdcr(struct kvm_vcpu *vcpu)
{
	struct kvm *kvm = vcpu->kvm;
	u64 val = vcpu->arch.mdcr_el2;

	if (!kvm_has_feat(kvm, ID_AA64DFR0_EL1, PMUVer, IMP)) {
		val |= MDCR_EL2_TPM | MDCR_EL2_TPMCR;
		val &= ~(MDCR_EL2_HPME | MDCR_EL2_MTPME);
	}

	/*
	 * Keep TDA set even when the guest owns debug: it also traps the DCC
	 * and the claim tags, which the world switch doesn't switch.
	 */
	val |= MDCR_EL2_TDRA | MDCR_EL2_TDA;

	if (!kvm_has_feat(kvm, ID_AA64DFR0_EL1, DoubleLock, IMP))
		val |= MDCR_EL2_TDOSA;

	if (!kvm_has_feat(kvm, ID_AA64DFR0_EL1, PMSVer, IMP)) {
		val |= MDCR_EL2_TPMS;
		val &= ~MDCR_EL2_E2PB_MASK;
	}

	if (!kvm_has_feat(kvm, ID_AA64DFR0_EL1, TraceFilt, IMP))
		val |= MDCR_EL2_TTRF;

	if (!kvm_has_feat(kvm, ID_AA64DFR0_EL1, TraceBuffer, IMP))
		val &= ~MDCR_EL2_E2TB_MASK;

	/* Trap Debug Communications Channel registers */
	if (!kvm_has_feat(kvm, ID_AA64MMFR0_EL1, FGT, IMP))
		val |= MDCR_EL2_TDCC;

	vcpu->arch.mdcr_el2 = val;
}

/*
 * Check that cpu features that are neither trapped nor supported are not
 * enabled for protected VMs.
 */
static int pkvm_check_pvm_cpu_features(struct kvm_vcpu *vcpu)
{
	struct kvm *kvm = vcpu->kvm;

	/* No AArch32 support for protected guests. */
	if (kvm_has_feat(kvm, ID_AA64PFR0_EL1, EL0, AARCH32) ||
	    kvm_has_feat(kvm, ID_AA64PFR0_EL1, EL1, AARCH32))
		return -EINVAL;

	/*
	 * Linux guests assume support for floating-point and Advanced SIMD. Do
	 * not change the trapping behavior for these from the KVM default.
	 */
	if (!kvm_has_feat(kvm, ID_AA64PFR0_EL1, FP, IMP) ||
	    !kvm_has_feat(kvm, ID_AA64PFR0_EL1, AdvSIMD, IMP))
		return -EINVAL;

	/* No SME support in KVM right now. Check to catch if it changes. */
	if (kvm_has_feat(kvm, ID_AA64PFR1_EL1, SME, IMP))
		return -EINVAL;

	return 0;
}

/*
 * Initialize trap register values in protected mode.
 */
static int pkvm_vcpu_init_traps(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	struct kvm_vcpu *vcpu = &hyp_vcpu->vcpu;
	int ret;

	vcpu->arch.mdcr_el2 = 0;

	pkvm_vcpu_reset_hcr(vcpu);

	if ((!pkvm_hyp_vcpu_is_protected(hyp_vcpu))) {
		struct kvm_vcpu *host_vcpu = hyp_vcpu->host_vcpu;

		/* Trust the host for non-protected vcpu features. */
		vcpu->arch.hcrx_el2 = host_vcpu->arch.hcrx_el2;
		return 0;
	}

	ret = pkvm_check_pvm_cpu_features(vcpu);
	if (ret)
		return ret;

	pvm_init_traps_hcr(vcpu);
	pvm_init_traps_mdcr(vcpu);
	vcpu_set_hcrx(vcpu);
	kvm_init_fgu(vcpu->kvm);
	kvm_vcpu_load_fgt(vcpu);

	return 0;
}

/*
 * Start the VM table handle at the offset defined instead of at 0.
 * Mainly for sanity checking and debugging.
 */
#define HANDLE_OFFSET 0x1000

/*
 * Marks a reserved but not yet used entry in the VM table.
 */
#define RESERVED_ENTRY ((void *)0xa110ca7ed)

/*
 * Marks an invalid (deliberately leaked) entry in the VM table.
 * This type of entry can never be recovered.
 */
#define LEAKED_ENTRY ((void *)0xdeadbeef)


static unsigned int vm_handle_to_idx(pkvm_handle_t handle)
{
	return handle - HANDLE_OFFSET;
}

static pkvm_handle_t idx_to_vm_handle(unsigned int idx)
{
	return idx + HANDLE_OFFSET;
}

/* Rwlock for protecting state related to the VM table. */
DEFINE_HYP_RWLOCK(vm_table_lock);

/*
 * A table that tracks all VMs in protected mode.
 * Allocated during hyp initialization and setup.
 */
static struct pkvm_hyp_vm **vm_table;

void pkvm_hyp_vm_table_init(void *tbl)
{
	BUILD_BUG_ON((u64)HANDLE_OFFSET + KVM_MAX_PVMS > (pkvm_handle_t)-1);
	WARN_ON(vm_table);
	vm_table = tbl;
}

/*
 * Return the hyp vm structure corresponding to the handle.
 */
struct pkvm_hyp_vm *get_vm_by_handle(pkvm_handle_t handle)
{
	unsigned int idx = vm_handle_to_idx(handle);
	struct pkvm_hyp_vm *hyp_vm;

	if (unlikely(idx >= KVM_MAX_PVMS))
		return NULL;

	hyp_vm = vm_table[idx];

	/* These entries don't represent an initialized VM. */
	if (unlikely(hyp_vm == RESERVED_ENTRY || hyp_vm == LEAKED_ENTRY))
		return NULL;

	return vm_table[idx];
}

int __pkvm_reclaim_dying_guest_ffa_resources(pkvm_handle_t handle)
{
	struct pkvm_hyp_vm *hyp_vm = get_pkvm_hyp_vm(handle);
	int ret = -EINVAL;

	if (!hyp_vm)
		return ret;

	if (hyp_vm->kvm.arch.pkvm.is_dying)
		ret = kvm_dying_guest_reclaim_ffa_resources(hyp_vm);

	put_pkvm_hyp_vm(hyp_vm);
	return ret;
}

int __pkvm_notify_guest_vm_avail(pkvm_handle_t handle)
{
	struct pkvm_hyp_vm *hyp_vm;
	int ret = 0;

	hyp_read_lock(&vm_table_lock);
	hyp_vm = get_vm_by_handle(handle);
	if (!hyp_vm || !hyp_vm->kvm.arch.pkvm.ffa_support) {
		ret = -EBUSY;
		goto unlock;
	}

	ret = kvm_guest_notify_availability(vm_handle_to_ffa_handle(handle), &hyp_vm->ffa_buf,
					    hyp_vm->kvm.arch.pkvm.is_dying);
unlock:
	hyp_read_unlock(&vm_table_lock);
	return ret;
}

struct pkvm_hyp_vcpu *pkvm_load_hyp_vcpu(pkvm_handle_t handle,
					 unsigned int vcpu_idx)
{
	struct pkvm_hyp_vcpu *hyp_vcpu = NULL;
	struct pkvm_hyp_vm *hyp_vm;
	unsigned int *last_ran;

	/* Cannot load a new vcpu without putting the old one first. */
	if (__this_cpu_read(loaded_hyp_vcpu))
		return NULL;

	hyp_read_lock(&vm_table_lock);
	hyp_vm = get_vm_by_handle(handle);
	if (!hyp_vm || hyp_vm->kvm.arch.pkvm.is_dying)
		goto unlock;

	if (hyp_vm->kvm.created_vcpus <= vcpu_idx)
		goto unlock;

	/* Pairs with smp_store_release() in register_hyp_vcpu(). */
	hyp_vcpu = smp_load_acquire(&hyp_vm->vcpus[vcpu_idx]);
	if (!hyp_vcpu)
		goto unlock;

	/*
	 * Ensure vcpu isn't loaded on more than one cpu simultaneously.
	 * Pairs with smp_store_release() in pkvm_put_hyp_vcpu().
	 */
	if (unlikely(cmpxchg_acquire(&hyp_vcpu->loaded_hyp_vcpu, NULL,
				     this_cpu_ptr(&loaded_hyp_vcpu)))) {
		hyp_vcpu = NULL;
		goto unlock;
	}

	pkvm_hyp_vm_ref_inc(hyp_vm);
unlock:
	hyp_read_unlock(&vm_table_lock);

	if (!hyp_vcpu)
		return NULL;

	__this_cpu_write(loaded_hyp_vcpu, hyp_vcpu);

	/* TLBs and I-cache are private to each vCPU, see vcpu_prepare_mmu(). */
	last_ran = this_cpu_ptr(&last_vcpu_ran[vm_handle_to_idx(handle)]);
	if (*last_ran != vcpu_idx) {
		__kvm_flush_cpu_context(hyp_vcpu->vcpu.arch.hw_mmu);
		*last_ran = vcpu_idx;
	}

	return hyp_vcpu;
}

void pkvm_put_hyp_vcpu(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	struct pkvm_hyp_vm *hyp_vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);

	__this_cpu_write(loaded_hyp_vcpu, NULL);

	/*
	 * Clearing the 'loaded_hyp_vcpu' field allows the 'hyp_vcpu' to
	 * be loaded by another physical CPU, so make sure we're done
	 * with the vCPU before letting somebody else play with it.
	 */
	smp_store_release(&hyp_vcpu->loaded_hyp_vcpu, NULL);

	/*
	 * We don't hold the 'vm_table_lock'. Once the refcount hits
	 * zero, VM teardown can destroy the VM's data structures and
	 * so this must come last.
	 */
	smp_wmb();
	pkvm_hyp_vm_ref_dec(hyp_vm);
}

struct pkvm_hyp_vcpu *pkvm_get_loaded_hyp_vcpu(void)
{
	return __this_cpu_read(loaded_hyp_vcpu);

}

static struct pkvm_hyp_vm *pkvm_get_loaded_hyp_vm(struct kvm_vcpu *vcpu)
{
	struct pkvm_hyp_vcpu *hyp_vcpu = pkvm_get_loaded_hyp_vcpu();

	if (hyp_vcpu &&
	    (vcpu == &hyp_vcpu->vcpu || vcpu == hyp_vcpu->host_vcpu))
		return pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);

	return NULL;
}

/*
 * A loaded vCPU's VM is the hyp VM. An unloaded host vCPU's is mapped at
 * EL2 only while pinned, so it's read once and pinned; the pin fails for
 * memory the host isn't sharing.
 */
struct kvm *pkvm_vcpu_get_kvm(struct kvm_vcpu *vcpu)
{
	struct pkvm_hyp_vm *hyp_vm = pkvm_get_loaded_hyp_vm(vcpu);
	struct kvm *kvm;

	if (hyp_vm)
		return &hyp_vm->kvm;

	kvm = kern_hyp_va(READ_ONCE(vcpu->kvm));
	if (hyp_pin_shared_mem(kvm, kvm + 1))
		return NULL;

	return kvm;
}

void pkvm_vcpu_put_kvm(struct kvm_vcpu *vcpu, struct kvm *kvm)
{
	if (kvm && !pkvm_get_loaded_hyp_vm(vcpu))
		hyp_unpin_shared_mem(kvm, kvm + 1);
}

struct pkvm_hyp_vm *get_pkvm_hyp_vm(pkvm_handle_t handle)
{
	struct pkvm_hyp_vm *hyp_vm;

	hyp_read_lock(&vm_table_lock);
	hyp_vm = get_vm_by_handle(handle);
	if (hyp_vm)
		pkvm_hyp_vm_ref_inc(hyp_vm);
	hyp_read_unlock(&vm_table_lock);

	return hyp_vm;
}

void put_pkvm_hyp_vm(struct pkvm_hyp_vm *hyp_vm)
{
	pkvm_hyp_vm_ref_dec(hyp_vm);
}

struct pkvm_hyp_vm *get_np_pkvm_hyp_vm(pkvm_handle_t handle)
{
	struct pkvm_hyp_vm *hyp_vm = get_pkvm_hyp_vm(handle);

	if (hyp_vm && pkvm_hyp_vm_is_protected(hyp_vm)) {
		put_pkvm_hyp_vm(hyp_vm);
		hyp_vm = NULL;
	}

	return hyp_vm;
}

static void pkvm_init_features_from_host(struct pkvm_hyp_vm *hyp_vm, const struct kvm *host_kvm)
{
	struct kvm *kvm = &hyp_vm->kvm;
	unsigned long host_arch_flags = READ_ONCE(host_kvm->arch.flags);
	u32 vgic_model = READ_ONCE(host_kvm->arch.vgic.vgic_model);
	DECLARE_BITMAP(allowed_features, KVM_VCPU_MAX_FEATURES);

	/* CTR_EL0 is always under host control, even for protected VMs. */
	hyp_vm->kvm.arch.ctr_el0 = host_kvm->arch.ctr_el0;

	/*
	 * pKVM runs only GICv3. Anything else becomes 0, the model of a VM
	 * with no in-kernel irqchip, which keeps EL2 off the GICv5 registers.
	 */
	if (vgic_model != KVM_DEV_TYPE_ARM_VGIC_V3)
		vgic_model = 0;
	hyp_vm->kvm.arch.vgic.vgic_model = vgic_model;

	/* No restrictions for non-protected VMs. */
	if (!kvm_vm_is_protected(kvm)) {
		hyp_vm->kvm.arch.flags = host_arch_flags;
		hyp_vm->kvm.arch.flags &= ~BIT_ULL(KVM_ARCH_FLAG_ID_REGS_INITIALIZED);

		bitmap_copy(kvm->arch.vcpu_features,
			    host_kvm->arch.vcpu_features,
			    KVM_VCPU_MAX_FEATURES);

		if (test_bit(KVM_ARCH_FLAG_WRITABLE_IMP_ID_REGS, &host_arch_flags))
			hyp_vm->kvm.arch.midr_el1 = host_kvm->arch.midr_el1;

		goto out;
	}

	if (kvm_pkvm_ext_allowed(kvm, KVM_CAP_ARM_MTE))
		kvm->arch.flags |= host_arch_flags & BIT(KVM_ARCH_FLAG_MTE_ENABLED);

	kvm_pkvm_vcpu_allowed_features(kvm, allowed_features);

	bitmap_and(kvm->arch.vcpu_features, host_kvm->arch.vcpu_features,
		   allowed_features, KVM_VCPU_MAX_FEATURES);
out:
	__assign_bit(KVM_ARCH_FLAG_GUEST_HAS_SVE, &kvm->arch.flags,
		     kvm_vcpu_has_feature(kvm, KVM_ARM_VCPU_SVE));
}

static int pkvm_vcpu_init_psci(struct pkvm_hyp_vcpu *hyp_vcpu, u32 mp_state)
{
	struct vcpu_reset_state *reset_state = &hyp_vcpu->vcpu.arch.reset_state;
	struct pkvm_hyp_vm *hyp_vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);
	struct kvm_vcpu *host_vcpu;

	if (!pkvm_hyp_vcpu_is_protected(hyp_vcpu)) {
		/* The host manages a non-protected vCPU: always ON at EL2. */
		hyp_vcpu->power_state = PSCI_0_2_AFFINITY_LEVEL_ON;
		return 0;
	}

	if (mp_state != KVM_MP_STATE_RUNNABLE && mp_state != KVM_MP_STATE_STOPPED)
		return -EINVAL;

	if (mp_state == KVM_MP_STATE_STOPPED) {
		reset_state->reset = false;
		hyp_vcpu->power_state = PSCI_0_2_AFFINITY_LEVEL_OFF;
		return 0;
	}

	hyp_assert_write_lock_held(&vm_table_lock);
	if (READ_ONCE(hyp_vm->primary_vcpu))
		return -EINVAL;
	WRITE_ONCE(hyp_vm->primary_vcpu, hyp_vcpu);

	host_vcpu = hyp_vcpu->host_vcpu;
	reset_state->pc = READ_ONCE(*vcpu_pc(host_vcpu));
	reset_state->r0 = READ_ONCE(vcpu_gp_regs(host_vcpu)[0]);
	reset_state->reset = true;
	hyp_vcpu->power_state = PSCI_0_2_AFFINITY_LEVEL_ON_PENDING;
	return 0;
}

static void unpin_host_vcpu(struct kvm_vcpu *host_vcpu)
{
	if (host_vcpu)
		hyp_unpin_shared_mem(host_vcpu, host_vcpu + 1);
}

static void unpin_host_sglist(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	void *sglist = hyp_vcpu->vcpu.arch.kvm_hyp_sglist;

	if (sglist)
		hyp_unpin_shared_mem(sglist, sglist + PAGE_SIZE);
}

static void teardown_sve_state(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	void *sve_state;

	sve_state = hyp_vcpu->vcpu.arch.sve_state;
	if (!sve_state)
		return;

	if (pkvm_hyp_vcpu_is_protected(hyp_vcpu))
		hyp_free_account(sve_state, pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu)->host_kvm);
	else
		hyp_unpin_shared_mem(sve_state, sve_state + vcpu_sve_state_size(&hyp_vcpu->vcpu));
}

static void unpin_host_vcpus(struct pkvm_hyp_vcpu *hyp_vcpus[],
			     unsigned int nr_vcpus)
{
	int i;

	for (i = 0; i < nr_vcpus; i++) {
		struct pkvm_hyp_vcpu *hyp_vcpu = hyp_vcpus[i];

		if (!hyp_vcpu)
			continue;

		unpin_host_vcpu(hyp_vcpu->host_vcpu);
		unpin_host_sglist(hyp_vcpu);
		teardown_sve_state(hyp_vcpu);
	}
}

static int init_pkvm_hyp_vm(struct kvm *host_kvm, struct pkvm_hyp_vm *hyp_vm,
			    unsigned int nr_vcpus, pkvm_handle_t handle,
			    u64 vtcr)
{
	struct kvm_s2_mmu *mmu = &hyp_vm->kvm.arch.mmu;
	u64 pvmfw_load_addr = PVMFW_INVALID_LOAD_ADDR;
	int idx = vm_handle_to_idx(handle);

	hyp_vm->kvm.arch.pkvm.handle = handle;

	hyp_vm->host_kvm = host_kvm;
	hyp_vm->kvm.created_vcpus = nr_vcpus;
	if (READ_ONCE(host_kvm->arch.vm_flavor) == VM_PROTECTED_PKVM)
		hyp_vm->kvm.arch.vm_flavor = VM_PROTECTED_PKVM;
	else
		hyp_vm->kvm.arch.vm_flavor = VM_PKVM;

	if (kvm_vm_is_protected(&hyp_vm->kvm)) {
		pvmfw_load_addr = READ_ONCE(host_kvm->arch.pkvm.pvmfw_load_addr);
		if ((pvmfw_load_addr != PVMFW_INVALID_LOAD_ADDR) && !PAGE_ALIGNED(pvmfw_load_addr))
			return -EINVAL;
	}
	hyp_vm->kvm.arch.pkvm.pvmfw_load_addr = pvmfw_load_addr;

	hyp_vm->kvm.arch.pkvm.smc_forwarded = READ_ONCE(host_kvm->arch.pkvm.smc_forwarded);
	hyp_vm->kvm.arch.pkvm.ffa_support = READ_ONCE(host_kvm->arch.pkvm.ffa_support);
	hyp_vm->kvm.arch.flags = 0;
	pkvm_init_features_from_host(hyp_vm, host_kvm);

	/* VMID 0 is reserved for the host */
	atomic64_set(&mmu->vmid.id, idx + 1);

	mmu->vtcr = vtcr;
	mmu->arch = &hyp_vm->kvm.arch;
	mmu->pgt = &hyp_vm->pgt;
	INIT_LIST_HEAD(&hyp_vm->ffa_buf.xfer_list);

	return 0;
}

static int pkvm_vcpu_init_sve(struct pkvm_hyp_vcpu *hyp_vcpu, struct kvm_vcpu *host_vcpu)
{
	struct kvm_vcpu *vcpu = &hyp_vcpu->vcpu;
	unsigned int sve_max_vl;
	size_t sve_state_size;
	void *sve_state;
	int ret;

	if (!vcpu_has_feature(vcpu, KVM_ARM_VCPU_SVE)) {
		vcpu_clear_flag(vcpu, VCPU_SVE_FINALIZED);
		return 0;
	}

	sve_max_vl = READ_ONCE(host_vcpu->arch.sve_max_vl);
	if (!sve_vl_valid(sve_max_vl) || sve_max_vl > kvm_sve_max_vl)
		return -EINVAL;

	sve_state_size = sve_state_size_from_vl(sve_max_vl);

	if (pkvm_hyp_vcpu_is_protected(hyp_vcpu)) {
		struct pkvm_hyp_vm *hyp_vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);

		sve_state = hyp_alloc_account(sve_state_size, hyp_vm->host_kvm);
		if (!sve_state)
			return hyp_alloc_errno();
	} else {
		sve_state = kern_hyp_va(READ_ONCE(host_vcpu->arch.sve_state));
		if (!sve_state)
			return -EINVAL;

		ret = hyp_pin_shared_mem(sve_state, sve_state + sve_state_size);
		if (ret)
			return ret;
	}

	vcpu->arch.sve_state = sve_state;
	vcpu->arch.sve_max_vl = sve_max_vl;

	return 0;
}

static int pkvm_vcpu_init_sglist(struct pkvm_hyp_vcpu *hyp_vcpu, struct kvm_vcpu *host_vcpu)
{
	void *sglist = READ_ONCE(host_vcpu->arch.kvm_hyp_sglist);
	int ret;

	if (!sglist)
		return 0;

	if (!PAGE_ALIGNED(sglist))
		return -EINVAL;

	sglist = kern_hyp_va(sglist);
	ret = hyp_pin_shared_mem(sglist, sglist + PAGE_SIZE);
	if (ret)
		return ret;

	hyp_vcpu->vcpu.arch.kvm_hyp_sglist = sglist;
	return 0;
}

static int vm_copy_id_regs(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	struct pkvm_hyp_vm *hyp_vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);
	const struct kvm *host_kvm = hyp_vm->host_kvm;
	struct kvm *kvm = &hyp_vm->kvm;

	if (!test_bit(KVM_ARCH_FLAG_ID_REGS_INITIALIZED, &host_kvm->arch.flags))
		return -EINVAL;

	if (test_and_set_bit(KVM_ARCH_FLAG_ID_REGS_INITIALIZED, &kvm->arch.flags))
		return 0;

	memcpy(kvm->arch.id_regs, host_kvm->arch.id_regs, sizeof(kvm->arch.id_regs));

	return 0;
}

static int pkvm_vcpu_init_sysregs(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	int ret = 0;

	if (pkvm_hyp_vcpu_is_protected(hyp_vcpu))
		kvm_init_pvm_id_regs(&hyp_vcpu->vcpu);
	else
		ret = vm_copy_id_regs(hyp_vcpu);

	return ret;
}

static int init_pkvm_hyp_vcpu(struct pkvm_hyp_vcpu *hyp_vcpu,
			      struct pkvm_hyp_vm *hyp_vm,
			      struct kvm_vcpu *host_vcpu)
{
	int ret = 0;
	u32 mp_state;

	if (hyp_pin_shared_mem(host_vcpu, host_vcpu + 1))
		return -EBUSY;

	mp_state = READ_ONCE(host_vcpu->arch.mp_state.mp_state);
	hyp_vcpu->host_vcpu = host_vcpu;

	hyp_vcpu->vcpu.kvm = &hyp_vm->kvm;
	hyp_vcpu->vcpu.vcpu_id = READ_ONCE(host_vcpu->vcpu_id);
	hyp_vcpu->vcpu.vcpu_idx = READ_ONCE(host_vcpu->vcpu_idx);

	hyp_vcpu->vcpu.arch.hw_mmu = &hyp_vm->kvm.arch.mmu;
	hyp_vcpu->vcpu.arch.cflags = READ_ONCE(host_vcpu->arch.cflags);

	if (!pkvm_hyp_vcpu_is_protected(hyp_vcpu)) {
		/*
		 * Timer offsets are pointing to the untrusted KVM copy,
		 * which is pinned in __pkvm_init_vm() for the VM life time.
		 * It is worth noting that hyp_vm->host_kvm points to an EL2
		 * linear map address and timer_get_offset() will use
		 * kern_hyp_va() which is safe as it is idempotent.
		 */
		vcpu_vtimer(&hyp_vcpu->vcpu)->offset.vm_offset =
			&hyp_vm->host_kvm->arch.timer_data.voffset;
		vcpu_ptimer(&hyp_vcpu->vcpu)->offset.vm_offset =
			&hyp_vm->host_kvm->arch.timer_data.poffset;
	}

	ret = pkvm_vcpu_init_sysregs(hyp_vcpu);
	if (ret)
		goto done;

	ret = pkvm_vcpu_init_traps(hyp_vcpu);
	if (ret)
		goto done;

	ret = pkvm_vcpu_init_sve(hyp_vcpu, host_vcpu);
	if (ret)
		goto done;

	ret = pkvm_vcpu_init_sglist(hyp_vcpu, host_vcpu);
	if (ret)
		goto done;

	if (pkvm_hyp_vcpu_is_protected(hyp_vcpu))
		kvm_reset_pvm_sys_regs(&hyp_vcpu->vcpu);
	ret = pkvm_vcpu_init_psci(hyp_vcpu, mp_state);
done:
	if (ret) {
		unpin_host_vcpu(host_vcpu);
		unpin_host_sglist(hyp_vcpu);
		teardown_sve_state(hyp_vcpu);
	}
	return ret;
}

static int find_free_vm_table_entry(void)
{
	int i;

	for (i = 0; i < KVM_MAX_PVMS; ++i) {
		if (!vm_table[i])
			return i;
	}

	return -ENOMEM;
}

/*
 * Reserve a VM table entry.
 *
 * Return a unique handle to the VM on success,
 * negative error code on failure.
 */
static int allocate_vm_table_entry(void)
{
	unsigned int cpu;
	int idx;

	hyp_assert_write_lock_held(&vm_table_lock);

	/*
	 * Initializing protected state might have failed, yet a malicious
	 * host could trigger this function. Thus, ensure that 'vm_table'
	 * exists.
	 */
	if (unlikely(!vm_table))
		return -EINVAL;

	idx = find_free_vm_table_entry();
	if (unlikely(idx < 0))
		return idx;

	vm_table[idx] = RESERVED_ENTRY;

	for (cpu = 0; cpu < hyp_nr_cpus; cpu++)
		per_cpu(last_vcpu_ran[idx], cpu) = UINT_MAX;

	return idx;
}

static int __insert_vm_table_entry(pkvm_handle_t handle,
				   struct pkvm_hyp_vm *hyp_vm)
{
	unsigned int idx;

	hyp_assert_write_lock_held(&vm_table_lock);

	/*
	 * Initializing protected state might have failed, yet a malicious
	 * host could trigger this function. Thus, ensure that 'vm_table'
	 * exists.
	 */
	if (unlikely(!vm_table))
		return -EINVAL;

	idx = vm_handle_to_idx(handle);
	if (unlikely(idx >= KVM_MAX_PVMS))
		return -EINVAL;

	if (unlikely(vm_table[idx] != RESERVED_ENTRY))
		return -EINVAL;

	vm_table[idx] = hyp_vm;

	list_add(&hyp_vm->vm_list, &running_vms);
	return 0;
}

/*
 * Insert a pointer to the initialized VM into the VM table.
 *
 * Return 0 on success, or negative error code on failure.
 */
static int insert_vm_table_entry(pkvm_handle_t handle,
				 struct pkvm_hyp_vm *hyp_vm)
{
	int ret;

	hyp_write_lock(&vm_table_lock);
	ret = __insert_vm_table_entry(handle, hyp_vm);
	hyp_write_unlock(&vm_table_lock);

	return ret;
}

/*
 * Deallocate and remove the VM table entry corresponding to the handle.
 */
static void remove_vm_table_entry(pkvm_handle_t handle)
{
	struct pkvm_hyp_vm *hyp_vm;

	hyp_assert_write_lock_held(&vm_table_lock);
	hyp_vm = vm_table[vm_handle_to_idx(handle)];
	vm_table[vm_handle_to_idx(handle)] = NULL;

	if (hyp_vm == RESERVED_ENTRY)
		return;

	/*
	 * If we didn't send the destruction message leak the vmid to
	 * prevent others from using it.
	 */
	if (hyp_vm->kvm.arch.pkvm.ffa_support &&
	    hyp_vm->ffa_buf.vm_avail_bitmap)
		vm_table[vm_handle_to_idx(handle)] = LEAKED_ENTRY;

	list_del(&hyp_vm->vm_list);
}

static size_t pkvm_get_hyp_vm_size(unsigned int nr_vcpus)
{
	return size_add(sizeof(struct pkvm_hyp_vm),
		size_mul(sizeof(struct pkvm_hyp_vcpu *), nr_vcpus));
}

static void *map_donated_memory_noclear(void __kern *host_va, size_t size)
{
	void *va = kern_hyp_va_host(host_va);

	if (!PAGE_ALIGNED(va))
		return NULL;

	if (__pkvm_host_donate_hyp(hyp_virt_to_pfn(va),
				   PAGE_ALIGN(size) >> PAGE_SHIFT))
		return NULL;

	return va;
}

static void __unmap_donated_memory(void *va, size_t size)
{
	kvm_flush_dcache_to_poc(va, size);
	WARN_ON(__pkvm_hyp_donate_host(hyp_virt_to_pfn(va),
				       PAGE_ALIGN(size) >> PAGE_SHIFT));
}

static void unmap_donated_memory(void *va, size_t size)
{
	if (!va)
		return;

	memset(va, 0, size);
	__unmap_donated_memory(va, size);
}

static void unmap_donated_memory_noclear(void *va, size_t size)
{
	if (!va)
		return;

	__unmap_donated_memory(va, size);
}

/*
 * Reserves an entry in the hypervisor for a new VM in protected mode.
 *
 * Return a unique handle to the VM on success, negative error code on failure.
 */
int __pkvm_reserve_vm(void)
{
	int ret;

	hyp_write_lock(&vm_table_lock);
	ret = allocate_vm_table_entry();
	hyp_write_unlock(&vm_table_lock);

	if (ret < 0)
		return ret;

	return idx_to_vm_handle(ret);
}

/*
 * Removes a reserved entry, but only if is hasn't been used yet.
 * Otherwise, the VM needs to be destroyed.
 */
void __pkvm_unreserve_vm(pkvm_handle_t handle)
{
	unsigned int idx = vm_handle_to_idx(handle);

	if (unlikely(!vm_table))
		return;

	hyp_write_lock(&vm_table_lock);
	if (likely(idx < KVM_MAX_PVMS && vm_table[idx] == RESERVED_ENTRY))
		remove_vm_table_entry(handle);
	hyp_write_unlock(&vm_table_lock);
}

#ifdef CONFIG_NVHE_EL2_DEBUG
static struct pkvm_hyp_vm selftest_vm = {
	.kvm = {
		.arch = {
			.mmu = {
				.arch = &selftest_vm.kvm.arch,
				.pgt = &selftest_vm.pgt,
			},
		},
	},
	.ffa_buf.xfer_list = LIST_HEAD_INIT(selftest_vm.ffa_buf.xfer_list),
};

static struct pkvm_hyp_vcpu selftest_vcpu = {
	.vcpu = {
		.arch = {
			.hw_mmu = &selftest_vm.kvm.arch.mmu,
		},
		.kvm = &selftest_vm.kvm,
	},
};

struct pkvm_hyp_vcpu *init_selftest_vm(void *virt, u64 nr_pages)
{
	struct hyp_page *p = hyp_virt_to_page(virt);
	unsigned long min_pages, seeded = 0;
	void *pgd;
	int i;

	selftest_vm.kvm.arch.mmu.vtcr = host_mmu.arch.mmu.vtcr;

	/* A concatenated PGD must be naturally aligned for the pool to coalesce it. */
	pgd = PTR_ALIGN(virt, kvm_pgtable_stage2_pgd_size(selftest_vm.kvm.arch.mmu.vtcr));
	WARN_ON(kvm_guest_prepare_stage2(&selftest_vm, pgd));

	/*
	 * Mirror pkvm_refill_memcache() for the share/donate pre-checks;
	 * the selftest invokes those functions directly and would
	 * otherwise see an empty memcache.
	 */
	min_pages = kvm_mmu_cache_min_pages(&selftest_vm.kvm.arch.mmu);

	for (i = 0; i < nr_pages; i++) {
		if (p[i].refcount)
			continue;
		if (seeded < min_pages) {
			/* Popped via hyp_set_page_refcounted(), which needs refcount 0. */
			push_hyp_memcache(&selftest_vcpu.vcpu.arch.stage2_mc,
					  hyp_page_to_virt(&p[i]), hyp_virt_to_phys, 0);
			seeded++;
		} else {
			/* hyp_put_page() only frees a page from HYP_PAGE_INIT_REFCOUNT. */
			p[i].refcount = HYP_PAGE_INIT_REFCOUNT;
			p[i].order = 0;
			hyp_put_page(&selftest_vm.pool, hyp_page_to_virt(&p[i]));
		}
	}

	selftest_vm.kvm.arch.pkvm.handle = __pkvm_reserve_vm();
	insert_vm_table_entry(selftest_vm.kvm.arch.pkvm.handle, &selftest_vm);
	return &selftest_vcpu;
}

void teardown_selftest_vm(void)
{
	struct kvm_hyp_memcache *vcpu_mc = &selftest_vcpu.vcpu.arch.stage2_mc;
	struct kvm_hyp_memcache mc = { 0 };

	while (vcpu_mc->nr_pages) {
		unsigned long order;
		void *addr = pop_hyp_memcache(vcpu_mc, hyp_phys_to_virt, &order);
		struct hyp_page *page = hyp_virt_to_page(addr);

		/* Memcache pages sit at refcount 0, as guest_s2_zalloc_page() expects. */
		hyp_set_page_refcounted(page);
		page->order = 0;
		hyp_put_page(&selftest_vm.pool, addr);
	}

	hyp_write_lock(&vm_table_lock);
	remove_vm_table_entry(selftest_vm.kvm.arch.pkvm.handle);
	hyp_write_unlock(&vm_table_lock);

	reclaim_pgtable_pages(&selftest_vm, &mc);
}
#endif /* CONFIG_NVHE_EL2_DEBUG */

/*
 * Initialize the hypervisor copy of the VM state using host-donated memory.
 *
 * Unmap the donated memory from the host at stage 2.
 *
 * host_kvm: A pointer to the host's struct kvm.
 * pgd_hva: The host va of the area being donated for the stage-2 PGD for
 *	    the VM. Must be aligned to its size, which is implied by the
 *	    VM's VTCR.
 *
 * Return 0 success, negative error code on failure.
 */
int __pkvm_init_vm(struct kvm *host_kvm, void __kern *pgd_hva)
{
	struct pkvm_hyp_vm *hyp_vm = NULL;
	size_t vm_size, pgd_size;
	unsigned int nr_vcpus;
	pkvm_handle_t handle;
	void *pgd = NULL;
	u32 phys_shift;
	u64 vtcr;
	int ret;

	ret = hyp_pin_shared_mem(host_kvm, host_kvm + 1);
	if (ret)
		return ret;

	nr_vcpus = READ_ONCE(host_kvm->created_vcpus);
	if (nr_vcpus < 1) {
		ret = -EINVAL;
		goto err_unpin_kvm;
	}

	handle = READ_ONCE(host_kvm->arch.pkvm.handle);
	if (unlikely(handle < HANDLE_OFFSET)) {
		ret = -EINVAL;
		goto err_unpin_kvm;
	}

	phys_shift = VTCR_EL2_IPA(READ_ONCE(host_kvm->arch.mmu.vtcr));
	if (phys_shift < ARM64_MIN_PARANGE_BITS || phys_shift > kvm_ipa_limit) {
		ret = -EINVAL;
		goto err_unpin_kvm;
	}

	vtcr = kvm_get_vtcr(id_aa64mmfr0_el1_sys_val, id_aa64mmfr1_el1_sys_val, phys_shift);
	vm_size = pkvm_get_hyp_vm_size(nr_vcpus);
	pgd_size = kvm_pgtable_stage2_pgd_size(vtcr);
	if (!IS_ALIGNED((unsigned long)pgd_hva, pgd_size)) {
		ret = -EINVAL;
		goto err_unpin_kvm;
	}

	hyp_vm = hyp_alloc_account(vm_size, host_kvm);
	if (!hyp_vm) {
		ret = hyp_alloc_errno();
		goto err_unpin_kvm;
	}

	ret = -ENOMEM;

	pgd = map_donated_memory_noclear(pgd_hva, pgd_size);
	if (!pgd)
		goto err_free_hyp_vm;

	ret = init_pkvm_hyp_vm(host_kvm, hyp_vm, nr_vcpus, handle, vtcr);
	if (ret)
		goto err_remove_mappings;

	ret = kvm_guest_prepare_stage2(hyp_vm, pgd);
	if (ret)
		goto err_remove_mappings;

	ret = pkvm_pviommu_finalise(hyp_vm);
	if (ret)
		goto err_destroy_stage2;

	/* Must be called last since this publishes the VM. */
	ret = insert_vm_table_entry(handle, hyp_vm);
	if (ret)
		goto err_teardown_pviommu;

	return 0;

err_teardown_pviommu:
	pkvm_pviommu_teardown(hyp_vm);
err_destroy_stage2:
	kvm_guest_destroy_stage2(hyp_vm);
err_remove_mappings:
	unmap_donated_memory(pgd, pgd_size);
err_free_hyp_vm:
	hyp_free_account(hyp_vm, host_kvm);
err_unpin_kvm:
	hyp_unpin_shared_mem(host_kvm, host_kvm + 1);
	return ret;
}

struct ffa_mem_transfer *__pkvm_get_vm_ffa_transfer(u64 handle)
{
	struct pkvm_hyp_vm *vm;
	struct ffa_mem_transfer *transfer = NULL;

	hyp_read_lock(&vm_table_lock);
	list_for_each_entry(vm, &running_vms, vm_list) {
		transfer = find_transfer_by_handle(handle, &vm->ffa_buf);
		if (transfer)
			goto unlock;
	}
unlock:
	hyp_read_unlock(&vm_table_lock);
	return transfer;
}

/*
 * Initialize the hypervisor copy of the vCPU state using host-donated memory.
 *
 * handle: The hypervisor handle for the vm.
 * host_vcpu: A pointer to the corresponding host vcpu.
 * vcpu_hva: The host va of the area being donated for the vcpu state.
 *	     Must be page aligned. The size of the area must be equal to
 *	     the page-aligned size of 'struct pkvm_hyp_vcpu'.
 * Return 0 on success, negative error code on failure.
 */
static int register_hyp_vcpu(struct pkvm_hyp_vm *hyp_vm,
			      struct pkvm_hyp_vcpu *hyp_vcpu)
{
	unsigned int idx = hyp_vcpu->vcpu.vcpu_idx;

	if (idx >= hyp_vm->kvm.created_vcpus)
		return -EINVAL;

	if (hyp_vm->vcpus[idx])
		return -EINVAL;

	/*
	 * Ensure the hyp_vcpu is initialised before publishing it to
	 * the vCPU-load path via 'hyp_vm->vcpus[]'.
	 */
	smp_store_release(&hyp_vm->vcpus[idx], hyp_vcpu);
	return 0;
}

int __pkvm_init_vcpu(pkvm_handle_t handle, struct kvm_vcpu *host_vcpu)
{
	struct pkvm_hyp_vcpu *hyp_vcpu = NULL;
	struct pkvm_hyp_vm *hyp_vm;
	int ret;

	hyp_write_lock(&vm_table_lock);

	hyp_vm = get_vm_by_handle(handle);
	if (!hyp_vm) {
		ret = -ENOENT;
		goto unlock;
	}

	hyp_vcpu = hyp_alloc_account(sizeof(*hyp_vcpu), hyp_vm->host_kvm);
	if (!hyp_vcpu) {
		ret = hyp_alloc_errno();
		goto unlock;
	}

	ret = init_pkvm_hyp_vcpu(hyp_vcpu, hyp_vm, host_vcpu);
	if (ret)
		goto unclaim;

	ret = register_hyp_vcpu(hyp_vm, hyp_vcpu);
	if (ret) {
		unpin_host_vcpu(host_vcpu);
		unpin_host_sglist(hyp_vcpu);
		teardown_sve_state(hyp_vcpu);
		goto unclaim;
	}
	goto unlock;
unclaim:
	/*
	 * Under vm_table_lock, so no other claim can have landed: undo
	 * this one.
	 */
	if (READ_ONCE(hyp_vm->primary_vcpu) == hyp_vcpu)
		WRITE_ONCE(hyp_vm->primary_vcpu, NULL);
unlock:
	if (ret && hyp_vcpu)
		hyp_free_account(hyp_vcpu, hyp_vm->host_kvm);
	hyp_write_unlock(&vm_table_lock);

	return ret;
}

int __pkvm_reclaim_dying_guest(pkvm_handle_t handle, u64 gfn, u64 nr_pages)
{
	struct pkvm_hyp_vm *hyp_vm = get_pkvm_hyp_vm(handle);
	int ret = -EINVAL;

	if (!hyp_vm)
		return ret;

	if (hyp_vm->kvm.arch.pkvm.is_dying == PROTECTED_VM_DEAD)
		ret = __pkvm_host_reclaim_guest(gfn, nr_pages, hyp_vm);

	put_pkvm_hyp_vm(hyp_vm);
	return ret;
}

static struct pkvm_hyp_vm *get_pkvm_unref_hyp_vm_locked(pkvm_handle_t handle)
{
	struct pkvm_hyp_vm *hyp_vm;

	hyp_assert_write_lock_held(&vm_table_lock);

	hyp_vm = get_vm_by_handle(handle);
	if (!hyp_vm || hyp_refcount_get(hyp_vm->refcount))
		return NULL;

	return hyp_vm;
}

int __pkvm_start_teardown_vm(pkvm_handle_t handle)
{
	struct pkvm_hyp_vm *hyp_vm;
	int ret = 0;

	hyp_write_lock(&vm_table_lock);
	hyp_vm = get_pkvm_unref_hyp_vm_locked(handle);
	if (!hyp_vm || hyp_vm->kvm.arch.pkvm.is_dying) {
		ret = -EINVAL;
		goto unlock;
	}

	hyp_vm->kvm.arch.pkvm.is_dying = PROTECTED_VM_DYING;
	hyp_write_unlock(&vm_table_lock);

	/*
	 * vCPUs are quiescent, but assigned devices may still be issuing DMA
	 * via the guest's SMMU domains. Block DMA and tear down guest IOMMU
	 * translations *before* allowing __pkvm_host_reclaim_guest() to hand
	 * OWNED pages (which may still carry a DMA hyp_page->refcount) back
	 * to the host.
	 */
	pkvm_devices_teardown(hyp_vm);
	pkvm_pviommu_teardown(hyp_vm);

	hyp_write_lock(&vm_table_lock);
	hyp_vm->kvm.arch.pkvm.is_dying = PROTECTED_VM_DEAD;

unlock:
	hyp_write_unlock(&vm_table_lock);

	return ret;
}

int __pkvm_finalize_teardown_vm(pkvm_handle_t handle)
{
	struct kvm_hyp_memcache *stage2_mc;
	struct pkvm_hyp_vm *hyp_vm;
	struct kvm *host_kvm;
	unsigned int idx;
	int err;

	hyp_write_lock(&vm_table_lock);
	hyp_vm = get_pkvm_unref_hyp_vm_locked(handle);
	if (!hyp_vm || (hyp_vm->kvm.arch.pkvm.is_dying != PROTECTED_VM_DEAD)) {
		err = -EINVAL;
		goto err_unlock;
	}

	host_kvm = hyp_vm->host_kvm;

	/* Ensure the VMID is clean before it can be reallocated */
	__kvm_tlb_flush_vmid(&hyp_vm->kvm.arch.mmu);
	remove_vm_table_entry(handle);
	hyp_write_unlock(&vm_table_lock);

	/* A well-behaved host will have reclaimed all FF-A resources already */
	do {
		err = kvm_dying_guest_reclaim_ffa_resources(hyp_vm);
	} while (err == -EAGAIN);
	WARN_ON(err);

	/*
	 * At this point all page tables are destroyed and should be pushed to the pool
	 * the only place that might still have memory is the mc, which would be drained
	 * from host as it hasn't been donated yet.
	 */
	WARN_ON(reclaim_hyp_pool(&hyp_vm->iommu_pool,
				 &host_kvm->arch.pkvm.teardown_iommu_mc,
				 INT_MAX) != -ENOMEM);

	/*
	 * At this point, the VM has been detached from the VM table and
	 * has a refcount of 0 so we're free to tear it down without
	 * worrying about anybody else.
	 */

	/* Reclaim guest pages (including page-table pages) */
	stage2_mc = &host_kvm->arch.pkvm.stage2_teardown_mc;
	reclaim_pgtable_pages(hyp_vm, stage2_mc);
	unpin_host_vcpus(hyp_vm->vcpus, hyp_vm->kvm.created_vcpus);

	/* Push the stage-2 pages to the teardown memcache */
	for (idx = 0; idx < hyp_vm->kvm.created_vcpus; ++idx) {
		struct pkvm_hyp_vcpu *hyp_vcpu = hyp_vm->vcpus[idx];
		struct kvm_hyp_memcache *vcpu_mc;

		if (!hyp_vcpu)
			continue;

		vcpu_mc = &hyp_vcpu->vcpu.arch.stage2_mc;

		while (vcpu_mc->nr_pages) {
			unsigned long order;
			void *addr = pop_hyp_memcache(vcpu_mc, hyp_phys_to_virt, &order);

			/* vCPU memcaches only carry order-0 pages. */
			WARN_ON(order);
			push_hyp_memcache(stage2_mc, addr, hyp_virt_to_phys, order);
			unmap_donated_memory_noclear(addr, PAGE_SIZE);
		}

		hyp_free_account(hyp_vcpu, host_kvm);
	}

	hyp_free_account(hyp_vm, host_kvm);
	hyp_unpin_shared_mem(host_kvm, host_kvm + 1);
	return 0;

err_unlock:
	hyp_write_unlock(&vm_table_lock);
	return err;
}

u64 pkvm_request_map(struct pkvm_hyp_vcpu *hyp_vcpu, u64 ipa, u64 nr_pages)
{
	struct pkvm_hyp_req *req = &hyp_vcpu->host_vcpu->arch.pkvm_hyp_req;
	u64 elr;

	req->type = PKVM_HYP_REQ_MAP;
	req->map.guest_ipa = ipa;
	req->map.size = nr_pages << PAGE_SHIFT;

	/* Rewind the ELR so we return to the HVC once the IPA is mapped */
	elr = read_sysreg(elr_el2);
	elr -= 4;
	write_sysreg(elr, elr_el2);

	return ARM_EXCEPTION_PKVM_HYP_REQ;
}

u64 pkvm_request_split(struct pkvm_hyp_vcpu *hyp_vcpu, u64 gfn, u64 nr_pages)
{
	struct pkvm_hyp_req *req = &hyp_vcpu->host_vcpu->arch.pkvm_hyp_req;
	u64 elr;

	req->type = PKVM_HYP_REQ_SPLIT;
	req->split.gfn = gfn;
	req->split.nr_pages = nr_pages;

	/* Rewind the ELR so we return to the HVC once the block is split */
	elr = read_sysreg(elr_el2);
	elr -= 4;
	write_sysreg(elr, elr_el2);

	return ARM_EXCEPTION_PKVM_HYP_REQ;
}

u64 pkvm_request_vcpu_memcache(struct pkvm_hyp_vcpu *hyp_vcpu, bool rewind)
{
	struct pkvm_hyp_req *req = &hyp_vcpu->host_vcpu->arch.pkvm_hyp_req;
	struct pkvm_hyp_vm *vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);
	u64 elr;

	req->type = PKVM_HYP_REQ_VCPU_MEMCACHE;
	req->mem.nr_pages = kvm_mmu_cache_min_pages(vm->pgt.mmu);

	/* Rewind the ELR so we return to the HVC once the memcache is topped up */
	if (rewind) {
		elr = read_sysreg(elr_el2);
		elr -= 4;
		write_sysreg(elr, elr_el2);
	}

	return ARM_EXCEPTION_PKVM_HYP_REQ;
}

static bool pkvm_memshare_call(u64 *ret, struct kvm_vcpu *vcpu, u64 *exit_code)
{
	struct pkvm_hyp_vcpu *hyp_vcpu;
	u64 ipa = smccc_get_arg1(vcpu);
	u64 nr_pages = smccc_get_arg2(vcpu);
	u64 arg3 = smccc_get_arg3(vcpu);
	u64 gfn = hyp_phys_to_pfn(ipa);
	u64 nr_shared;

	/* Legacy guests pass 0 to mean a single page. */
	if (!nr_pages)
		nr_pages = 1;

	if (arg3 || !PAGE_ALIGNED(ipa))
		goto out_guest;

	hyp_vcpu = container_of(vcpu, struct pkvm_hyp_vcpu, vcpu);
	switch (__pkvm_guest_share_host(hyp_vcpu, gfn, nr_pages, &nr_shared)) {
	case 0:
		atomic64_add(nr_shared * PAGE_SIZE,
			     &pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu)->host_kvm->stat.protected_shared_mem);
		ret[0] = SMCCC_RET_SUCCESS;
		ret[1] = nr_shared;
		goto out_guest;
	case -ENOENT:
		/* Ask the host to map the range, then retry the HVC. */
		*exit_code = pkvm_request_map(hyp_vcpu, ipa, nr_pages);
		goto out_host;
	case -E2BIG:
		*exit_code = pkvm_request_split(hyp_vcpu, gfn, 1);
		goto out_host;
	}

out_guest:
	return true;
out_host:
	return false;
}

static bool pkvm_memunshare_call(u64 *ret, struct kvm_vcpu *vcpu, u64 *exit_code)
{
	struct pkvm_hyp_vcpu *hyp_vcpu;
	u64 ipa = smccc_get_arg1(vcpu);
	u64 nr_pages = smccc_get_arg2(vcpu);
	u64 arg3 = smccc_get_arg3(vcpu);
	u64 gfn = hyp_phys_to_pfn(ipa);
	u64 nr_unshared;

	/* Legacy guests pass 0 to mean a single page. */
	if (!nr_pages)
		nr_pages = 1;

	if (arg3 || !PAGE_ALIGNED(ipa))
		goto out_guest;

	hyp_vcpu = container_of(vcpu, struct pkvm_hyp_vcpu, vcpu);
	switch (__pkvm_guest_unshare_host(hyp_vcpu, gfn, nr_pages, &nr_unshared)) {
	case 0:
		atomic64_sub(nr_unshared * PAGE_SIZE,
			     &pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu)->host_kvm->stat.protected_shared_mem);
		ret[0] = SMCCC_RET_SUCCESS;
		ret[1] = nr_unshared;
		goto out_guest;
	case -E2BIG:
		*exit_code = pkvm_request_split(hyp_vcpu, gfn, 1);
		goto out_host;
	}

out_guest:
	return true;
out_host:
	return false;
}

int pkvm_load_pvmfw_pages(struct pkvm_hyp_vm *vm, u64 ipa, phys_addr_t phys,
			  u64 size)
{
	struct kvm_protected_vm *pkvm = &vm->kvm.arch.pkvm;
	void *src = hyp_phys_to_virt(pvmfw_base);
	u64 npages, start, end;

	/* intersection between [ipa, ipa + size) and pvmfw region */
	start = max(ipa, pkvm->pvmfw_load_addr);
	end = min(ipa + size, pkvm->pvmfw_load_addr + pvmfw_size);
	size = end - start;

	src += start - pkvm->pvmfw_load_addr;
	phys += start - ipa;

	if (!PAGE_ALIGNED(size) || !PAGE_ALIGNED(src) || !PAGE_ALIGNED(phys))
		return -EINVAL;

	npages = size >> PAGE_SHIFT;
	while (npages--) {
		/*
		 * No need for cache maintenance here, as the pgtable code will
		 * take care of this when installing the pte in the guest's
		 * stage-2 page table.
		 */
		memcpy(hyp_fixmap_map(phys), src, PAGE_SIZE);
		hyp_fixmap_unmap();

		src += PAGE_SIZE;
		phys += PAGE_SIZE;
	}

	return 0;
}

void pkvm_poison_pvmfw_pages(void)
{
	hyp_poison_range(pvmfw_base, pvmfw_size);
}

/*
 * Reset the vCPU to its power-on state and commit ON_PENDING -> ON, on the
 * target's own CPU. Returns -ECANCELED, with no side effects, if a rollback
 * raced the reset.
 *
 * The requestor's PSCI CPU_ON, in pvm_psci_vcpu_on():
 *
 *	cmpxchg_relaxed(power_state): OFF -> ON_PENDING
 *	<ctrl>
 *	write_reset_state();
 *	smp_store_release(reset_state->reset, true);
 *
 * The target coming online here, running, then its PSCI CPU_OFF in
 * pvm_psci_vcpu_off():
 *
 *	smp_load_acquire(reset_state->reset) == true;
 *	cmpxchg_relaxed(power_state): ON_PENDING -> ON;
 *	read_reset_state();
 *
 *	<run guest>
 *
 *	WRITE_ONCE(reset_state->reset, false);
 *	smp_store_release(power_state, OFF);
 */
int pkvm_reset_vcpu(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	struct vcpu_reset_state *reset_state = &hyp_vcpu->vcpu.arch.reset_state;
	struct pkvm_hyp_vm *hyp_vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);

	/*
	 * Pairs with smp_store_release(&reset_state->reset, true) in
	 * pvm_psci_vcpu_on(). The acquire must precede the cmpxchg: reversed, a
	 * winning cmpxchg with a false acquire would leave power_state == ON
	 * with the reset skipped.
	 */
	if (!smp_load_acquire(&reset_state->reset))
		return -ECANCELED;

	if (cmpxchg_relaxed(&hyp_vcpu->power_state, PSCI_0_2_AFFINITY_LEVEL_ON_PENDING,
			    PSCI_0_2_AFFINITY_LEVEL_ON) != PSCI_0_2_AFFINITY_LEVEL_ON_PENDING)
		return -ECANCELED;

	if (vcpu_has_sve(&hyp_vcpu->vcpu))
		memset(hyp_vcpu->vcpu.arch.sve_state, 0, vcpu_sve_state_size(&hyp_vcpu->vcpu));

	kvm_reset_vcpu_core(&hyp_vcpu->vcpu);
	kvm_reset_pvm_sys_regs(&hyp_vcpu->vcpu);
	kvm_load_pvm_debug(&hyp_vcpu->vcpu);

	/* Must be done after resetting sys registers. */
	kvm_reset_vcpu_psci(&hyp_vcpu->vcpu, reset_state);

	/*
	 * pvmfw boot: the primary vCPU enters the firmware (PC = pvmfw entry,
	 * X0-X14 from the host). PKVM_PVMFW_ENTERED fires this at most once --
	 * the primary slot is sticky, so a plain '== hyp_vcpu' would re-enter on
	 * every reset.
	 */
	if (pkvm_hyp_vm_has_pvmfw(hyp_vm) &&
	    READ_ONCE(hyp_vm->primary_vcpu) == hyp_vcpu) {
		struct kvm_vcpu *host_vcpu = hyp_vcpu->host_vcpu;
		u64 entry = hyp_vm->kvm.arch.pkvm.pvmfw_load_addr;
		int i;

		/* X0 - X14 provided by the VMM (preserved) */
		for (i = 0; i <= 14; ++i) {
			u64 val = vcpu_get_reg(host_vcpu, i);

			vcpu_set_reg(&hyp_vcpu->vcpu, i, val);
		}

		/* X15: Boot protocol version */
		vcpu_set_reg(&hyp_vcpu->vcpu, 15, 0);

		/* PC: IPA of pvmfw base */
		*vcpu_pc(&hyp_vcpu->vcpu) = entry;

		WRITE_ONCE(hyp_vm->primary_vcpu, PKVM_PVMFW_ENTERED);

		/* Auto enroll MMIO guard */
		set_bit(KVM_ARCH_FLAG_MMIO_GUARD, &hyp_vm->kvm.arch.flags);
	}

	hyp_vcpu->exit_code = 0;
	return 0;
}

struct pkvm_hyp_vcpu *pkvm_mpidr_to_hyp_vcpu(struct pkvm_hyp_vm *hyp_vm, unsigned long mpidr)
{
	struct pkvm_hyp_vcpu *hyp_vcpu;
	int i;

	mpidr &= MPIDR_HWID_BITMASK;

	for (i = 0; i < hyp_vm->kvm.created_vcpus; i++) {
		/* Pairs with smp_store_release() in register_hyp_vcpu(). */
		hyp_vcpu = smp_load_acquire(&hyp_vm->vcpus[i]);

		if (!hyp_vcpu)
			continue;

		if (mpidr == kvm_vcpu_get_mpidr_aff(&hyp_vcpu->vcpu))
			return hyp_vcpu;
	}

	return NULL;
}

/*
 * Returns true when handled at EL2, false when the host must wake the target
 * vCPU.
 */
static bool pvm_psci_vcpu_on(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	struct pkvm_hyp_vm *hyp_vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);
	struct vcpu_reset_state *reset_state;
	struct pkvm_hyp_vcpu *target;
	unsigned long cpu_id, ret;
	int power_state;

	cpu_id = smccc_get_arg1(&hyp_vcpu->vcpu);
	if (!kvm_psci_valid_affinity(&hyp_vcpu->vcpu, cpu_id)) {
		ret = PSCI_RET_INVALID_PARAMS;
		goto error;
	}

	target = pkvm_mpidr_to_hyp_vcpu(hyp_vm, cpu_id);
	if (!target) {
		ret = PSCI_RET_INVALID_PARAMS;
		goto error;
	}

	/*
	 * vCPUs race to power on the same target. The writes below depend on
	 * the cmpxchg reading OFF, and that control dependency with the release
	 * of OFF in pvm_psci_vcpu_off() orders them after the target's accesses
	 * to reset_state, so relaxed suffices.
	 */
	power_state = cmpxchg_relaxed(&target->power_state,
				      PSCI_0_2_AFFINITY_LEVEL_OFF,
				      PSCI_0_2_AFFINITY_LEVEL_ON_PENDING);
	switch (power_state) {
	case PSCI_0_2_AFFINITY_LEVEL_ON_PENDING:
		ret = PSCI_RET_ON_PENDING;
		goto error;
	case PSCI_0_2_AFFINITY_LEVEL_ON:
		ret = PSCI_RET_ALREADY_ON;
		goto error;
	case PSCI_0_2_AFFINITY_LEVEL_OFF:
		break;
	default:
		ret = PSCI_RET_INTERNAL_FAILURE;
		goto error;
	}

	pkvm_sync_vcpu_ctrl_state(&hyp_vcpu->vcpu);

	reset_state = &target->vcpu.arch.reset_state;
	WRITE_ONCE(reset_state->pc, smccc_get_arg2(&hyp_vcpu->vcpu));
	WRITE_ONCE(reset_state->r0, smccc_get_arg3(&hyp_vcpu->vcpu));
	WRITE_ONCE(reset_state->be, kvm_vcpu_is_be(&hyp_vcpu->vcpu));
	/*
	 * Publish reset_state.{pc, r0, be} to the target vCPU. Pairs with
	 * smp_load_acquire(&reset_state->reset) in pkvm_reset_vcpu().
	 */
	smp_store_release(&reset_state->reset, true);

	/* The host requests KVM_REQ_VCPU_RESET and wakes the target. */
	return false;

error:
	smccc_set_retval(&hyp_vcpu->vcpu, ret, 0, 0, 0);
	return true;
}

/*
 * Returns true when handled at EL2, false when the host must stop scheduling
 * the vCPU.
 */
static bool pvm_psci_vcpu_off(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	/* No other writer runs while this vCPU is ON and executing. */
	WARN_ON(READ_ONCE(hyp_vcpu->power_state) != PSCI_0_2_AFFINITY_LEVEL_ON);

	WRITE_ONCE(hyp_vcpu->vcpu.arch.reset_state.reset, false);

	/*
	 * Orders pkvm_reset_vcpu()'s accesses to reset_state, and the clear
	 * above, before OFF. Pairs with the control dependency in
	 * pvm_psci_vcpu_on().
	 */
	smp_store_release(&hyp_vcpu->power_state, PSCI_0_2_AFFINITY_LEVEL_OFF);

	/* Return to the host so that it can finish powering off the vcpu. */
	return false;
}

static bool pvm_psci_version(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	/* Nothing to be handled by the host. Go back to the guest. */
	smccc_set_retval(&hyp_vcpu->vcpu, KVM_ARM_PSCI_1_1, 0, 0, 0);
	return true;
}

static bool pvm_psci_features(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	struct kvm_vcpu *vcpu = &hyp_vcpu->vcpu;
	u32 feature = smccc_get_arg1(vcpu);
	unsigned long val;

	switch (feature) {
	case PSCI_0_2_FN_PSCI_VERSION:
	case PSCI_0_2_FN_CPU_SUSPEND:
	case PSCI_0_2_FN64_CPU_SUSPEND:
	case PSCI_0_2_FN_CPU_OFF:
	case PSCI_0_2_FN_CPU_ON:
	case PSCI_0_2_FN64_CPU_ON:
	case PSCI_0_2_FN_AFFINITY_INFO:
	case PSCI_0_2_FN64_AFFINITY_INFO:
	case PSCI_0_2_FN_SYSTEM_OFF:
	case PSCI_0_2_FN_SYSTEM_RESET:
	case PSCI_1_0_FN_PSCI_FEATURES:
	case PSCI_1_1_FN_SYSTEM_RESET2:
	case PSCI_1_1_FN64_SYSTEM_RESET2:
	case ARM_SMCCC_VERSION_FUNC_ID:
		val = PSCI_RET_SUCCESS;
		break;
	default:
		val = PSCI_RET_NOT_SUPPORTED;
		break;
	}

	/* Nothing to be handled by the host. Go back to the guest. */
	smccc_set_retval(vcpu, val, 0, 0, 0);
	return true;
}

static bool pkvm_handle_psci(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	struct kvm_vcpu *vcpu = &hyp_vcpu->vcpu;
	u32 psci_fn = smccc_get_function(vcpu);

	switch (psci_fn) {
	case PSCI_0_2_FN_CPU_ON:
		kvm_psci_narrow_to_32bit(vcpu);
		fallthrough;
	case PSCI_0_2_FN64_CPU_ON:
		return pvm_psci_vcpu_on(hyp_vcpu);
	case PSCI_0_2_FN_CPU_OFF:
		return pvm_psci_vcpu_off(hyp_vcpu);
	case PSCI_0_2_FN_PSCI_VERSION:
		return pvm_psci_version(hyp_vcpu);
	case PSCI_1_0_FN_PSCI_FEATURES:
		return pvm_psci_features(hyp_vcpu);
	case PSCI_0_2_FN_AFFINITY_INFO:
	case PSCI_0_2_FN64_AFFINITY_INFO:
	case PSCI_0_2_FN_SYSTEM_RESET:
	case PSCI_0_2_FN_CPU_SUSPEND:
	case PSCI_0_2_FN64_CPU_SUSPEND:
	case PSCI_0_2_FN_SYSTEM_OFF:
	case PSCI_1_1_FN_SYSTEM_RESET2:
	case PSCI_1_1_FN64_SYSTEM_RESET2:
		return false; /* Handled by the host. */
	default:
		/* Unknown PSCI calls are handled here, not forwarded. */
		smccc_set_retval(vcpu, PSCI_RET_NOT_SUPPORTED, 0, 0, 0);
		return true;
	}
}

static bool pkvm_install_ioguard_page(struct pkvm_hyp_vcpu *hyp_vcpu,
				      u64 *exit_code)
{
	u64 ipa = smccc_get_arg1(&hyp_vcpu->vcpu);
	u64 nr_pages = smccc_get_arg2(&hyp_vcpu->vcpu);
	u32 fn = smccc_get_function(&hyp_vcpu->vcpu);
	u64 retval = SMCCC_RET_SUCCESS;
	u64 nr_guarded = 0;
	int ret = -EINVAL;

	/* Legacy non-range version, arg2|arg3 might be garbage */
	if (fn == ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_MAP_FUNC_ID)
		nr_pages = 1;
	else if (smccc_get_arg3(&hyp_vcpu->vcpu))
		goto out_guest_err;

	ret = pkvm_refill_memcache(hyp_vcpu);
	if (ret)
		goto out_guest_err;

	ret = __pkvm_install_ioguard_page(hyp_vcpu, ipa, nr_pages, &nr_guarded);
	if (ret == -ENOMEM) {
		*exit_code = pkvm_request_vcpu_memcache(hyp_vcpu, true);
		return false;
	}

out_guest_err:
	if (ret)
		retval = SMCCC_RET_INVALID_PARAMETER;

	smccc_set_retval(&hyp_vcpu->vcpu, retval, nr_guarded, 0, 0);
	return true;
}

static bool pkvm_remove_ioguard_page(struct pkvm_hyp_vcpu *hyp_vcpu,
				     u64 *exit_code)
{
	struct pkvm_hyp_vm *vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);
	u64 nr_pages = smccc_get_arg2(&hyp_vcpu->vcpu);
	u32 fn = smccc_get_function(&hyp_vcpu->vcpu);
	u64 retval = SMCCC_RET_INVALID_PARAMETER;

	/* Legacy non-range version, arg2|arg3 might be garbage */
	if (fn == ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_UNMAP_FUNC_ID)
		nr_pages = 1;
	else if (smccc_get_arg3(&hyp_vcpu->vcpu))
		goto out_guest_err;

	if (!test_bit(KVM_ARCH_FLAG_MMIO_GUARD, &vm->kvm.arch.flags))
		goto out_guest_err;

	/*
	 * Before 6.12 guests, unmap HVCs could be issued. However this operation
	 * is not necessary:
	 *   - ioguard is only there to let the hypervisor know where are the
	 *   MMIO regions.
	 *   - MMIO_GUARD_MAP will not fail on multiple calls for the same
	 *   region.
	 *
	 * Keep the HVCs for compatibility reason, but do not do anything.
	 */
	retval = SMCCC_RET_SUCCESS;

out_guest_err:
	smccc_set_retval(&hyp_vcpu->vcpu, retval, nr_pages, 0, 0);
	return true;
}

static bool pkvm_meminfo_call(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	struct kvm_vcpu *vcpu = &hyp_vcpu->vcpu;
	u64 arg1 = smccc_get_arg1(vcpu);
	u64 arg2 = smccc_get_arg2(vcpu);
	u64 arg3 = smccc_get_arg3(vcpu);

	if (arg1 || arg2 || arg3)
		goto out_guest_err;

	smccc_set_retval(vcpu, PAGE_SIZE, KVM_FUNC_HAS_RANGE, 0, 0);
	return true;

out_guest_err:
	smccc_set_retval(vcpu, SMCCC_RET_INVALID_PARAMETER, 0, 0, 0);
	return true;
}

static bool pkvm_memrelinquish_call(struct pkvm_hyp_vcpu *hyp_vcpu, u64 *exit_code)
{
	struct kvm_vcpu *vcpu = &hyp_vcpu->vcpu;
	u64 ipa = smccc_get_arg1(vcpu);
	/* TODO: use arg2 as nr_pages */
	u64 arg2 = smccc_get_arg2(vcpu);
	u64 flags = smccc_get_arg3(vcpu);
	u64 pa = 0;
	int ret;

	if (arg2 || (flags != 0 && flags != KVM_FUNC_MEM_RELINQUISH_NO_POISON))
		goto out_guest_err;

	ret = __pkvm_guest_relinquish_to_host(hyp_vcpu, ipa, flags, &pa);
	if (ret == -E2BIG) {
		*exit_code = pkvm_request_split(hyp_vcpu, hyp_phys_to_pfn(ipa), 1);
		return false;
	} else if (ret) {
		goto out_guest_err;
	}

	if (pa != 0) {
		/* Now pass to host. */
		return false;
	}

	/* This was a NOP as no page was actually mapped at the IPA. */
	smccc_set_retval(vcpu, 0, 0, 0, 0);
	return true;

out_guest_err:
	smccc_set_retval(vcpu, SMCCC_RET_INVALID_PARAMETER, 0, 0, 0);
	return true;
}

bool smccc_trng_available;

static bool pkvm_forward_trng(struct kvm_vcpu *vcpu)
{
	u32 fn = smccc_get_function(vcpu);
	struct arm_smccc_res res;
	unsigned long arg1 = 0;

	/*
	 * Forward TRNG calls to EL3, as we can't trust the host to handle
	 * these for us.
	 */
	switch (fn) {
	case ARM_SMCCC_TRNG_FEATURES:
	case ARM_SMCCC_TRNG_RND32:
	case ARM_SMCCC_TRNG_RND64:
		arg1 = smccc_get_arg1(vcpu);
		fallthrough;
	case ARM_SMCCC_TRNG_VERSION:
	case ARM_SMCCC_TRNG_GET_UUID:
		hyp_smccc_1_1_smc(fn, arg1, &res);
		smccc_set_retval(vcpu, res.a0, res.a1, res.a2, res.a3);
		memzero_explicit(&res, sizeof(res));
		break;
	}

	return true;
}

#define ARM_SMCCC_TRNG_VER_1_0			(1ULL << 16 | 0ULL)
#define ARM_SMCCC_TRNG_INVALID_PARAMETERS	ULL(-2)
#define ARM_SMCCC_TRNG_SMC64_BITS		192

static bool module_handle_guest_trng_rng(struct kvm_vcpu *vcpu)
{
	u64 ret;
	u64 entropy[DIV_ROUND_UP(ARM_SMCCC_TRNG_SMC64_BITS, 64)];
	u64 nbits;

	nbits = smccc_get_arg1(vcpu);
	if (nbits == 0 || nbits > ARM_SMCCC_TRNG_SMC64_BITS) {
		ret = ARM_SMCCC_TRNG_INVALID_PARAMETERS;
		goto err;
	}

	memset(entropy, 0, sizeof(entropy));

	ret = module_get_guest_trng_rng(entropy, nbits);
	if (ret == SMCCC_RET_SUCCESS) {
		smccc_set_retval(vcpu, SMCCC_RET_SUCCESS, entropy[2],
				 entropy[1], entropy[0]);
		return true;
	}

err:
	smccc_set_retval(vcpu, ret, 0, 0, 0);
	return true;
}

static bool module_handle_guest_trng(struct kvm_vcpu *vcpu)
{
	u32 fn;
	u64 ret = SMCCC_RET_NOT_SUPPORTED;
	const uuid_t *uuid;

	fn = smccc_get_function(vcpu);
	uuid = module_get_guest_trng_uuid();
	if (!uuid)
		return false;

	switch (fn) {
	case ARM_SMCCC_TRNG_VERSION:
		ret = ARM_SMCCC_TRNG_VER_1_0;
		break;
	case ARM_SMCCC_TRNG_FEATURES:
		switch (smccc_get_arg1(vcpu)) {
		case ARM_SMCCC_TRNG_VERSION:
		case ARM_SMCCC_TRNG_FEATURES:
		case ARM_SMCCC_TRNG_GET_UUID:
		case ARM_SMCCC_TRNG_RND64:
			ret = SMCCC_RET_SUCCESS;
			break;
		}
		break;
	case ARM_SMCCC_TRNG_GET_UUID:
		smccc_set_retval(vcpu, le32_to_cpu(((u32 *)uuid->b)[0]),
				 le32_to_cpu(((u32 *)uuid->b)[1]),
				 le32_to_cpu(((u32 *)uuid->b)[2]),
				 le32_to_cpu(((u32 *)uuid->b)[3]));
		return true;
	case ARM_SMCCC_TRNG_RND64:
		return module_handle_guest_trng_rng(vcpu);
	default:
		return false;
	}

	smccc_set_retval(vcpu, ret, 0, 0, 0);
	return true;
}


static bool is_standard_secure_service_call(u32 func_id)
{
	return (func_id >= PSCI_0_2_FN_BASE && func_id <= ARM_CCA_FUNC_END) ||
	       (func_id >= PSCI_0_2_FN64_BASE && func_id <= ARM_CCA_64BIT_FUNC_END);
}

bool kvm_handle_pvm_smc64(struct kvm_vcpu *vcpu, u64 *exit_code)
{
	struct kvm_cpu_context *ctxt = &vcpu->arch.ctxt;
	struct pkvm_hyp_vm *vm;
	struct pkvm_hyp_vcpu *hyp_vcpu;
	struct arm_smccc_1_2_regs regs;
	struct arm_smccc_1_2_regs res;
	DECLARE_REG(u64, func_id, ctxt, 0);
	int ret;

	hyp_vcpu = container_of(vcpu, struct pkvm_hyp_vcpu, vcpu);
	vm = pkvm_hyp_vcpu_to_hyp_vm(hyp_vcpu);

	if (is_standard_secure_service_call(func_id))
		return kvm_handle_pvm_restricted(vcpu, exit_code);

	if (!vm->kvm.arch.pkvm.smc_forwarded)
		return kvm_handle_pvm_restricted(vcpu, exit_code);

	/* SMC handlers might use the vCPU memcache (GUEST_SMC_NEED_TOPUP) */
	ret = pkvm_refill_memcache(hyp_vcpu);
	if (ret)
		goto out_guest_err;

	memcpy(&regs, &ctxt->regs, sizeof(regs));
	switch (module_handle_guest_smc(&regs, &res, vm->kvm.arch.pkvm.handle)) {
	case GUEST_SMC_HANDLED:
		memcpy(&ctxt->regs.regs[0], &res, sizeof(res));
		break;
	case GUEST_SMC_NOT_HANDLED:
		ctxt->regs.regs[0] = SMCCC_RET_NOT_SUPPORTED;
		break;
	case GUEST_SMC_NEED_TOPUP:
		*exit_code = pkvm_request_vcpu_memcache(hyp_vcpu, false);
		return false;
	}

	__kvm_skip_instr(vcpu);
	return true;

out_guest_err:
	ctxt->regs.regs[0] = SMCCC_RET_INVALID_PARAMETER;
	__kvm_skip_instr(vcpu);
	return true;
}

/*
 * Set the func bit into one of the 4 32-bit arguments for ARM_SMCCC_VENDOR_HYP_KVM_FEATURES
 */
#define __smccc_kvm_func_to_feature_args(args, func)			\
do {									\
	BUILD_BUG_ON((func) / 32 > 3);					\
	(args)[(func) / 32] |= BIT((func) % 32);			\
} while (0)

/*
 * Handler for protected VM HVC calls.
 *
 * Returns true if the hypervisor has handled the exit (and control
 * should return to the guest) or false if it hasn't (and the handling
 * should be performed by the host).
 */
bool kvm_handle_pvm_hvc64(struct kvm_vcpu *vcpu, u64 *exit_code)
{
	struct pkvm_hyp_vcpu *hyp_vcpu = container_of(vcpu, struct pkvm_hyp_vcpu, vcpu);
	u64 val[4] = { SMCCC_RET_INVALID_PARAMETER };
	u32 fn = smccc_get_function(vcpu);
	bool handled = true;
	u32 feature;
	uuid_t uuid;

	switch (fn) {
	case ARM_SMCCC_VERSION_FUNC_ID:
		/* Nothing to be handled by the host. Go back to the guest. */
		val[0] = ARM_SMCCC_VERSION_1_2;
		break;
	case ARM_SMCCC_ARCH_FEATURES_FUNC_ID:
		/* The workaround calls themselves are handled on hyp entry. */
		val[0] = SMCCC_RET_NOT_SUPPORTED;
		feature = smccc_get_arg1(vcpu);
		switch (feature) {
		case ARM_SMCCC_VERSION_FUNC_ID:
		case ARM_SMCCC_ARCH_FEATURES_FUNC_ID:
			val[0] = SMCCC_RET_SUCCESS;
			break;
		case ARM_SMCCC_ARCH_WORKAROUND_1:
			switch (spectre_v2_state) {
			case SPECTRE_VULNERABLE:
				break;
			case SPECTRE_MITIGATED:
				val[0] = SMCCC_RET_SUCCESS;
				break;
			case SPECTRE_UNAFFECTED:
				val[0] = SMCCC_ARCH_WORKAROUND_RET_UNAFFECTED;
				break;
			}
			break;
		case ARM_SMCCC_ARCH_WORKAROUND_2:
			switch (spectre_v4_state) {
			case SPECTRE_VULNERABLE:
				break;
			case SPECTRE_MITIGATED:
				/* With SSBS advertised the guest's default is safe. */
				if (kvm_has_feat(vcpu->kvm, ID_AA64PFR1_EL1, SSBS, IMP))
					break;
				fallthrough;
			case SPECTRE_UNAFFECTED:
				val[0] = SMCCC_RET_NOT_REQUIRED;
				break;
			}
			break;
		case ARM_SMCCC_ARCH_WORKAROUND_3:
			switch (spectre_bhb_state) {
			case SPECTRE_VULNERABLE:
				break;
			case SPECTRE_MITIGATED:
				val[0] = SMCCC_RET_SUCCESS;
				break;
			case SPECTRE_UNAFFECTED:
				val[0] = SMCCC_ARCH_WORKAROUND_RET_UNAFFECTED;
				break;
			}
			break;
		}
		break;
	case ARM_SMCCC_VENDOR_HYP_CALL_UID_FUNC_ID:
		uuid = ARM_SMCCC_VENDOR_HYP_UID_KVM;
		val[0] = smccc_uuid_to_reg(&uuid, 0);
		val[1] = smccc_uuid_to_reg(&uuid, 1);
		val[2] = smccc_uuid_to_reg(&uuid, 2);
		val[3] = smccc_uuid_to_reg(&uuid, 3);
		break;
	case ARM_SMCCC_VENDOR_HYP_KVM_FEATURES_FUNC_ID:
		val[0] = 0;
		__smccc_kvm_func_to_feature_args(val, ARM_SMCCC_KVM_FUNC_FEATURES);
		__smccc_kvm_func_to_feature_args(val, ARM_SMCCC_KVM_FUNC_HYP_MEMINFO);
		__smccc_kvm_func_to_feature_args(val, ARM_SMCCC_KVM_FUNC_MEM_SHARE);
		__smccc_kvm_func_to_feature_args(val, ARM_SMCCC_KVM_FUNC_MEM_UNSHARE);
		__smccc_kvm_func_to_feature_args(val, ARM_SMCCC_KVM_FUNC_MMIO_GUARD_INFO);
		__smccc_kvm_func_to_feature_args(val, ARM_SMCCC_KVM_FUNC_MMIO_GUARD_ENROLL);
		__smccc_kvm_func_to_feature_args(val, ARM_SMCCC_KVM_FUNC_MMIO_GUARD_MAP);
		__smccc_kvm_func_to_feature_args(val, ARM_SMCCC_KVM_FUNC_MMIO_GUARD_UNMAP);
		__smccc_kvm_func_to_feature_args(val, ARM_SMCCC_KVM_FUNC_MMIO_RGUARD_MAP);
		__smccc_kvm_func_to_feature_args(val, ARM_SMCCC_KVM_FUNC_MMIO_RGUARD_UNMAP);
		__smccc_kvm_func_to_feature_args(val, ARM_SMCCC_KVM_FUNC_MEM_RELINQUISH);
		__smccc_kvm_func_to_feature_args(val, ARM_SMCCC_KVM_FUNC_DEV_REQ_PWR);
		break;
	case ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_ENROLL_FUNC_ID:
		set_bit(KVM_ARCH_FLAG_MMIO_GUARD, &vcpu->kvm->arch.flags);
		val[0] = SMCCC_RET_SUCCESS;
		break;
	case ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_MAP_FUNC_ID:
	case ARM_SMCCC_VENDOR_HYP_KVM_MMIO_RGUARD_MAP_FUNC_ID:
		return pkvm_install_ioguard_page(hyp_vcpu, exit_code);
	case ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_UNMAP_FUNC_ID:
	case ARM_SMCCC_VENDOR_HYP_KVM_MMIO_RGUARD_UNMAP_FUNC_ID:
		return pkvm_remove_ioguard_page(hyp_vcpu, exit_code);
	case ARM_SMCCC_VENDOR_HYP_KVM_MMIO_GUARD_INFO_FUNC_ID:
	case ARM_SMCCC_VENDOR_HYP_KVM_HYP_MEMINFO_FUNC_ID:
		return pkvm_meminfo_call(hyp_vcpu);
	case ARM_SMCCC_VENDOR_HYP_KVM_MEM_SHARE_FUNC_ID:
		handled = pkvm_memshare_call(val, vcpu, exit_code);
		break;
	case ARM_SMCCC_VENDOR_HYP_KVM_MEM_UNSHARE_FUNC_ID:
		handled = pkvm_memunshare_call(val, vcpu, exit_code);
		break;
	case ARM_SMCCC_VENDOR_HYP_KVM_MEM_RELINQUISH_FUNC_ID:
		return pkvm_memrelinquish_call(hyp_vcpu, exit_code);
	case ARM_SMCCC_TRNG_VERSION ... ARM_SMCCC_TRNG_RND32:
	case ARM_SMCCC_TRNG_RND64:
		if (module_handle_guest_trng(vcpu))
			return true;
		if (smccc_trng_available)
			return pkvm_forward_trng(vcpu);
		val[0] = SMCCC_RET_NOT_SUPPORTED;
		break;
	case ARM_SMCCC_VENDOR_HYP_KVM_PVIOMMU_OP_FUNC_ID:
		return kvm_handle_pviommu_hvc(vcpu, exit_code);
	case ARM_SMCCC_VENDOR_HYP_KVM_DEV_REQ_MMIO_FUNC_ID:
		return pkvm_device_request_mmio(hyp_vcpu, exit_code);
	case ARM_SMCCC_VENDOR_HYP_KVM_DEV_REQ_DMA_FUNC_ID:
		return pkvm_device_request_dma(hyp_vcpu, exit_code);
	case ARM_SMCCC_VENDOR_HYP_KVM_DEV_REQ_PWR_FUNC_ID:
		return pkvm_device_request_power(hyp_vcpu, exit_code);
	default:
		if (is_ffa_call(fn))
			handled = kvm_guest_ffa_handler(hyp_vcpu, exit_code);
		else
			handled = pkvm_handle_psci(hyp_vcpu);
		goto out;
	}

	if (handled)
		smccc_set_retval(vcpu, val[0], val[1], val[2], val[3]);

out:
	if (handled)
		trace_guest_hvc(fn, vcpu_get_reg(vcpu, 0));

	return handled;
}

u32 vm_handle_to_ffa_handle(pkvm_handle_t vm_handle)
{
	if (!vm_handle)
		return HOST_FFA_ID;
	else
		return vm_handle_to_idx(vm_handle) + 1;
}

u32 hyp_vcpu_to_ffa_handle(struct pkvm_hyp_vcpu *hyp_vcpu)
{
	pkvm_handle_t vm_handle;

	if (!hyp_vcpu)
		return HOST_FFA_ID;

	vm_handle = hyp_vcpu->vcpu.kvm->arch.pkvm.handle;
	return vm_handle_to_ffa_handle(vm_handle);
}
