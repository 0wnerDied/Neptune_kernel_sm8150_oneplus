/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The host<->hyp hypercall interface.
 *
 * Copyright (C) 2026 Google LLC
 * Author: Fuad Tabba <fuad.tabba@linux.dev>
 */

#ifndef __ARM64_KVM_HCALL_H__
#define __ARM64_KVM_HCALL_H__

#include <linux/args.h>
#include <linux/arm-smccc.h>
#include <linux/bug.h>
#include <linux/errno.h>
#include <linux/types.h>

#include <asm/barrier.h>
#include <asm/kvm_asm.h>
#include <asm/spectre.h>
#include <asm/virt.h>

typedef u16 pkvm_handle_t;

enum pkvm_topup_id {
	PKVM_TOPUP_HYP_ALLOC,
	PKVM_TOPUP_HYP_IOMMU,
	NR_PKVM_TOPUP_HYP_IDS,
	PKVM_TOPUP_HYP_ALLOC_SELFTEST,
};

enum pkvm_ptdump_ops {
	PKVM_PTDUMP_GET_LEVEL,
	PKVM_PTDUMP_GET_RANGE,
	PKVM_PTDUMP_WALK_RANGE,
};

struct kvm;
struct kvm_s2_mmu;
struct kvm_vcpu;
struct pkvm_iommu_ops;
struct pkvm_iommu_sg;
struct pkvm_ptdump_log_hdr;
struct vgic_v3_cpu_if;
struct vgic_v5_cpu_if;

/*
 * A host VA carried by a hypercall argument. At EL2 such a pointer must not
 * be dereferenced until it is translated with kern_hyp_va_host(); sparse
 * flags any use that skips the translation. The tag describes the EL2 view
 * only: the host dereferences its own VAs freely.
 */
#if defined(__KVM_NVHE_HYPERVISOR__) && defined(__CHECKER__)
#define __kern	__attribute__((noderef, address_space(__kern)))
#else
#define __kern
#endif

/*
 * Hypercall signatures are declared as (type, name) argument pairs.
 * __KVM_HCALL_MAP() applies a macro to each pair, in the mold of __MAP()
 * in <linux/syscalls.h>. The ladder is indexed by list entries, two per
 * argument; __KVM_HCALL_MAP_N() takes that count explicitly.
 */
#define __KVM_HCALL_MAP2(m, t, a, ...) m(t, a)
#define __KVM_HCALL_MAP4(m, t, a, ...) m(t, a), __KVM_HCALL_MAP2(m, __VA_ARGS__)
#define __KVM_HCALL_MAP6(m, t, a, ...) m(t, a), __KVM_HCALL_MAP4(m, __VA_ARGS__)
#define __KVM_HCALL_MAP8(m, t, a, ...) m(t, a), __KVM_HCALL_MAP6(m, __VA_ARGS__)
#define __KVM_HCALL_MAP10(m, t, a, ...) m(t, a), __KVM_HCALL_MAP8(m, __VA_ARGS__)
#define __KVM_HCALL_MAP12(m, t, a, ...) m(t, a), __KVM_HCALL_MAP10(m, __VA_ARGS__)
#define __KVM_HCALL_MAP_N(n, m, ...) CONCATENATE(__KVM_HCALL_MAP, n)(m, __VA_ARGS__)
#define __KVM_HCALL_MAP(m, ...) __KVM_HCALL_MAP_N(COUNT_ARGS(__VA_ARGS__), m, __VA_ARGS__)

#define __KVM_HCALL_DECL(t, a)	t a
#define __KVM_HCALL_LONG(t, a)	unsigned long a
#define __KVM_HCALL_CAST(t, a)	(__force t) a
#define __KVM_HCALL_ARGS(t, a)	a

#ifndef __KVM_NVHE_HYPERVISOR__
#define __kvm_call_hyp_nvhe(f, ...)					\
	({								\
		struct arm_smccc_res res;				\
									\
		arm_smccc_1_1_hvc(KVM_HOST_SMCCC_FUNC(f),		\
				  ##__VA_ARGS__, &res);			\
		if (WARN_ON(res.a0 != SMCCC_RET_SUCCESS))		\
			res.a1 = -EOPNOTSUPP;				\
									\
		res.a1;							\
	})

/*
 * Generate a typed stub for each declared hypercall. kvm_call_hyp_nvhe()
 * resolves to the stub, so a call with the wrong argument count or types
 * fails to compile instead of being silently truncated to an SMCCC function
 * number and a pile of registers. The stub inlines to the same SMCCC call
 * the untyped macro used to make.
 */
#define DECLARE_KVM_HOST_HCALL(ret, name, ...)				\
	static __always_inline						\
	ret nvhe_hvc_##name(__KVM_HCALL_MAP(__KVM_HCALL_DECL, __VA_ARGS__)) \
	{								\
		return (ret)__kvm_call_hyp_nvhe(name,			\
			__KVM_HCALL_MAP(__KVM_HCALL_ARGS, __VA_ARGS__));\
	}

#define DECLARE_KVM_HOST_HCALL0(ret, name)				\
	static __always_inline ret nvhe_hvc_##name(void)		\
	{								\
		return (ret)__kvm_call_hyp_nvhe(name);			\
	}

#define kvm_call_hyp_nvhe(f, ...)	nvhe_hvc_##f(__VA_ARGS__)

/*
 * The isb() below is there to guarantee the same behaviour on VHE as on !VHE,
 * where the eret to EL1 acts as a context synchronization event.
 */
#define kvm_call_hyp(f, ...)						\
	do {								\
		if (has_vhe()) {					\
			f(__VA_ARGS__);					\
			isb();						\
		} else {						\
			kvm_call_hyp_nvhe(f, ##__VA_ARGS__);		\
		}							\
	} while (0)

#define kvm_call_hyp_ret(f, ...)					\
	({								\
		typeof(f(__VA_ARGS__)) ret;				\
									\
		if (has_vhe()) {					\
			ret = f(__VA_ARGS__);				\
		} else {						\
			ret = kvm_call_hyp_nvhe(f, ##__VA_ARGS__);	\
		}							\
									\
		ret;							\
	})
#else /* __KVM_NVHE_HYPERVISOR__ */
#define kvm_call_hyp(f, ...) f(__VA_ARGS__)
#define kvm_call_hyp_ret(f, ...) f(__VA_ARGS__)
#define kvm_call_hyp_nvhe(f, ...) f(__VA_ARGS__)

/*
 * At EL2 each declaration emits the canonical signature of the hypercall,
 * which DEFINE_KVM_HOST_HCALL() in hyp-main.c checks the handler
 * definition against.
 */
#define DECLARE_KVM_HOST_HCALL(ret, name, ...)				\
	typedef ret kvm_host_hcall_sig_##name(__KVM_HCALL_MAP(__KVM_HCALL_DECL, __VA_ARGS__));
#define DECLARE_KVM_HOST_HCALL0(ret, name)				\
	typedef ret kvm_host_hcall_sig_##name(void);
#endif /* __KVM_NVHE_HYPERVISOR__ */

/* Hypercalls that are unavailable once pKVM has finalised. */
DECLARE_KVM_HOST_HCALL(int, __pkvm_init,
	phys_addr_t, phys, unsigned long, size,
	unsigned long *, per_cpu_base, u32, hyp_va_bits)
DECLARE_KVM_HOST_HCALL(ulong, __pkvm_create_private_mapping,
	phys_addr_t, phys, size_t, size, u64, prot)
DECLARE_KVM_HOST_HCALL(int, __pkvm_cpu_set_vector,
	enum arm64_hyp_spectre_vector, slot)
DECLARE_KVM_HOST_HCALL0(void, __kvm_enable_ssbs)
DECLARE_KVM_HOST_HCALL0(void, __vgic_v3_init_lrs)
DECLARE_KVM_HOST_HCALL0(u64, __vgic_v3_get_gic_config)
DECLARE_KVM_HOST_HCALL0(int, __pkvm_hyp_alloc_selftest)
DECLARE_KVM_HOST_HCALL(int, __pkvm_ownership_selftest,
	u64, pfn, u64, nr_pages, u64, pgtable_pfn, unsigned long, pgtable_nr_pages)

DECLARE_KVM_HOST_HCALL(ulong, __pkvm_alloc_module_va, u64, nr_pages)
DECLARE_KVM_HOST_HCALL(int, __pkvm_map_module_page,
	u64, pfn, void *, va, u64, prot)
DECLARE_KVM_HOST_HCALL(int, __pkvm_unmap_module_page, u64, pfn, void *, va)
DECLARE_KVM_HOST_HCALL(int, __pkvm_init_module, void *, host_mod)
DECLARE_KVM_HOST_HCALL0(void, __pkvm_late_cpus_finalize)
/*
 * @ops is a hyp VA, the host resolves module addresses with pkvm_el2_mod_va().
 * Returns the driver id, which selects the driver for alloc_domain and
 * set_identity, a domain belongs to the driver that allocated it.
 */
DECLARE_KVM_HOST_HCALL(int, __pkvm_iommu_register_ops, struct pkvm_iommu_ops *, ops)
/* @head and @nr_pages are those of a struct kvm_hyp_memcache */
DECLARE_KVM_HOST_HCALL(int, __pkvm_iommu_init_atomic_pool,
	phys_addr_t, head, unsigned long, nr_pages)
DECLARE_KVM_HOST_HCALL0(int, __pkvm_devices_init)

DECLARE_KVM_HOST_HCALL0(int, __pkvm_prot_finalize)

/* Hypercalls that are always available and common to [nh]VHE/pKVM. */
DECLARE_KVM_HOST_HCALL(void, __kvm_adjust_pc,
	struct kvm_vcpu __kern *, vcpu)
DECLARE_KVM_HOST_HCALL(int, __kvm_vcpu_run,
	struct kvm_vcpu __kern *, vcpu)
DECLARE_KVM_HOST_HCALL0(void, __kvm_flush_vm_context)
DECLARE_KVM_HOST_HCALL(void, __kvm_tlb_flush_vmid_ipa,
	struct kvm_s2_mmu __kern *, mmu, phys_addr_t, ipa, int, level)
DECLARE_KVM_HOST_HCALL(void, __kvm_tlb_flush_vmid_ipa_nsh,
	struct kvm_s2_mmu __kern *, mmu, phys_addr_t, ipa, int, level)
DECLARE_KVM_HOST_HCALL(void, __kvm_tlb_flush_vmid,
	struct kvm_s2_mmu __kern *, mmu)
DECLARE_KVM_HOST_HCALL(void, __kvm_tlb_flush_vmid_range,
	struct kvm_s2_mmu __kern *, mmu, phys_addr_t, start, unsigned long, pages)
DECLARE_KVM_HOST_HCALL(void, __kvm_flush_cpu_context,
	struct kvm_s2_mmu __kern *, mmu)
DECLARE_KVM_HOST_HCALL(void, __kvm_timer_set_cntvoff,
	u64, cntvoff)
DECLARE_KVM_HOST_HCALL(int, __tracing_load,
	void __kern *, desc_hva, size_t, desc_size)
DECLARE_KVM_HOST_HCALL0(void, __tracing_unload)
DECLARE_KVM_HOST_HCALL(int, __tracing_enable,
	bool, enable)
DECLARE_KVM_HOST_HCALL(int, __tracing_swap_reader,
	unsigned int, cpu)
DECLARE_KVM_HOST_HCALL(void, __tracing_update_clock,
	u32, mult, u32, shift, u64, epoch_ns, u64, epoch_cyc)
DECLARE_KVM_HOST_HCALL(int, __tracing_reset,
	unsigned int, cpu)
DECLARE_KVM_HOST_HCALL(int, __tracing_enable_event,
	unsigned short, id, bool, enable)
DECLARE_KVM_HOST_HCALL(void, __tracing_write_event,
	u64, id)
DECLARE_KVM_HOST_HCALL(void, __vgic_v5_make_resident,
		       struct vgic_v5_cpu_if __kern *, cpu_if);
DECLARE_KVM_HOST_HCALL(void, __vgic_v5_make_non_resident,
		       struct vgic_v5_cpu_if __kern *, cpu_if);
DECLARE_KVM_HOST_HCALL(void, __vgic_v3_save_aprs,
	struct vgic_v3_cpu_if __kern *, cpu_if)
DECLARE_KVM_HOST_HCALL(void, __vgic_v3_restore_vmcr_aprs,
	struct vgic_v3_cpu_if __kern *, cpu_if)
DECLARE_KVM_HOST_HCALL(void, __vgic_v5_save_apr,
	struct vgic_v5_cpu_if __kern *, cpu_if)
DECLARE_KVM_HOST_HCALL(void, __vgic_v5_restore_vmcr_apr,
	struct vgic_v5_cpu_if __kern *, cpu_if)
DECLARE_KVM_HOST_HCALL(void, __vgic_v5_vdpend,
		       u32, intid, bool, pending, u16, vm);
DECLARE_KVM_HOST_HCALL(int, __pkvm_hyp_topup,
	enum pkvm_topup_id, id, phys_addr_t, head, unsigned long, nr_pages)
DECLARE_KVM_HOST_HCALL(int, __pkvm_hyp_reclaim,
	enum pkvm_topup_id, id, unsigned long, target)
DECLARE_KVM_HOST_HCALL(ulong, __pkvm_hyp_reclaimable,
	enum pkvm_topup_id, id)
/*
 * IOMMU hypercalls, not a stable ABI. They may return a hypervisor request
 * in x2 and x3, see pkvm_hyp_req_to_smccc(); map_pages returns the number
 * of bytes mapped so far with it.
 */
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_iommu_alloc_domain,
	pkvm_handle_t, drv_id, pkvm_handle_t, iommu_id, pkvm_handle_t, domain_id,
	unsigned int, type)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_iommu_free_domain,
	pkvm_handle_t, domain_id)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_iommu_attach_dev,
	pkvm_handle_t, iommu_id, pkvm_handle_t, domain_id, u32, endpoint_id,
	u32, pasid, u32, pasid_bits, unsigned long, flags)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_iommu_detach_dev,
	pkvm_handle_t, iommu_id, pkvm_handle_t, domain_id, u32, endpoint_id,
	u32, pasid)
DECLARE_KVM_HOST_HCALL(ulong, __pkvm_host_iommu_map_pages,
	pkvm_handle_t, domain_id, unsigned long, iova, phys_addr_t, paddr,
	size_t, pgsize, size_t, pgcount, int, prot)
DECLARE_KVM_HOST_HCALL(ulong, __pkvm_host_iommu_unmap_pages,
	pkvm_handle_t, domain_id, unsigned long, iova, size_t, pgsize,
	size_t, pgcount)
DECLARE_KVM_HOST_HCALL(u64, __pkvm_host_iommu_iova_to_phys,
	pkvm_handle_t, domain_id, unsigned long, iova)
/* Host-driven power domains: @on is the new state of @device_id */
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_hvc_pd,
	u64, device_id, u64, on)
/* Put endpoint @dev of @iommu in (@on) or out of the identity mapping */
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_iommu_set_identity,
	pkvm_handle_t, drv_id, pkvm_handle_t, iommu, u32, dev, bool, on,
	unsigned long, flags)
/* Map the @nent entries of the host-shared @sg at @iova, returns the bytes mapped */
DECLARE_KVM_HOST_HCALL(ulong, __pkvm_host_iommu_map_sg,
	pkvm_handle_t, domain_id, unsigned long, iova, struct pkvm_iommu_sg *, sg,
	unsigned int, nent, unsigned int, prot)
/* iommu_domain_ops iotlb_sync_map() for drivers that implement it in the hypervisor */
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_iommu_iotlb_sync_map,
	pkvm_handle_t, domain_id, unsigned long, iova, size_t, size)

/* Hypercalls that are available only when pKVM has finalised. */
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_share_hyp,
	u64, pfn)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_unshare_hyp,
	u64, pfn)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_donate_guest,
	u64, pfn, u64, gfn, u64, nr_pages)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_share_guest,
	u64, pfn, u64, gfn, u64, nr_pages, u64, prot)
DECLARE_KVM_HOST_HCALL0(int, __pkvm_host_donate_guest_sglist)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_unshare_guest,
	pkvm_handle_t, handle, u64, gfn, u64, nr_pages)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_relax_perms_guest,
	u64, gfn, u64, prot)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_wrprotect_guest,
	pkvm_handle_t, handle, u64, gfn, u64, nr_pages)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_test_clear_young_guest,
	pkvm_handle_t, handle, u64, gfn, u64, nr_pages, bool, mkold)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_mkyoung_guest,
	u64, gfn)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_split_guest,
	u64, gfn, u64, nr_pages)
DECLARE_KVM_HOST_HCALL0(int, __pkvm_reserve_vm)
DECLARE_KVM_HOST_HCALL(void, __pkvm_unreserve_vm,
	pkvm_handle_t, handle)
DECLARE_KVM_HOST_HCALL(int, __pkvm_init_vm,
	struct kvm __kern *, host_kvm, void __kern *, pgd_hva)
DECLARE_KVM_HOST_HCALL(int, __pkvm_init_vcpu,
	pkvm_handle_t, handle, struct kvm_vcpu __kern *, host_vcpu)
DECLARE_KVM_HOST_HCALL0(int, __pkvm_vcpu_in_poison_fault)
DECLARE_KVM_HOST_HCALL(int, __pkvm_force_reclaim_guest_page,
	phys_addr_t, phys)
DECLARE_KVM_HOST_HCALL(int, __pkvm_reclaim_dying_guest,
	pkvm_handle_t, handle, u64, gfn, u64, nr_pages)
DECLARE_KVM_HOST_HCALL(int, __pkvm_start_teardown_vm,
	pkvm_handle_t, handle)
DECLARE_KVM_HOST_HCALL(int, __pkvm_finalize_teardown_vm,
	pkvm_handle_t, handle)
DECLARE_KVM_HOST_HCALL(int, __pkvm_reclaim_dying_guest_ffa_resources,
	pkvm_handle_t, handle)
DECLARE_KVM_HOST_HCALL(int, __pkvm_notify_guest_vm_avail,
	pkvm_handle_t, handle)
DECLARE_KVM_HOST_HCALL(void, __pkvm_vcpu_load,
	pkvm_handle_t, handle, unsigned int, vcpu_idx, u64, hcr_el2)
DECLARE_KVM_HOST_HCALL0(void, __pkvm_vcpu_put)
DECLARE_KVM_HOST_HCALL0(void, __pkvm_vcpu_sync_state)
DECLARE_KVM_HOST_HCALL(void, __pkvm_tlb_flush_vmid,
	pkvm_handle_t, handle)
DECLARE_KVM_HOST_HCALL(int, __pkvm_ptdump,
	pkvm_handle_t, handle, enum pkvm_ptdump_ops, op,
	struct pkvm_ptdump_log_hdr __kern *, log)
DECLARE_KVM_HOST_HCALL0(u64, __pkvm_host_get_ffa_version)
DECLARE_KVM_HOST_HCALL(int, __pkvm_device_hyp_assign_mmio,
	u64, pfn, u64, nr_pages)
DECLARE_KVM_HOST_HCALL(int, __pkvm_device_reclaim_mmio,
	u64, pfn, u64, nr_pages)
DECLARE_KVM_HOST_HCALL(int, __pkvm_host_map_guest_mmio,
	u64, pfn, u64, gfn)
DECLARE_KVM_HOST_HCALL(int, __pkvm_pviommu_attach,
	struct kvm __kern *, host_kvm, int, pviommu)
DECLARE_KVM_HOST_HCALL(int, __pkvm_pviommu_add_vsid,
	struct kvm __kern *, host_kvm, int, pviommu, pkvm_handle_t, iommu,
	u32, sid, u32, vsid)
DECLARE_KVM_HOST_HCALL(int, __pkvm_sync_ftrace,
	unsigned long, host_func_pg)
DECLARE_KVM_HOST_HCALL0(int, __pkvm_disable_ftrace)
DECLARE_KVM_HOST_HCALL(int, __pkvm_register_hcall, ulong, hfn_hyp_va)

#endif /* __ARM64_KVM_HCALL_H__ */
