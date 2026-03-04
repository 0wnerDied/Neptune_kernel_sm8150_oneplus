/* SPDX-License-Identifier: GPL-2.0 */

#if !defined(__ARM64_KVM_HYPEVENTS_H_) || defined(HYP_EVENT_MULTI_READ)
#define __ARM64_KVM_HYPEVENTS_H_

#include <asm/esr.h>

#ifdef __KVM_NVHE_HYPERVISOR__
#include <asm/kvm_hyp.h>

#include <nvhe/trace/trace.h>
#endif

#ifndef __HYP_ENTER_EXIT_REASON
#define __HYP_ENTER_EXIT_REASON
enum hyp_enter_exit_reason {
	HYP_REASON_SMC = ESR_ELx_EC_MAX + 1,
	HYP_REASON_PSCI,
	HYP_REASON_IRQ,
	HYP_REASON_ERET,
	HYP_REASON_USE_ESR, /* trace_hyp_enter() only, resolved to ESR_EL2.EC */
};

void __pkvm_unmask_serror(void);
void __pkvm_mask_serror(void);
#endif

#ifdef CONFIG_PKVM_FTRACE
HYP_EVENT(func,
	HE_PROTO(unsigned long ip, unsigned long parent),
	HE_STRUCT(
		he_field(unsigned long, ip)
		he_field(unsigned long, parent)
	),
	HE_ASSIGN(
		__entry->ip = ip;
		__entry->parent = parent;
	),
	HE_PRINTK("    %ps <- %ps", (void *)__entry->ip, (void *)__entry->parent)
);

HYP_EVENT(func_ret,
	HE_PROTO(unsigned long ip),
	HE_STRUCT(
		he_field(unsigned long, ip)
	),
	HE_ASSIGN(
		__entry->ip = ip;
	),
	HE_PRINTK("%ps", (void *)__entry->ip)
);
#endif

HYP_EVENT(hyp_enter,
	HE_PROTO(struct kvm_cpu_context *host_ctxt, u8 reason),
	HE_STRUCT(
		he_field(u8, reason)
		he_field(pid_t, vcpu)
	),
	HE_ASSIGN(
		__entry->reason = reason == HYP_REASON_USE_ESR ?
			ESR_ELx_EC(read_sysreg_el2(SYS_ESR)) : reason;
		__entry->vcpu = __tracing_get_vcpu_pid(host_ctxt);
	),
	HE_PRINTK("from=%s reason=%s vcpu=%d",
		  __hyp_enter_exit_str(__entry->reason, __entry->vcpu),
		  __hyp_enter_exit_reason_str(__entry->reason),
		  __entry->vcpu)
);

HYP_EVENT(hyp_exit,
	HE_PROTO(struct kvm_cpu_context *host_ctxt, u8 reason),
	HE_STRUCT(
		he_field(u8, reason)
		he_field(pid_t, vcpu)
	),
	HE_ASSIGN(
		__entry->reason = reason;
		__entry->vcpu = __tracing_get_vcpu_pid(host_ctxt);
	),
	HE_PRINTK("to=%s reason=%s vcpu=%d",
		  __hyp_enter_exit_str(__entry->reason, __entry->vcpu),
		  __hyp_enter_exit_reason_str(__entry->reason),
		  __entry->vcpu)
);

HYP_EVENT(host_hcall,
	HE_PROTO(unsigned int id, u8 invalid),
	HE_STRUCT(
		he_field(unsigned int, id)
		he_field(u8, invalid)
	),
	HE_ASSIGN(
		__entry->id = id;
		__entry->invalid = invalid;
	),
	HE_PRINTK("id=%u invalid=%u",
		  __entry->id, __entry->invalid)
);

HYP_EVENT(host_smc,
	HE_PROTO(u64 id, u8 forwarded),
	HE_STRUCT(
		he_field(u64, id)
		he_field(u8, forwarded)
	),
	HE_ASSIGN(
		__entry->id = id;
		__entry->forwarded = forwarded;
	),
	HE_PRINTK("id=%llu forwarded=%u",
		  __entry->id, __entry->forwarded)
);

HYP_EVENT(host_mem_abort,
	HE_PROTO(u64 esr, u64 addr),
	HE_STRUCT(
		he_field(u64, esr)
		he_field(u64, addr)
	),
	HE_ASSIGN(
		__entry->esr = esr;
		__entry->addr = addr;
	),
	HE_PRINTK("esr=0x%llx addr=0x%llx",
		  __entry->esr, __entry->addr)
);

HYP_EVENT(psci_mem_protect,
	HE_PROTO(u64 count, u64 was),
	HE_STRUCT(
		he_field(u64, count)
		he_field(u64, was)
	),
	HE_ASSIGN(
		__entry->count = count;
		__entry->was = was;
	),
	HE_PRINTK("count=%llu was=%llu", __entry->count, __entry->was)
);

HYP_EVENT(selftest,
	HE_PROTO(u64 id),
	HE_STRUCT(
		he_field(u64, id)
	),
	HE_ASSIGN(
		__entry->id = id;
	),
	RE_PRINTK("id=%llu", __entry->id)
);

HYP_EVENT(host_hvc,
	HE_PROTO(u32 id, u64 x1),
	HE_STRUCT(
		he_field(u32, id)
		he_field(u64, x1)
	),
	HE_ASSIGN(
		__entry->id = id;
		__entry->x1 = x1;
	),
	HE_PRINTK("id=0x%x x1=0x%llx", __entry->id, __entry->x1)
);

HYP_EVENT(guest_hvc,
	HE_PROTO(u32 id, u64 x0),
	HE_STRUCT(
		he_field(u32, id)
		he_field(u64, x0)
	),
	HE_ASSIGN(
		__entry->id = id;
		__entry->x0 = x0;
	),
	HE_PRINTK("id=0x%x x0=0x%llx", __entry->id, __entry->x0)
);

/*
 * trace_hyp_printk() has too many specificities to be declared with HYP_EVENT().
 * However, we can use a REMOTE_EVENT macro to automatically do the declaration
 * for the kernel side.
 */
REMOTE_EVENT_CUSTOM_PRINTK(hyp_printk,
	0, /* id will be overwritten during hyp event init */
	RE_STRUCT(
		re_field(u16, fmt_id)
		re_field(u64, args[])
	),
	__hyp_trace_printk(evt, seq)
);

HYP_EVENT(iommu_idmap,
	HE_PROTO(u64 from, u64 to, int prot),
	HE_STRUCT(
		he_field(u64, from)
		he_field(u64, to)
		he_field(int, prot)
	),
	HE_ASSIGN(
		__entry->from = from;
		__entry->to = to;
		__entry->prot = prot;
	),
	HE_PRINTK("from=0x%llx to=0x%llx prot=0x%x", __entry->from, __entry->to, __entry->prot)
);

HYP_EVENT(iommu_idmap_complete,
	HE_PROTO(bool map),
	HE_STRUCT(
		he_field(bool, map)
	),
	HE_ASSIGN(
		__entry->map = map;
	),
	HE_PRINTK("map=%d", __entry->map)
);

HYP_EVENT(power_lock,
	HE_PROTO(pid_t vm, u64 device, bool lock, int ret),
	HE_STRUCT(
		he_field(pid_t, vm)
		he_field(u64, device)
		he_field(bool, lock)
		he_field(int, ret)
	),
	HE_ASSIGN(
		__entry->vm = vm;
		__entry->device = device;
		__entry->lock = lock;
		__entry->ret = ret;
	),
	HE_PRINTK("vm=%d device=0x%llx lock=%d ret=%d",
		  __entry->vm, __entry->device, __entry->lock, __entry->ret)
);
#endif
