/* SPDX-License-Identifier: GPL-2.0 */

#ifndef __ARM64_KVM_HYP_TRACE_H__
#define __ARM64_KVM_HYP_TRACE_H__

struct remote_event;
struct hyp_event_id;

#ifdef CONFIG_NVHE_EL2_TRACING
int kvm_hyp_trace_init(void);
int hyp_trace_init_mod_events(struct pkvm_el2_module *mod);
#else
static inline int kvm_hyp_trace_init(void) { return 0; }
static inline int hyp_trace_init_mod_events(struct pkvm_el2_module *mod)
{
	return 0;
}
#endif

#ifdef CONFIG_PROTECTED_NVHE_FTRACE
void hyp_ftrace_init(void);
#else
static inline void hyp_ftrace_init(void) { }
#endif
#endif
