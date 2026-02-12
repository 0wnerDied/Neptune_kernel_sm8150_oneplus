/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ARM64_KVM_HYP_NVHE_ARM_SMCCC_H__
#define __ARM64_KVM_HYP_NVHE_ARM_SMCCC_H__

#include <asm/kvm_hyp.h>
#include <asm/kvm_hypevents.h>

#include <linux/arm-smccc.h>

#define hyp_smccc_1_1_smc(...)					\
	do {							\
		__pkvm_mask_serror();				\
		trace_hyp_exit(NULL, HYP_REASON_SMC);		\
		arm_smccc_1_1_smc(__VA_ARGS__);			\
		trace_hyp_enter(NULL, HYP_REASON_SMC);		\
		__pkvm_unmask_serror();				\
	} while (0)

#define hyp_smccc_1_2_smc(...)					\
	do {							\
		__pkvm_mask_serror();				\
		trace_hyp_exit(NULL, HYP_REASON_SMC);		\
		arm_smccc_1_2_smc(__VA_ARGS__);			\
		trace_hyp_enter(NULL, HYP_REASON_SMC);		\
		__pkvm_unmask_serror();				\
	} while (0)

/* Function form of hyp_smccc_1_2_smc(), for use as a pKVM module callback. */
static inline void nvhe_arm_smccc_1_2_smc(struct arm_smccc_1_2_regs *args,
					  struct arm_smccc_1_2_regs *regs)
{
	hyp_smccc_1_2_smc(args, regs);
}

#endif /* __ARM64_KVM_HYP_NVHE_ARM_SMCCC_H__ */
