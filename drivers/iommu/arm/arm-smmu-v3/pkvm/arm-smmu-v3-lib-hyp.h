/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Helpers shared by the pKVM hypervisor SMMUv3 drivers.
 */
#ifndef __KVM_ARM_SMMU_V3_LIB_HYP_H
#define __KVM_ARM_SMMU_V3_LIB_HYP_H

#include <asm/arch_timer.h>
#include <asm/kvm_hyp.h>

#include "arm-smmu-v3-hyp.h"
#include "../arm-smmu-v3.h"

/* Nanoseconds from the virtual counter, after smmu_init_clock(). */
u64 hyp_clock_ns(void);
int smmu_init_clock(void);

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

/*
 * The cached cons only lags behind the hardware, so a condition it satisfies
 * holds for the hardware too: read the MMIO register only when it does not.
 */
static inline bool smmu_cmdq_has_space(struct arm_smmu_queue *cmdq, u32 n)
{
	struct arm_smmu_ll_queue *llq = &cmdq->llq;

	if (queue_has_space(llq, n))
		return true;

	WRITE_ONCE(llq->cons, readl_relaxed(cmdq->cons_reg));
	return queue_has_space(llq, n);
}

static inline bool smmu_cmdq_full(struct arm_smmu_queue *cmdq)
{
	struct arm_smmu_ll_queue *llq = &cmdq->llq;

	if (!queue_full(llq))
		return false;

	WRITE_ONCE(llq->cons, readl_relaxed(cmdq->cons_reg));
	return queue_full(llq);
}

static inline bool smmu_cmdq_empty(struct arm_smmu_queue *cmdq)
{
	struct arm_smmu_ll_queue *llq = &cmdq->llq;

	if (queue_empty(llq))
		return true;

	WRITE_ONCE(llq->cons, readl_relaxed(cmdq->cons_reg));
	return queue_empty(llq);
}

static inline void smmu_add_cmd_raw(struct hyp_arm_smmu_v3_device *smmu,
				    u64 *cmd)
{
	struct arm_smmu_queue *q = &smmu->cmdq;
	struct arm_smmu_ll_queue *llq = &q->llq;

	queue_write(Q_ENT(q, llq->prod), cmd, CMDQ_ENT_DWORDS);
	llq->prod = queue_inc_prod_n(llq, 1);
}

int smmu_add_cmd(struct hyp_arm_smmu_v3_device *smmu,
		 struct arm_smmu_cmd *cmd);
int smmu_sync_cmd(struct hyp_arm_smmu_v3_device *smmu);

#endif /* __KVM_ARM_SMMU_V3_LIB_HYP_H */
