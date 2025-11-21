// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Google LLC
 * Author: Mostafa Saleh <smostafa@google.com>
 */
#include "arm-smmu-v3-lib-hyp.h"
#include "arm-smmu-v3-module.h"

static u32 timer_freq;

u64 hyp_clock_ns(void)
{
	return mul_u64_u32_div(__arch_counter_get_cntvct(), NSEC_PER_SEC, timer_freq);
}

int smmu_init_clock(void)
{
	timer_freq = read_sysreg(cntfrq_el0);
	if (!timer_freq || timer_freq > NSEC_PER_SEC)
		return -EINVAL;

	return 0;
}

int smmu_add_cmd(struct hyp_arm_smmu_v3_device *smmu,
		 struct arm_smmu_cmd *cmd)
{
	int ret;

	ret = smmu_wait(smmu->features & ARM_SMMU_FEAT_SEV,
			!smmu_cmdq_full(&smmu->cmdq));
	if (ret)
		return ret;

	smmu_add_cmd_raw(smmu, cmd->data);
	writel(smmu->cmdq.llq.prod, smmu->cmdq.prod_reg);
	return 0;
}

int smmu_sync_cmd(struct hyp_arm_smmu_v3_device *smmu)
{
	int ret;
	struct arm_smmu_cmd cmd;

	cmd = arm_smmu_make_cmd_sync(CMDQ_SYNC_0_CS_SEV, 0);
	ret = smmu_add_cmd(smmu, &cmd);
	if (ret)
		return ret;

	return smmu_wait(false, smmu_cmdq_empty(&smmu->cmdq));
}
