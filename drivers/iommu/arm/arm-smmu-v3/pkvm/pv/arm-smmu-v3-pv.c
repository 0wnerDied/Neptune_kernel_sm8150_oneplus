// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Google LLC
 * Author: Mostafa Saleh <smostafa@google.com>
 */
#include <asm/kvm_hyp.h>
#include <nvhe/iommu.h>
#include <nvhe/trace/trace.h>

#include "../arm-smmu-v3-hyp.h"
#include "../arm-smmu-v3-module.h"

#ifdef MODULE
const struct pkvm_module_ops *mod_ops;

void *memset(void *dst, int c, size_t count)
{
	return CALL_FROM_OPS(memset, dst, c, count);
}

void *__memset(void *dst, int c, size_t count)
{
	return memset(dst, c, count);
}

void *memcpy(void *dst, const void *src, size_t count)
{
	return CALL_FROM_OPS(memcpy, dst, src, count);
}

#ifdef CONFIG_NVHE_EL2_TRACING
void trace___hyp_printk(u16 fmt_id, int nr_args, u64 *args)
{
	CALL_FROM_OPS(tracing_mod_hyp_printk, fmt_id, nr_args, args);
}
#endif
#endif /* MODULE */

size_t __ro_after_init kvm_hyp_arm_smmu_v3_pv_count;
struct hyp_arm_smmu_v3_device_pv *kvm_hyp_arm_smmu_v3_pv_smmus;

static int smmu_init(void)
{
	return -ENOSYS;
}

static int smmu_host_stage2_idmap(phys_addr_t start, phys_addr_t end, int prot)
{
	return 0;
}

#ifdef MODULE
int smmu_init_hyp_module(const struct pkvm_module_ops *ops)
{
	if (!ops)
		return -EINVAL;

	mod_ops = ops;
	return 0;
}
#endif

/* Shared with the kernel driver in EL1 */
struct pkvm_iommu_ops smmu_pv_ops = {
	.init				= smmu_init,
	.host_stage2_idmap		= smmu_host_stage2_idmap,
};
