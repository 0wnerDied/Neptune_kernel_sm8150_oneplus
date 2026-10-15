/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __ARM_SMMU_V3_COMMON_LIB_H
#define __ARM_SMMU_V3_COMMON_LIB_H

#include <linux/build_bug.h>
#include <linux/compiler_types.h>
#include <linux/kernel.h>

/*
 * The IDR probe functions are shared by the kernel and the hypervisor drivers,
 * which define ARM_SMMU_OBJ, arm_smmu_err() and arm_smmu_info() differently.
 * Ensure the fields used by them are defined and have the correct types.
 */
#ifndef __KVM_NVHE_HYPERVISOR__
#include <linux/device.h>

#include "arm-smmu-v3.h"

typedef struct arm_smmu_device ARM_SMMU_OBJ;

#define arm_smmu_err(smmu, fmt, ...)	dev_err((smmu)->dev, fmt, ##__VA_ARGS__)
#define arm_smmu_info(smmu, fmt, ...)	dev_info((smmu)->dev, fmt, ##__VA_ARGS__)
#else
#include "pkvm/arm-smmu-v3-hyp.h"

typedef struct hyp_arm_smmu_v3_device ARM_SMMU_OBJ;

#define arm_smmu_err(smmu, fmt, ...)
#define arm_smmu_info(smmu, fmt, ...)
#endif

static_assert(__same_type(typeof_member(ARM_SMMU_OBJ, features), u32));
static_assert(__same_type(typeof_member(ARM_SMMU_OBJ, options), u32));
static_assert(__same_type(typeof_member(ARM_SMMU_OBJ, oas), unsigned long));
static_assert(__same_type(typeof_member(ARM_SMMU_OBJ, pgsize_bitmap), unsigned long));
static_assert(__same_type(typeof_member(ARM_SMMU_OBJ, base), void __iomem *));
static_assert(__same_type(typeof_member(ARM_SMMU_OBJ, sid_bits), unsigned int));

void arm_smmu_device_iidr_probe(ARM_SMMU_OBJ *smmu);
int arm_smmu_device_idr0_probe(ARM_SMMU_OBJ *smmu, bool disable_msipolling,
			       u32 *idr0);
int arm_smmu_device_idr1_probe(ARM_SMMU_OBJ *smmu, u32 *idr1);
void arm_smmu_device_idr3_probe(ARM_SMMU_OBJ *smmu);
u32 arm_smmu_device_idr5_probe(ARM_SMMU_OBJ *smmu);

void arm_smmu_get_ste_used(const __le64 *ent, __le64 *used_bits);
void arm_smmu_get_ste_update_safe(const __le64 *cur, const __le64 *target,
				  __le64 *safe_bits);
void arm_smmu_write_entry(struct arm_smmu_entry_writer *writer, __le64 *cur,
			  const __le64 *target);

void arm_smmu_tlbi_calc_range(struct arm_smmu_tlbi *tlbi, bool single_range_inv);

#endif /* __ARM_SMMU_V3_COMMON_LIB_H */
