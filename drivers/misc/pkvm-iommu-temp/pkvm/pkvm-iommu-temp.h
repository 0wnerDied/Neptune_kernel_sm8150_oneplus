/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __PKVM_IOMMU_TEMP_PKVM_PKVM_IOMMU_TEMP_H_
#define __PKVM_IOMMU_TEMP_PKVM_PKVM_IOMMU_TEMP_H_

int kvm_nvhe_sym(pkvm_iommu_temp_hyp_init)(const struct pkvm_module_ops *ops);
extern struct pkvm_iommu_ops kvm_nvhe_sym(iommu_temp_ops);

#endif  /* __PKVM_IOMMU_TEMP_PKVM_PKVM_IOMMU_TEMP_H_ */
