/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ICNSS_SMMU_H_
#define _ICNSS_SMMU_H_

#include <linux/types.h>

struct iommu_domain;
struct icnss_smmu;
struct platform_device;

struct icnss_smmu *icnss_smmu_init(struct platform_device *pdev);
struct iommu_domain *icnss_smmu_domain(struct icnss_smmu *smmu);
int icnss_smmu_map_doorbell(struct icnss_smmu *smmu, phys_addr_t addr,
			   u32 *iova, size_t size);

#endif /* _ICNSS_SMMU_H_ */
