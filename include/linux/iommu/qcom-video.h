/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_IOMMU_QCOM_VIDEO_H
#define _LINUX_IOMMU_QCOM_VIDEO_H

#include <dt-bindings/firmware/qcom,scm.h>
#include <linux/dma-direction.h>
#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct device;
struct sg_table;

enum qcom_secure_buffer_type {
	QCOM_SECURE_BUFFER_DISPLAY = QCOM_SCM_VMID_CP_SEC_DISPLAY,
	QCOM_SECURE_BUFFER_BITSTREAM = QCOM_SCM_VMID_CP_BITSTREAM,
	QCOM_SECURE_BUFFER_PIXEL = QCOM_SCM_VMID_CP_PIXEL,
	QCOM_SECURE_BUFFER_NONPIXEL = QCOM_SCM_VMID_CP_NON_PIXEL,
};

#if IS_REACHABLE(CONFIG_ARM_SMMU_QCOM)
bool qcom_video_secure_context(struct device *dev,
			       enum qcom_secure_buffer_type type);
int qcom_video_secure_map_sgtable(struct device *dev, struct sg_table *sgt,
				 enum dma_data_direction dir);
#else
static inline bool qcom_video_secure_context(struct device *dev,
					    enum qcom_secure_buffer_type type)
{
	return false;
}

static inline int qcom_video_secure_map_sgtable(struct device *dev,
					       struct sg_table *sgt,
					       enum dma_data_direction dir)
{
	return -EOPNOTSUPP;
}
#endif

#endif
