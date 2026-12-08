/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef CAMSS_CAMX_ICP_ABI_H
#define CAMSS_CAMX_ICP_ABI_H

#include <linux/types.h>
#include <uapi/linux/qcom-cam-req-mgr.h>

#define CAMX_ICP_DEVICE_TYPE	(MEDIA_ENT_F_OLD_BASE + 3)
#define CAMX_ICP_MAX_OUTPUTS	6
#define CAMX_ICP_FLUSH_REQ	0x108

enum camx_icp_dev_type {
	CAMX_ICP_DEV_A5 = 1,
	CAMX_ICP_DEV_IPE,
	CAMX_ICP_DEV_BPS,
	CAMX_ICP_DEV_IPE_CDM,
	CAMX_ICP_DEV_BPS_CDM,
};

struct camx_icp_dev_version {
	u32 type;
	u32 reserved;
	struct cam_hw_version version;
};

struct camx_icp_query_cap {
	struct cam_iommu_handle device_iommu;
	struct cam_iommu_handle cdm_iommu;
	struct cam_hw_version firmware;
	struct cam_hw_version api;
	u32 num_ipe;
	u32 num_bps;
	struct camx_icp_dev_version devices[CAMX_ICP_DEV_BPS_CDM];
};

struct camx_icp_resource {
	u32 format;
	u32 width;
	u32 height;
	u32 fps;
};

struct camx_icp_acquire_info {
	u32 scratch_size;
	u32 engine;
	u32 config_size;
	s32 config_handle;
	u32 secure_mode;
	s32 chain;
	struct camx_icp_resource input;
	u32 num_outputs;
	struct camx_icp_resource outputs[CAMX_ICP_MAX_OUTPUTS];
};

struct camx_icp_flush {
	u64 version;
	s32 session_handle;
	s32 device_handle;
	u32 type;
	u32 reserved;
	u64 request_id;
};

#endif
