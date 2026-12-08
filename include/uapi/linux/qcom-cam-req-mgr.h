/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QCOM_CAM_REQ_MGR_H
#define _UAPI_LINUX_QCOM_CAM_REQ_MGR_H

#include <linux/ioctl.h>
#include <linux/types.h>
#include <linux/videodev2.h>

#define CAM_REQ_MGR_VNODE_NAME		"cam-req-mgr-devnode"

#define CAM_HANDLE_USER_POINTER		1
#define CAM_HANDLE_MEM_HANDLE		2

struct cam_control {
	__u32 op_code;
	__u32 size;
	__u32 handle_type;
	__u32 reserved;
	__u64 handle;
};

#define VIDIOC_CAM_CONTROL \
	_IOWR('V', BASE_VIDIOC_PRIVATE, struct cam_control)

#define CAM_QUERY_CAP			0x101
#define CAM_ACQUIRE_DEV			0x102
#define CAM_START_DEV			0x103
#define CAM_STOP_DEV			0x104
#define CAM_CONFIG_DEV			0x105
#define CAM_RELEASE_DEV			0x106
#define CAM_REQ_MGR_CREATE_SESSION	0x10b
#define CAM_REQ_MGR_DESTROY_SESSION	0x10c
#define CAM_REQ_MGR_LINK		0x10d
#define CAM_REQ_MGR_UNLINK		0x10e
#define CAM_REQ_MGR_SCHED_REQ		0x10f
#define CAM_REQ_MGR_FLUSH_REQ		0x110
#define CAM_REQ_MGR_SYNC_MODE		0x111
#define CAM_REQ_MGR_ALLOC_BUF		0x112
#define CAM_REQ_MGR_MAP_BUF		0x113
#define CAM_REQ_MGR_RELEASE_BUF		0x114
#define CAM_REQ_MGR_CACHE_OPS		0x115
#define CAM_REQ_MGR_LINK_CONTROL	0x116
#define CAM_REQ_MGR_LINK_V2		0x117

#define CAM_REQ_MGR_MAX_DEVICES		128
#define CAM_REQ_MGR_MAX_CONTROL_LINKS	2
#define CAM_REQ_MGR_MAX_SYNC_LINKS	2
#define CAM_REQ_MGR_SYNC_MODE_NO_SYNC	0
#define CAM_REQ_MGR_SYNC_MODE_SYNC	1
#define CAM_REQ_MGR_LINK_ACTIVATE	0
#define CAM_REQ_MGR_LINK_DEACTIVATE	1
#define CAM_REQ_MGR_FLUSH_TYPE_ALL	0
#define CAM_REQ_MGR_FLUSH_TYPE_CANCEL_REQ	1

#define V4L_EVENT_CAM_REQ_MGR_EVENT	(V4L2_EVENT_PRIVATE_START + 0)
#define V4L_EVENT_CAM_REQ_MGR_SOF	0
#define V4L_EVENT_CAM_REQ_MGR_ERROR	1
#define V4L_EVENT_CAM_REQ_MGR_SOF_BOOT_TS	2

#define CAM_MEM_CLEAN_CACHE		1
#define CAM_MEM_INV_CACHE		2
#define CAM_MEM_CLEAN_INV_CACHE		3

#define CAM_MEM_FLAG_HW_READ_WRITE	(1U << 0)
#define CAM_MEM_FLAG_HW_READ_ONLY	(1U << 1)
#define CAM_MEM_FLAG_HW_WRITE_ONLY	(1U << 2)
#define CAM_MEM_FLAG_KMD_ACCESS		(1U << 3)
#define CAM_MEM_FLAG_UMD_ACCESS		(1U << 4)
#define CAM_MEM_FLAG_PROTECTED_MODE	(1U << 5)
#define CAM_MEM_FLAG_CMD_BUF_TYPE	(1U << 6)
#define CAM_MEM_FLAG_PIXEL_BUF_TYPE	(1U << 7)
#define CAM_MEM_FLAG_STATS_BUF_TYPE	(1U << 8)
#define CAM_MEM_FLAG_PACKET_BUF_TYPE	(1U << 9)
#define CAM_MEM_FLAG_CACHE		(1U << 10)
#define CAM_MEM_FLAG_HW_SHARED_ACCESS	(1U << 11)
#define CAM_MEM_FLAG_CDSP_OUTPUT	(1U << 12)

#define CAM_MEM_MMU_MAX_HANDLE		16

struct cam_hw_version {
	__u32 major;
	__u32 minor;
	__u32 incr;
	__u32 reserved;
};

struct cam_cpas_query_cap {
	__u32 camera_family;
	__u32 reserved;	/* Camera capabilities in the legacy ABI. */
	struct cam_hw_version camera_version;
	struct cam_hw_version cpas_version;
};

#define CAM_ISP_HW_IFE			3
#define CAM_ISP_HW_IFE_LITE		4
#define CAM_ISP_HW_MAX			5

struct cam_iommu_handle {
	__s32 non_secure;
	__s32 secure;
};

struct cam_query_cap_cmd {
	__u32 size;
	__u32 handle_type;
	__u64 caps_handle;
};

struct cam_isp_dev_cap_info {
	__u32 hw_type;
	__u32 reserved;
	struct cam_hw_version hw_version;
};

struct cam_isp_query_cap_cmd {
	struct cam_iommu_handle device_iommu;
	struct cam_iommu_handle cdm_iommu;
	__s32 num_dev;
	__u32 reserved;
	struct cam_isp_dev_cap_info dev_caps[CAM_ISP_HW_MAX];
};

struct cam_req_mgr_session_info {
	__s32 session_hdl;
	__s32 reserved;
};

/* Both legacy link versions have this layout on SM8150. */
struct cam_req_mgr_link_info {
	__s32 session_hdl;
	__u32 num_devices;
	__s32 dev_hdls[CAM_REQ_MGR_MAX_DEVICES];
	__s32 link_hdl;
};

struct cam_req_mgr_unlink_info {
	__s32 session_hdl;
	__s32 link_hdl;
};

struct cam_req_mgr_sched_request {
	__s32 session_hdl;
	__s32 link_hdl;
	__s32 bubble_enable;
	__s32 sync_mode;
	__s64 req_id;
};

struct cam_req_mgr_sync_mode {
	__s32 session_hdl;
	__s32 sync_mode;
	__s32 num_links;
	__s32 link_hdls[CAM_REQ_MGR_MAX_SYNC_LINKS];
	__s32 master_link_hdl;
	__s32 reserved;
};

struct cam_req_mgr_flush_info {
	__s32 session_hdl;
	__s32 link_hdl;
	__u32 flush_type;
	__u32 reserved;
	__s64 req_id;
};

struct cam_req_mgr_link_control {
	__s32 ops;
	__s32 session_hdl;
	__s32 num_links;
	__s32 reserved;
	__s32 link_hdls[CAM_REQ_MGR_MAX_CONTROL_LINKS];
};

struct cam_req_mgr_frame_event {
	__s32 session_hdl;
	__s32 reserved;
	__u64 request_id;
	__u64 frame_id;
	__u64 timestamp;
	__s32 link_hdl;
	__u32 sof_status;
};

#define CAM_REQ_MGR_ERROR_TYPE_REQUEST	1

struct cam_req_mgr_error_event {
	__s32 session_hdl;
	__u32 reserved;
	__u32 error_type;
	__u32 request_id;
	__s32 device_hdl;
	__s32 link_hdl;
	__u64 resource_size;
};

struct cam_release_dev_cmd {
	__s32 session_handle;
	__s32 dev_handle;
};

struct cam_start_stop_dev_cmd {
	__s32 session_handle;
	__s32 dev_handle;
};

struct cam_config_dev_cmd {
	__s32 session_handle;
	__s32 dev_handle;
	__u64 offset;
	__u64 packet_handle;
};

struct cam_mem_alloc_out_params {
	__u32 buf_handle;
	__s32 fd;
	__u64 vaddr;
};

struct cam_mem_map_out_params {
	__u32 buf_handle;
	__u32 reserved;
	__u64 vaddr;
};

struct cam_mem_mgr_alloc_cmd {
	__u64 len;
	__u64 align;
	__s32 mmu_hdls[CAM_MEM_MMU_MAX_HANDLE];
	__u32 num_hdl;
	__u32 flags;
	struct cam_mem_alloc_out_params out;
};

struct cam_mem_mgr_map_cmd {
	__s32 mmu_hdls[CAM_MEM_MMU_MAX_HANDLE];
	__u32 num_hdl;
	__u32 flags;
	__s32 fd;
	__u32 reserved;
	struct cam_mem_map_out_params out;
};

struct cam_mem_mgr_release_cmd {
	__s32 buf_handle;
	__u32 reserved;
};

struct cam_mem_cache_ops_cmd {
	__s32 buf_handle;
	__u32 mem_cache_ops;
};

#endif
