/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QCOM_CAM_SYNC_H
#define _UAPI_LINUX_QCOM_CAM_SYNC_H

#include <linux/ioctl.h>
#include <linux/types.h>
#include <linux/videodev2.h>

#define CAM_SYNC_DEVICE_NAME		 "cam_sync_device"
#define CAM_SYNC_V4L_EVENT		 V4L2_EVENT_PRIVATE_START
#define CAM_SYNC_V4L_EVENT_ID_CB_TRIG	 0
#define CAM_SYNC_USER_PAYLOAD_SIZE	 2

#define CAM_SYNC_STATE_SIGNALED_SUCCESS	 2
#define CAM_SYNC_STATE_SIGNALED_ERROR	 3

struct cam_sync_ev_header {
	__s32 sync_obj;
	__s32 status;
};

struct cam_sync_info {
	char name[64];
	__s32 sync_obj;
};

struct cam_sync_signal {
	__s32 sync_obj;
	__u32 sync_state;
};

struct cam_sync_merge {
	__u64 sync_objs;
	__u32 num_objs;
	__s32 merged;
};

struct cam_sync_userpayload_info {
	__s32 sync_obj;
	__u32 reserved;
	__u64 payload[CAM_SYNC_USER_PAYLOAD_SIZE];
};

struct cam_sync_wait {
	__s32 sync_obj;
	__u32 reserved;
	__u64 timeout_ms;
};

struct cam_private_ioctl_arg {
	__u32 id;
	__u32 size;
	__u32 result;
	__u32 reserved;
	__u64 ioctl_ptr;
};

#define CAM_PRIVATE_IOCTL_CMD \
	_IOWR('V', BASE_VIDIOC_PRIVATE, struct cam_private_ioctl_arg)

#define CAM_SYNC_CREATE			 0
#define CAM_SYNC_DESTROY		 1
#define CAM_SYNC_SIGNAL			 2
#define CAM_SYNC_MERGE			 3
#define CAM_SYNC_REGISTER_PAYLOAD	 4
#define CAM_SYNC_DEREGISTER_PAYLOAD	 5
#define CAM_SYNC_WAIT			 6

#endif
