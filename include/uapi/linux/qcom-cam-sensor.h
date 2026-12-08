/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QCOM_CAM_SENSOR_H
#define _UAPI_LINUX_QCOM_CAM_SENSOR_H

#include <linux/qcom-cam-req-mgr.h>
#include <linux/types.h>

#define CAM_ACQUIRE_DEV		0x102
#define CAM_RELEASE_DEV		0x106
#define CAM_SENSOR_PROBE_CMD	0x10a

struct cam_sensor_query_cap {
	__u32 slot_info;
	__u32 secure_camera;
	__u32 pos_pitch;
	__u32 pos_roll;
	__u32 pos_yaw;
	__u32 actuator_slot_id;
	__u32 eeprom_slot_id;
	__u32 ois_slot_id;
	__u32 flash_slot_id;
	__u32 csiphy_slot_id;
	__u32 ir_led_slot_id;
};

struct cam_sensor_acquire_dev {
	__s32 session_handle;
	__s32 device_handle;
	__u32 handle_type;
	__u32 reserved;
	__u64 info_handle;
};

struct cam_release_dev_cmd {
	__s32 session_handle;
	__s32 dev_handle;
};

#endif
