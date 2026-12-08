/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QCOM_CAM_SENSOR_H
#define _UAPI_LINUX_QCOM_CAM_SENSOR_H

#include <linux/qcom-cam-req-mgr.h>
#include <linux/types.h>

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

struct cam_eeprom_query_cap {
	__u32 slot_info;
	__u16 eeprom_kernel_probe;
	__u16 reserved;
};

struct cam_actuator_query_cap {
	__u32 slot_info;
	__u32 reserved;
};

struct cam_csiphy_query_cap {
	__u32 slot_info;
	__u32 version;
	__u32 clk_lane;
	__u32 reserved;
};

struct cam_csiphy_acquire_dev_info {
	__u32 combo_mode;
	__u32 reserved;
};

struct cam_csiphy_info {
	__u16 lane_mask;
	__u16 lane_assign;
	__u8 csiphy_3phase;
	__u8 combo_mode;
	__u8 lane_cnt;
	__u8 secure_mode;
	__u64 settle_time;
	__u64 data_rate;
};

struct cam_ois_query_cap {
	__u32 slot_info;
	__u16 reserved;
} __attribute__((packed));

#endif
