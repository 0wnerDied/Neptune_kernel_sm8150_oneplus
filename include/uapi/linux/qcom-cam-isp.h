/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_QCOM_CAM_ISP_H
#define _UAPI_LINUX_QCOM_CAM_ISP_H

#include <linux/qcom-cam-req-mgr.h>

#define CAM_API_COMPAT_CONSTANT		0xfefefefe
#define CAM_ACQUIRE_HW			0x151
#define CAM_RELEASE_HW			0x152
#define CAM_ACQUIRE_HW_STRUCT_VERSION_1	1
#define CAM_RELEASE_HW_STRUCT_VERSION_1	1

#define CAM_ISP_ACQUIRE_COMMON_VER0	0x1000
#define CAM_ISP_ACQUIRE_INPUT_VER0	0x2000
#define CAM_ISP_IFE_OUT_RES_FULL		0x3000
#define CAM_ISP_IFE_OUT_RES_DS4		0x3001
#define CAM_ISP_IFE_OUT_RES_DS16		0x3002
#define CAM_ISP_IFE_OUT_RES_RAW_DUMP	0x3003
#define CAM_ISP_IFE_OUT_RES_FD		0x3004
#define CAM_ISP_IFE_OUT_RES_RDI_0	0x3006
#define CAM_ISP_IFE_OUT_RES_RDI_1	0x3007
#define CAM_ISP_IFE_OUT_RES_RDI_2	0x3008
#define CAM_ISP_IFE_OUT_RES_STATS_HDR_BE	0x300a
#define CAM_ISP_IFE_OUT_RES_STATS_HDR_BHIST 0x300b
#define CAM_ISP_IFE_OUT_RES_STATS_TL_BG	0x300c
#define CAM_ISP_IFE_OUT_RES_STATS_BF	0x300d
#define CAM_ISP_IFE_OUT_RES_STATS_AWB_BG	0x300e
#define CAM_ISP_IFE_OUT_RES_STATS_BHIST	0x300f
#define CAM_ISP_IFE_OUT_RES_STATS_RS	0x3010
#define CAM_ISP_IFE_OUT_RES_STATS_CS	0x3011
#define CAM_ISP_IFE_OUT_RES_STATS_IHIST	0x3012
#define CAM_ISP_IFE_OUT_RES_FULL_DISP	0x3013
#define CAM_ISP_IFE_OUT_RES_DS4_DISP	0x3014
#define CAM_ISP_IFE_OUT_RES_DS16_DISP	0x3015
#define CAM_ISP_IFE_IN_RES_PHY_0		0x4001
#define CAM_ISP_IFE_IN_RES_PHY_1		0x4002
#define CAM_ISP_IFE_IN_RES_PHY_2		0x4003
#define CAM_ISP_IFE_IN_RES_PHY_3		0x4004
#define CAM_ISP_LANE_TYPE_DPHY		0
#define CAM_ISP_LANE_TYPE_CPHY		1
#define CAM_ISP_RES_USAGE_SINGLE	0
#define CAM_ISP_RES_USAGE_DUAL		1
#define CAM_FORMAT_MIPI_RAW_10		3
#define CAM_FORMAT_PLAIN8		12
#define CAM_FORMAT_PLAIN16_10		14
#define CAM_FORMAT_PLAIN16_16		17
#define CAM_FORMAT_PLAIN64		19
#define CAM_FORMAT_PLAIN128		20
#define CAM_FORMAT_NV21			31
#define CAM_FORMAT_NV12			32
#define CAM_FORMAT_PD10			36
#define CAM_FORMAT_UBWC_NV12		37
#define CAM_FORMAT_UBWC_NV12_4R		38
#define CAM_FORMAT_UBWC_TP10		39
#define CAM_FORMAT_Y_ONLY		45

#define CAM_ISP_PATTERN_BAYER_RGRGRG	0
#define CAM_ISP_PATTERN_BAYER_GRGRGR	1
#define CAM_ISP_PATTERN_BAYER_BGBGBG	2
#define CAM_ISP_PATTERN_BAYER_GBGBGB	3

struct cam_acquire_dev_cmd {
	__s32 session_handle;
	__s32 dev_handle;
	__u32 handle_type;
	__u32 num_resources;
	__u64 resource_hdl;
};

struct cam_acquire_hw_cmd_v1 {
	__u32 struct_version;
	__u32 reserved;
	__s32 session_handle;
	__s32 dev_handle;
	__u32 handle_type;
	__u32 data_size;
	__u64 resource_hdl;
};

struct cam_release_hw_cmd_v1 {
	__u32 struct_version;
	__u32 reserved;
	__s32 session_handle;
	__s32 dev_handle;
};

struct cam_isp_acquire_hw_info {
	__u16 common_info_version;
	__u16 common_info_size;
	__u32 common_info_offset;
	__u32 num_inputs;
	__u32 input_info_version;
	__u32 input_info_size;
	__u32 input_info_offset;
	__u64 data;
};

struct cam_isp_out_port_info {
	__u32 res_type;
	__u32 format;
	__u32 width;
	__u32 height;
	__u32 comp_grp_id;
	__u32 split_point;
	__u32 secure_mode;
	__u32 reserved;
};

struct cam_isp_in_port_info {
	__u32 res_type;
	__u32 lane_type;
	__u32 lane_num;
	__u32 lane_cfg;
	__u32 vc;
	__u32 dt;
	__u32 format;
	__u32 test_pattern;
	__u32 usage_type;
	__u32 left_start;
	__u32 left_stop;
	__u32 left_width;
	__u32 right_start;
	__u32 right_stop;
	__u32 right_width;
	__u32 line_start;
	__u32 line_stop;
	__u32 height;
	__u32 pixel_clk;
	__u32 batch_size;
	__u32 dsp_mode;
	__u32 hbi_cnt;
	__u32 reserved;
	__u32 num_out_res;
	struct cam_isp_out_port_info data[1];
};

struct cam_isp_dual_stripe_config {
	__u32 offset;
	__u32 width;
	__u32 tileconfig;
	__u32 port_id;
};

struct cam_isp_dual_config {
	__u32 num_ports;
	__u32 reserved;
	__u32 split_point;
	__u32 right_padding;
	__u32 left_padding;
	__u32 split_reserved;
	struct cam_isp_dual_stripe_config stripes[];
};

#endif
