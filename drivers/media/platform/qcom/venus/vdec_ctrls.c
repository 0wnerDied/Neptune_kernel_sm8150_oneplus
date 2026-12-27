// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2012-2016, The Linux Foundation. All rights reserved.
 * Copyright (C) 2017 Linaro Ltd.
 */
#include <linux/pm_runtime.h>
#include <linux/types.h>
#include <media/v4l2-ctrls.h>

#include "core.h"
#include "helpers.h"
#include "msm_vidc.h"
#include "secure.h"
#include "vdec.h"

static int vdec_op_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct venus_inst *inst = ctrl_to_inst(ctrl);
	struct vdec_controls *ctr = &inst->controls.dec;

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_DECODER_MPEG4_DEBLOCK_FILTER:
		ctr->post_loop_deb_mode = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
	case V4L2_CID_MPEG_VIDEO_MPEG4_PROFILE:
	case V4L2_CID_MPEG_VIDEO_VP8_PROFILE:
	case V4L2_CID_MPEG_VIDEO_VP9_PROFILE:
	case VIDC_MSM_CID_HEVC_PROFILE:
	case VIDC_MSM_CID_VP9_PROFILE:
	case VIDC_MSM_CID_MPEG2_PROFILE:
		ctr->profile = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
	case V4L2_CID_MPEG_VIDEO_MPEG4_LEVEL:
	case V4L2_CID_MPEG_VIDEO_VP9_LEVEL:
	case VIDC_MSM_CID_HEVC_TIER_LEVEL:
	case VIDC_MSM_CID_VP8_PROFILE_LEVEL:
	case VIDC_MSM_CID_VP9_LEVEL:
	case VIDC_MSM_CID_MPEG2_LEVEL:
		ctr->level = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY:
		ctr->display_delay = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY_ENABLE:
		ctr->display_delay_enable = ctrl->val;
		break;
	case VIDC_MSM_CID_OUTPUT_ORDER:
		ctr->display_delay_enable = ctrl->val;
		ctr->display_delay = 0;
		break;
	case VIDC_MSM_CID_STREAM_OUTPUT_MODE: {
		guard(mutex)(&inst->lock);
		if (inst->streamon_cap && !inst->reconfig && ctr->msm_split_output != ctrl->val)
			return -EBUSY;
		ctr->msm_split_output = ctrl->val;
		break;
	}
	case VIDC_MSM_CID_PRIORITY:
	case VIDC_MSM_CID_OPERATING_RATE:
	case VIDC_MSM_CID_LOW_LATENCY:
		return venus_msm_session_control(inst, ctrl->id, ctrl->val);
	case VIDC_MSM_CID_SECURE:
		return venus_secure_enable(inst);
	case VIDC_MSM_CID_CONCEAL_COLOR_8BIT:
	case VIDC_MSM_CID_CONCEAL_COLOR_10BIT: {
		u64 y = ctrl->val & GENMASK(9, 0);
		u64 cb = (ctrl->val >> 10) & GENMASK(9, 0);
		u64 cr = (ctrl->val >> 20) & GENMASK(9, 0);

		ctr->conceal_color = y | (cb << 16) | (cr << 32);
		break;
	}
	case V4L2_CID_MPEG_VIDEO_DEC_CONCEAL_COLOR:
		ctr->conceal_color = *ctrl->p_new.p_s64;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

#define VIDC_MSM_MIN_OUTPUT_BUFS_VP9	6
#define VIDC_MSM_DEC_EXTRA_CAP_BUFS	4

static int vdec_msm_min_buffers(struct venus_inst *inst, u32 type, s32 *count)
{
	struct device *dev = inst->core->dev_dec;
	struct hfi_buffer_requirements req;
	u32 min_cnt, min_host;
	int ret;

	if (inst->state == INST_UNINIT) {
		if (type == HFI_BUFFER_INPUT) {
			*count = inst->fmt_out->pixfmt == V4L2_PIX_FMT_VP9 ?
				 VIDC_MSM_MIN_OUTPUT_BUFS_VP9 : 4;
		} else if (inst->fmt_out->pixfmt == V4L2_PIX_FMT_VP9) {
			*count = 11 + VIDC_MSM_DEC_EXTRA_CAP_BUFS;
		} else if (inst->fmt_out->pixfmt == V4L2_PIX_FMT_VP8 ||
			   inst->fmt_out->pixfmt == V4L2_PIX_FMT_MPEG2) {
			*count = 6 + VIDC_MSM_DEC_EXTRA_CAP_BUFS;
		} else {
			*count = 8 + VIDC_MSM_DEC_EXTRA_CAP_BUFS;
		}
		return 0;
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	ret = venus_helper_get_bufreq(inst, type, &req);
	pm_runtime_put_autosuspend(dev);
	if (ret)
		return ret;

	min_cnt = hfi_bufreq_get_count_min(&req, HFI_VERSION_4XX);
	min_host = hfi_bufreq_get_count_min_host(&req, HFI_VERSION_4XX);
	if (type == HFI_BUFFER_INPUT) {
		*count = max(min_host, min_cnt);
		if (inst->fmt_out->pixfmt == V4L2_PIX_FMT_VP9)
			*count = max_t(s32, *count, VIDC_MSM_MIN_OUTPUT_BUFS_VP9);
	} else {
		u32 cap_min = max(min_cnt, inst->fw_min_cnt);

		*count = min_t(s32,
			       max(min_host, cap_min + VIDC_MSM_DEC_EXTRA_CAP_BUFS),
			       VIDEO_MAX_FRAME);
	}
	return 0;
}

static int vdec_op_g_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	struct venus_inst *inst = ctrl_to_inst(ctrl);
	struct vdec_controls *ctr = &inst->controls.dec;
	struct hfi_buffer_requirements bufreq;
	enum hfi_version ver = inst->core->res->hfi_version;
	u32 profile, level;
	int ret;

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
	case V4L2_CID_MPEG_VIDEO_MPEG4_PROFILE:
	case V4L2_CID_MPEG_VIDEO_VP8_PROFILE:
	case V4L2_CID_MPEG_VIDEO_VP9_PROFILE:
	case VIDC_MSM_CID_HEVC_PROFILE:
	case VIDC_MSM_CID_VP9_PROFILE:
	case VIDC_MSM_CID_MPEG2_PROFILE:
		ret = venus_helper_get_profile_level(inst, &profile, &level);
		if (!ret) {
			if (ctrl->id == VIDC_MSM_CID_HEVC_PROFILE) {
				if (profile == V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10)
					profile = 1;
				else if (profile == V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_STILL_PICTURE)
					profile = 2;
				else
					profile = 0;
			} else if (ctrl->id == VIDC_MSM_CID_VP9_PROFILE) {
				if (profile == V4L2_MPEG_VIDEO_VP9_PROFILE_0)
					profile = 1;
				else if (profile == V4L2_MPEG_VIDEO_VP9_PROFILE_2)
					profile = 2;
				else
					profile = 0;
			} else if (ctrl->id == VIDC_MSM_CID_MPEG2_PROFILE) {
				if (profile == V4L2_MPEG_VIDEO_MPEG2_PROFILE_MAIN)
					profile = 1;
				else if (profile == V4L2_MPEG_VIDEO_MPEG2_PROFILE_HIGH)
					profile = 2;
				else
					profile = 0;
			}
			ctr->profile = profile;
		}
		ctrl->val = ctr->profile;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
	case V4L2_CID_MPEG_VIDEO_MPEG4_LEVEL:
	case V4L2_CID_MPEG_VIDEO_VP9_LEVEL:
	case VIDC_MSM_CID_HEVC_TIER_LEVEL:
	case VIDC_MSM_CID_VP9_LEVEL:
	case VIDC_MSM_CID_MPEG2_LEVEL:
		ret = venus_helper_get_profile_level(inst, &profile, &level);
		if (!ret) {
			if (ctrl->id == VIDC_MSM_CID_HEVC_TIER_LEVEL) {
				level = min_t(u32, 2 * level,
					      VIDC_MSM_HEVC_LEVEL_UNKNOWN);
			} else if (ctrl->id == VIDC_MSM_CID_VP9_LEVEL) {
				if (level <= V4L2_MPEG_VIDEO_VP9_LEVEL_5_1)
					level += 1;
				else if (level == V4L2_MPEG_VIDEO_VP9_LEVEL_6_0)
					level = 11;
				else if (level == V4L2_MPEG_VIDEO_VP9_LEVEL_6_1)
					level = 12;
				else
					level = 0;
			} else if (ctrl->id == VIDC_MSM_CID_MPEG2_LEVEL) {
				if (level == V4L2_MPEG_VIDEO_MPEG2_LEVEL_MAIN)
					level = 1;
				else if (level == V4L2_MPEG_VIDEO_MPEG2_LEVEL_HIGH ||
					 level == V4L2_MPEG_VIDEO_MPEG2_LEVEL_HIGH_1440)
					level = 2;
				else
					level = 0;
			}
			ctr->level = level;
		}
		ctrl->val = ctr->level;
		break;
	case V4L2_CID_MPEG_VIDEO_DECODER_MPEG4_DEBLOCK_FILTER:
		ctrl->val = ctr->post_loop_deb_mode;
		break;
	case V4L2_CID_MIN_BUFFERS_FOR_CAPTURE:
		if (inst->core->msm_vidc)
			return vdec_msm_min_buffers(inst, inst->opb_buftype, &ctrl->val);
		ret = venus_helper_get_bufreq(inst, HFI_BUFFER_OUTPUT, &bufreq);
		if (!ret)
			ctrl->val = hfi_bufreq_get_count_min(&bufreq, ver);
		break;
	case V4L2_CID_MIN_BUFFERS_FOR_OUTPUT:
		if (inst->core->msm_vidc)
			return vdec_msm_min_buffers(inst, HFI_BUFFER_INPUT, &ctrl->val);
		ret = venus_helper_get_bufreq(inst, HFI_BUFFER_INPUT, &bufreq);
		if (!ret)
			ctrl->val = hfi_bufreq_get_count_min(&bufreq, ver);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct v4l2_ctrl_ops vdec_ctrl_ops = {
	.s_ctrl = vdec_op_s_ctrl,
	.g_volatile_ctrl = vdec_op_g_volatile_ctrl,
};

static void vdec_msm_ctrl_init(struct venus_inst *inst)
{
	static const char * const output_order[] = { "Display Order", "Decode Order", NULL };
	static const char * const vp9_profile[] = { "Unused", "0", "2_10", NULL };
	static const char * const vp9_level[] = {
		"Unused", "1.0", "1.1", "2.0", "2.1", "3.0", "3.1",
		"4.0", "4.1", "5.0", "5.1", "6.0", "6.1", NULL
	};
	static const char * const mpeg2_profile[] = { "Simple", "Main", "High", NULL };
	static const char * const mpeg2_level[] = { "0", "1", "2", "3", NULL };
	static const struct v4l2_ctrl_config controls[] = {
		{ .id = VIDC_MSM_CID_OUTPUT_ORDER, .name = "Output Order",
		  .type = V4L2_CTRL_TYPE_MENU, .max = 1, .qmenu = output_order },
		VIDC_MSM_CTRL(VIDC_MSM_CID_STREAM_OUTPUT_MODE, "Video decoder multi stream",
			      V4L2_CTRL_TYPE_BOOLEAN, 0, 1, 0),
		VIDC_MSM_CTRL(VIDC_MSM_CID_PRIORITY, "Session Priority",
			      V4L2_CTRL_TYPE_BOOLEAN, 0, 1, 0),
		VIDC_MSM_CTRL(VIDC_MSM_CID_OPERATING_RATE, "Set Decoder Operating rate",
			      V4L2_CTRL_TYPE_INTEGER, 0, INT_MAX, 0),
		VIDC_MSM_CTRL(VIDC_MSM_CID_LOW_LATENCY, "Low Latency Mode",
			      V4L2_CTRL_TYPE_BOOLEAN, 0, 1, 0),
		VIDC_MSM_CTRL(VIDC_MSM_CID_CONCEAL_COLOR_8BIT, "Picture concealed color 8bit",
			      V4L2_CTRL_TYPE_INTEGER, 0, 0xff3fcff, 0x8020010),
		VIDC_MSM_CTRL(VIDC_MSM_CID_CONCEAL_COLOR_10BIT, "Picture concealed color 10bit",
			      V4L2_CTRL_TYPE_INTEGER, 0, 0x3fffffff, 0x8020010),
		{ .id = VIDC_MSM_CID_HEVC_PROFILE, .name = "HEVC Profile",
		  .type = V4L2_CTRL_TYPE_MENU, .max = 2,
		  .qmenu = venus_msm_hevc_profile_menu,
		  .flags = V4L2_CTRL_FLAG_VOLATILE },
		{ .id = VIDC_MSM_CID_HEVC_TIER_LEVEL, .name = "HEVC Tier and Level",
		  .type = V4L2_CTRL_TYPE_MENU, .max = VIDC_MSM_HEVC_LEVEL_UNKNOWN,
		  .def = VIDC_MSM_HEVC_LEVEL_UNKNOWN,
		  .qmenu = venus_msm_hevc_level_menu,
		  .flags = V4L2_CTRL_FLAG_VOLATILE },
		VIDC_MSM_CTRL(VIDC_MSM_CID_VP8_PROFILE_LEVEL, "VP8 Profile Level",
			      V4L2_CTRL_TYPE_INTEGER, 0, 4, 0),
		{ .id = VIDC_MSM_CID_VP9_PROFILE, .name = "VP9 Profile",
		  .type = V4L2_CTRL_TYPE_MENU, .max = 2, .def = 1,
		  .qmenu = vp9_profile, .flags = V4L2_CTRL_FLAG_VOLATILE },
		{ .id = VIDC_MSM_CID_VP9_LEVEL, .name = "VP9 Level",
		  .type = V4L2_CTRL_TYPE_MENU, .max = 12, .def = 12,
		  .qmenu = vp9_level, .flags = V4L2_CTRL_FLAG_VOLATILE },
		{ .id = VIDC_MSM_CID_MPEG2_PROFILE, .name = "MPEG2 Profile",
		  .type = V4L2_CTRL_TYPE_MENU, .max = 2,
		  .qmenu = mpeg2_profile, .flags = V4L2_CTRL_FLAG_VOLATILE },
		{ .id = VIDC_MSM_CID_MPEG2_LEVEL, .name = "MPEG2 Level",
		  .type = V4L2_CTRL_TYPE_MENU, .max = 3,
		  .qmenu = mpeg2_level, .flags = V4L2_CTRL_FLAG_VOLATILE },
		{ .id = VIDC_MSM_CID_SECURE, .name = "Secure Mode",
		  .type = V4L2_CTRL_TYPE_BUTTON },
	};
	struct v4l2_ctrl *ctrl;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(controls); i++) {
		struct v4l2_ctrl_config config = controls[i];

		config.ops = &vdec_ctrl_ops;
		v4l2_ctrl_new_custom(&inst->ctrl_handler, &config, NULL);
	}

	ctrl = v4l2_ctrl_new_std(&inst->ctrl_handler, &vdec_ctrl_ops,
				V4L2_CID_MIN_BUFFERS_FOR_OUTPUT, 1, VIDEO_MAX_FRAME, 1, 4);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;
}

int vdec_ctrl_init(struct venus_inst *inst)
{
	struct v4l2_ctrl *ctrl;
	int ret;

	ret = v4l2_ctrl_handler_init(&inst->ctrl_handler, 32);
	if (ret)
		return ret;

	ctrl = v4l2_ctrl_new_std_menu(&inst->ctrl_handler, &vdec_ctrl_ops,
		V4L2_CID_MPEG_VIDEO_MPEG4_PROFILE,
		V4L2_MPEG_VIDEO_MPEG4_PROFILE_ADVANCED_CODING_EFFICIENCY,
		~((1 << V4L2_MPEG_VIDEO_MPEG4_PROFILE_SIMPLE) |
		  (1 << V4L2_MPEG_VIDEO_MPEG4_PROFILE_ADVANCED_SIMPLE)),
		V4L2_MPEG_VIDEO_MPEG4_PROFILE_SIMPLE);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	ctrl = v4l2_ctrl_new_std_menu(&inst->ctrl_handler, &vdec_ctrl_ops,
				      V4L2_CID_MPEG_VIDEO_MPEG4_LEVEL,
				      V4L2_MPEG_VIDEO_MPEG4_LEVEL_5,
				      0, V4L2_MPEG_VIDEO_MPEG4_LEVEL_0);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	ctrl = v4l2_ctrl_new_std_menu(&inst->ctrl_handler, &vdec_ctrl_ops,
		V4L2_CID_MPEG_VIDEO_H264_PROFILE,
		V4L2_MPEG_VIDEO_H264_PROFILE_MULTIVIEW_HIGH,
		~((1 << V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
		  (1 << V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE) |
		  (1 << V4L2_MPEG_VIDEO_H264_PROFILE_MAIN) |
		  (1 << V4L2_MPEG_VIDEO_H264_PROFILE_HIGH) |
		  (1 << V4L2_MPEG_VIDEO_H264_PROFILE_STEREO_HIGH) |
		  (1 << V4L2_MPEG_VIDEO_H264_PROFILE_MULTIVIEW_HIGH)),
		V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	ctrl = v4l2_ctrl_new_std_menu(&inst->ctrl_handler, &vdec_ctrl_ops,
				      V4L2_CID_MPEG_VIDEO_H264_LEVEL,
				      V4L2_MPEG_VIDEO_H264_LEVEL_5_1,
				      0, V4L2_MPEG_VIDEO_H264_LEVEL_1_0);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	ctrl = v4l2_ctrl_new_std_menu(&inst->ctrl_handler, &vdec_ctrl_ops,
				      V4L2_CID_MPEG_VIDEO_VP8_PROFILE,
				      V4L2_MPEG_VIDEO_VP8_PROFILE_3,
				      0, V4L2_MPEG_VIDEO_VP8_PROFILE_0);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	ctrl = v4l2_ctrl_new_std_menu(&inst->ctrl_handler, &vdec_ctrl_ops,
				      V4L2_CID_MPEG_VIDEO_VP9_PROFILE,
				      V4L2_MPEG_VIDEO_VP9_PROFILE_3,
				      0, V4L2_MPEG_VIDEO_VP9_PROFILE_0);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	ctrl = v4l2_ctrl_new_std_menu(&inst->ctrl_handler, &vdec_ctrl_ops,
				      V4L2_CID_MPEG_VIDEO_VP9_LEVEL,
				      V4L2_MPEG_VIDEO_VP9_LEVEL_6_2,
				      0, V4L2_MPEG_VIDEO_VP9_LEVEL_1_0);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	v4l2_ctrl_new_std(&inst->ctrl_handler, &vdec_ctrl_ops,
		V4L2_CID_MPEG_VIDEO_DECODER_MPEG4_DEBLOCK_FILTER, 0, 1, 1, 0);

	ctrl = v4l2_ctrl_new_std(&inst->ctrl_handler, &vdec_ctrl_ops,
		V4L2_CID_MIN_BUFFERS_FOR_CAPTURE, 1, 32, 1, 1);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;

	v4l2_ctrl_new_std(&inst->ctrl_handler, &vdec_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY,
			  0, 16383, 1, 0);

	v4l2_ctrl_new_std(&inst->ctrl_handler, &vdec_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY_ENABLE,
			  0, 1, 1, 0);

	v4l2_ctrl_new_std(&inst->ctrl_handler, &vdec_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_DEC_CONCEAL_COLOR, 0,
			  0xffffffffffffLL, 1, 0x8000800010LL);

	if (inst->core->msm_vidc)
		vdec_msm_ctrl_init(inst);

	ret = inst->ctrl_handler.error;
	if (ret) {
		v4l2_ctrl_handler_free(&inst->ctrl_handler);
		return ret;
	}

	return 0;
}
