/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __VENUS_MSM_VIDC_H__
#define __VENUS_MSM_VIDC_H__

#include <linux/types.h>

struct file;
struct poll_table_struct;
struct v4l2_buffer;
struct v4l2_capability;
struct v4l2_event_subscription;
struct v4l2_fh;
struct v4l2_fmtdesc;
struct v4l2_pix_format_mplane;
struct v4l2_requestbuffers;
struct venus_inst;
struct video_device;
struct vb2_buffer;
struct vb2_mem_ops;
struct vb2_queue;
struct vb2_v4l2_buffer;

#define VIDC_MSM_EVENT_BASE		(V4L2_EVENT_PRIVATE_START + 0x1000)
#define VIDC_MSM_EVENT_FLUSH_DONE	(VIDC_MSM_EVENT_BASE + 1)
#define VIDC_MSM_EVENT_SETTINGS_OK	(VIDC_MSM_EVENT_BASE + 2)
#define VIDC_MSM_EVENT_SETTINGS_CHANGE	(VIDC_MSM_EVENT_BASE + 3)
#define VIDC_MSM_EVENT_SYS_ERROR		(VIDC_MSM_EVENT_BASE + 5)
#define VIDC_MSM_EVENT_RELEASE_BUFFER	(VIDC_MSM_EVENT_BASE + 6)
#define VIDC_MSM_EVENT_RELEASE_UNQUEUED	(VIDC_MSM_EVENT_BASE + 7)
#define VIDC_MSM_EVENT_OVERLOAD		(VIDC_MSM_EVENT_BASE + 8)
#define VIDC_MSM_EVENT_UNSUPPORTED	(VIDC_MSM_EVENT_BASE + 10)

#define VIDC_MSM_CMD_FLUSH		4
#define VIDC_MSM_CMD_SESSION_CONTINUE	5
#define VIDC_MSM_CMD_RECONFIG_HINT	6
#define VIDC_MSM_FLUSH_OUTPUT		BIT(0)
#define VIDC_MSM_FLUSH_CAPTURE		BIT(1)

#define VIDC_MSM_BUF_FLAG_CODECCONFIG	0x00020000
#define VIDC_MSM_BUF_FLAG_ENDOFSUBFRAME	0x00000080
#define VIDC_MSM_BUF_FLAG_DATACORRUPT	0x00400000
#define VIDC_MSM_BUF_FLAG_DROP_FRAME	0x00800000
#define VIDC_MSM_BUF_FLAG_EOS		0x02000000
#define VIDC_MSM_BUF_FLAG_READONLY	0x04000000
#define VIDC_MSM_BUF_FLAG_IDRFRAME	0x80000000
#define VIDC_MSM_BUF_FLAG_EXT_MASK	(0xffff0000U | 0x00000280U)

#define VIDC_MSM_CID_BASE		(V4L2_CTRL_CLASS_CODEC | 0x2000)
#define VIDC_MSM_CID_NAL_FORMAT		(VIDC_MSM_CID_BASE + 2)
#define VIDC_MSM_CID_OUTPUT_ORDER	(VIDC_MSM_CID_BASE + 3)
#define VIDC_MSM_CID_IDR_PERIOD		(VIDC_MSM_CID_BASE + 5)
#define VIDC_MSM_CID_P_FRAMES		(VIDC_MSM_CID_BASE + 6)
#define VIDC_MSM_CID_B_FRAMES		(VIDC_MSM_CID_BASE + 7)
#define VIDC_MSM_CID_REQUEST_IFRAME	(VIDC_MSM_CID_BASE + 8)
#define VIDC_MSM_CID_AUD		(VIDC_MSM_CID_BASE + 14)
#define VIDC_MSM_CID_SECURE		(VIDC_MSM_CID_BASE + 16)
#define VIDC_MSM_CID_VUI_TIMING		(VIDC_MSM_CID_BASE + 19)
#define VIDC_MSM_CID_VP8_PROFILE_LEVEL	(VIDC_MSM_CID_BASE + 20)
#define VIDC_MSM_CID_STREAM_OUTPUT_MODE	(VIDC_MSM_CID_BASE + 22)
#define VIDC_MSM_CID_MPEG2_LEVEL	(VIDC_MSM_CID_BASE + 23)
#define VIDC_MSM_CID_MPEG2_PROFILE	(VIDC_MSM_CID_BASE + 24)
#define VIDC_MSM_CID_HIER_P_NUM_LAYERS	(VIDC_MSM_CID_BASE + 30)
#define VIDC_MSM_CID_HEVC_PROFILE	(VIDC_MSM_CID_BASE + 40)
#define VIDC_MSM_CID_HEVC_TIER_LEVEL	(VIDC_MSM_CID_BASE + 41)
#define VIDC_MSM_CID_HIER_B_NUM_LAYERS	(VIDC_MSM_CID_BASE + 42)
#define VIDC_MSM_CID_HYBRID_HIERP_MODE	(VIDC_MSM_CID_BASE + 43)
#define VIDC_MSM_CID_MAX_HIERP_LAYERS	(VIDC_MSM_CID_BASE + 46)
#define VIDC_MSM_CID_PRIORITY		(VIDC_MSM_CID_BASE + 52)
#define VIDC_MSM_CID_OPERATING_RATE	(VIDC_MSM_CID_BASE + 53)
#define VIDC_MSM_CID_LOW_LATENCY		(VIDC_MSM_CID_BASE + 56)
#define VIDC_MSM_CID_BLUR_WIDTH		(VIDC_MSM_CID_BASE + 57)
#define VIDC_MSM_CID_BLUR_HEIGHT		(VIDC_MSM_CID_BASE + 58)
#define VIDC_MSM_CID_H264_TRANSFORM_8X8	(VIDC_MSM_CID_BASE + 59)
#define VIDC_MSM_CID_COLOR_SPACE		(VIDC_MSM_CID_BASE + 60)
#define VIDC_MSM_CID_FULL_RANGE		(VIDC_MSM_CID_BASE + 61)
#define VIDC_MSM_CID_TRANSFER_CHARS	(VIDC_MSM_CID_BASE + 62)
#define VIDC_MSM_CID_MATRIX_COEFFS	(VIDC_MSM_CID_BASE + 63)
#define VIDC_MSM_CID_VP9_PROFILE	(VIDC_MSM_CID_BASE + 66)
#define VIDC_MSM_CID_VP9_LEVEL		(VIDC_MSM_CID_BASE + 67)
#define VIDC_MSM_CID_COLOR_SPACE_CAPS	(VIDC_MSM_CID_BASE + 68)
#define VIDC_MSM_CID_ROTATION_CAPS	(VIDC_MSM_CID_BASE + 69)
#define VIDC_MSM_CID_CONCEAL_COLOR_8BIT	(VIDC_MSM_CID_BASE + 109)
#define VIDC_MSM_CID_CONCEAL_COLOR_10BIT	(VIDC_MSM_CID_BASE + 110)
#define VIDC_MSM_CID_BITRATE_SAVINGS	(VIDC_MSM_CID_BASE + 131)

#define VIDC_MSM_HEVC_LEVEL_UNKNOWN	26
#define VIDC_MSM_H264_LEVEL_UNKNOWN	18

#define VIDC_MSM_CTRL(_id, _name, _type, _min, _max, _def) \
	{ .id = _id, .name = _name, .type = _type, .min = _min, \
	  .max = _max, .def = _def, .step = 1 }

int venus_msm_register_device(struct video_device *vdev, bool encoder);
void venus_msm_querycap(struct v4l2_capability *cap, bool encoder);
int venus_msm_reqbufs(struct file *file, void *fh, struct v4l2_requestbuffers *req);
int venus_msm_prepare_format(struct file *file, struct vb2_queue *q,
			     unsigned int *restore_count);
int venus_msm_restore_format(struct file *file, void *fh, struct vb2_queue *q,
			     unsigned int count);
int venus_msm_qbuf(struct file *file, void *fh, struct v4l2_buffer *buf);
int venus_msm_dqbuf(struct file *file, void *fh, struct v4l2_buffer *buf);
int venus_msm_subscribe(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub);
void venus_msm_event(struct venus_inst *inst, u32 type, const u32 *data, size_t size);
int venus_msm_flush(struct venus_inst *inst, u32 flags);
u32 venus_msm_pixel_format(u32 pixfmt, bool to_native);
void venus_msm_enum_format(struct v4l2_fmtdesc *f);
void venus_msm_raw_layout(struct v4l2_pix_format_mplane *pixmp);
u32 venus_msm_buffer_flags(u32 flags, u32 hfi_flags);
int venus_msm_session_properties(struct venus_inst *inst);
int venus_msm_session_control(struct venus_inst *inst, u32 id, u32 value);
extern const char * const venus_msm_hevc_profile_menu[];
extern const char * const venus_msm_hevc_level_menu[];

long venus_msm_queryctrl(struct venus_inst *inst, void __user *arg);
__poll_t venus_msm_poll(struct file *file, struct poll_table_struct *wait);

extern const struct vb2_mem_ops venus_msm_cap_memops;

bool venus_msm_cap_active(const struct venus_inst *inst);
bool venus_msm_cap_take_fresh_sync(struct vb2_buffer *vb);
void venus_msm_cap_acquire_ref(struct venus_inst *inst,
			       struct vb2_v4l2_buffer *vbuf);
bool venus_msm_cap_is_rbr_pending(struct venus_inst *inst,
				  struct vb2_v4l2_buffer *vbuf);
void venus_msm_cap_release_ref(struct venus_inst *inst, u32 addr);
void venus_msm_cap_reap(struct venus_inst *inst);
void venus_msm_cap_clear_rbr(struct venus_inst *inst);
void venus_msm_cap_destroy(struct venus_inst *inst);

#endif
