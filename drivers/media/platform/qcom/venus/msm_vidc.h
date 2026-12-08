/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __VENUS_MSM_VIDC_H__
#define __VENUS_MSM_VIDC_H__

struct file;
struct v4l2_buffer;
struct v4l2_capability;
struct v4l2_event_subscription;
struct v4l2_fh;
struct v4l2_requestbuffers;
struct venus_inst;
struct video_device;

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
#define VIDC_MSM_FLUSH_OUTPUT		BIT(0)
#define VIDC_MSM_FLUSH_CAPTURE		BIT(1)

#define VIDC_MSM_BUF_FLAG_CODECCONFIG	0x00020000
#define VIDC_MSM_BUF_FLAG_DROP_FRAME	0x00800000
#define VIDC_MSM_BUF_FLAG_EOS		0x02000000
#define VIDC_MSM_BUF_FLAG_READONLY	0x04000000
#define VIDC_MSM_BUF_FLAG_IDRFRAME	0x80000000

int venus_msm_register_device(struct video_device *vdev, bool encoder);
void venus_msm_querycap(struct v4l2_capability *cap, bool encoder);
int venus_msm_reqbufs(struct file *file, void *fh, struct v4l2_requestbuffers *req);
int venus_msm_qbuf(struct file *file, void *fh, struct v4l2_buffer *buf);
int venus_msm_dqbuf(struct file *file, void *fh, struct v4l2_buffer *buf);
int venus_msm_subscribe(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub);
void venus_msm_event(struct venus_inst *inst, u32 type, const u32 *data, size_t size);
int venus_msm_flush(struct venus_inst *inst, u32 flags);
u32 venus_msm_pixel_format(u32 pixfmt, bool to_native);
u32 venus_msm_buffer_flags(u32 flags, u32 hfi_flags);

#endif
