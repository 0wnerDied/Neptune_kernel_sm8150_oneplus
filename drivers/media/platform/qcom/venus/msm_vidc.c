// SPDX-License-Identifier: GPL-2.0-only

#include <linux/dma-buf.h>
#include <linux/math.h>
#include <linux/overflow.h>
#include <linux/pm_runtime.h>
#include <linux/version.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>

#include "core.h"
#include "msm_vidc.h"

#define VIDC_MSM_PIX_FMT_NV12_UBWC	v4l2_fourcc('Q', '1', '2', '8')
#define VIDC_MSM_PIX_FMT_TP10_UBWC	v4l2_fourcc('Q', '1', '2', 'A')
#define VIDC_MSM_PIX_FMT_P010		v4l2_fourcc('Q', 'P', '1', '0')

static ssize_t link_name_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	return sysfs_emit(buf, "%s", to_video_device(dev)->name);
}
static DEVICE_ATTR_RO(link_name);

static struct attribute *venus_msm_attrs[] = {
	&dev_attr_link_name.attr,
	NULL,
};
ATTRIBUTE_GROUPS(venus_msm);

int venus_msm_register_device(struct video_device *vdev, bool encoder)
{
	strscpy(vdev->name, encoder ? "venus_enc" : "venus_dec", sizeof(vdev->name));
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE_MPLANE |
			    V4L2_CAP_VIDEO_OUTPUT_MPLANE | V4L2_CAP_STREAMING;
	vdev->dev.groups = venus_msm_groups;

	return video_register_device(vdev, VFL_TYPE_VIDEO, encoder ? 33 : 32);
}
EXPORT_SYMBOL_GPL(venus_msm_register_device);

void venus_msm_querycap(struct v4l2_capability *cap, bool encoder)
{
	strscpy(cap->driver, "msm_vidc_driver", sizeof(cap->driver));
	strscpy(cap->card, encoder ? "msm_vidc_venc" : "msm_vidc_vdec", sizeof(cap->card));
	cap->version = KERNEL_VERSION(0, 0, 1);
	cap->bus_info[0] = '\0';
}
EXPORT_SYMBOL_GPL(venus_msm_querycap);

int venus_msm_reqbufs(struct file *file, void *fh, struct v4l2_requestbuffers *req)
{
	struct venus_inst *inst = to_inst(file);
	u32 memory = req->memory;
	int ret;

	if (inst->core->msm_vidc && memory == V4L2_MEMORY_USERPTR)
		req->memory = V4L2_MEMORY_DMABUF;
	ret = v4l2_m2m_ioctl_reqbufs(file, fh, req);
	req->memory = memory;
	return ret;
}
EXPORT_SYMBOL_GPL(venus_msm_reqbufs);

int venus_msm_prepare_format(struct file *file, struct vb2_queue *q)
{
	struct venus_inst *inst = to_inst(file);
	struct v4l2_requestbuffers release = {
		.type = q->type,
		.memory = V4L2_MEMORY_DMABUF,
	};
	struct device *dev = inst->core->dev;
	unsigned int i;
	int ret;

	if (!inst->core->msm_vidc)
		return vb2_is_busy(q) ? -EBUSY : 0;

	if (vb2_is_streaming(q) || q->queued_count)
		return -EBUSY;

	if (vb2_is_busy(q)) {
		if (q->memory != V4L2_MEMORY_DMABUF)
			return -EBUSY;

		for (i = 0; i < q->max_num_buffers; i++) {
			struct vb2_buffer *vb = vb2_get_buffer(q, i);

			if (vb && (vb->prepared || vb->planes[0].dbuf))
				return -EBUSY;
		}
	}

	/* OMX reserves empty slots before deciding on the final format. */
	if (inst->state == INST_INIT) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret)
			return ret;

		mutex_lock(&inst->lock);
		ret = hfi_session_deinit(inst);
		mutex_unlock(&inst->lock);
		pm_runtime_put_autosuspend(dev);
		if (ret)
			return ret;
	}

	if (vb2_is_busy(q))
		return v4l2_m2m_ioctl_reqbufs(file, NULL, &release);

	return 0;
}
EXPORT_SYMBOL_GPL(venus_msm_prepare_format);

static int venus_msm_capture_ref(struct venus_inst *inst, unsigned int index,
				 const struct v4l2_plane *plane)
{
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(inst->m2m_ctx);
	struct vb2_buffer *vb = vb2_get_buffer(q, index);
	struct venus_buffer *buffer;
	struct dma_buf *dmabuf;
	size_t length;
	int ret = 0;

	if (!vb || !vb->planes[0].dbuf)
		return 0;

	buffer = to_venus_buffer(to_vb2_v4l2_buffer(vb));
	if (!(READ_ONCE(buffer->flags) & HFI_BUFFERFLAG_READONLY))
		return 0;

	dmabuf = dma_buf_get(plane->m.fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	length = plane->length ?: dmabuf->size;
	if (dmabuf != vb->planes[0].dbuf || length != vb->planes[0].length)
		ret = -EBUSY;
	dma_buf_put(dmabuf);

	return ret;
}

int venus_msm_qbuf(struct file *file, void *fh, struct v4l2_buffer *buf)
{
	struct venus_inst *inst = to_inst(file);
	struct v4l2_plane planes[VIDEO_MAX_PLANES];
	struct v4l2_plane *user_planes = buf->m.planes;
	unsigned int i;
	int ret;

	if (!inst->core->msm_vidc || buf->memory != V4L2_MEMORY_USERPTR)
		return v4l2_m2m_ioctl_qbuf(file, fh, buf);

	if (!V4L2_TYPE_IS_MULTIPLANAR(buf->type) || !user_planes ||
	    !buf->length || buf->length > ARRAY_SIZE(planes))
		return -EINVAL;

	memcpy(planes, user_planes, buf->length * sizeof(*planes));
	for (i = 0; i < buf->length; i++) {
		struct v4l2_plane *plane = &planes[i];

		plane->m.fd = plane->reserved[0];
		plane->data_offset = plane->reserved[1];
		if (!V4L2_TYPE_IS_OUTPUT(buf->type) && plane->data_offset)
			return -EINVAL;
		if (check_add_overflow(plane->bytesused, plane->data_offset,
				       &plane->bytesused) || plane->bytesused > plane->length)
			return -EINVAL;
	}

	if (inst->session_type == VIDC_SESSION_TYPE_DEC && V4L2_TYPE_IS_CAPTURE(buf->type)) {
		ret = venus_msm_capture_ref(inst, buf->index, planes);
		if (ret)
			return ret;
	}

	buf->memory = V4L2_MEMORY_DMABUF;
	buf->m.planes = planes;
	ret = v4l2_m2m_ioctl_qbuf(file, fh, buf);
	buf->m.planes = user_planes;
	buf->memory = V4L2_MEMORY_USERPTR;
	return ret;
}
EXPORT_SYMBOL_GPL(venus_msm_qbuf);

int venus_msm_dqbuf(struct file *file, void *fh, struct v4l2_buffer *buf)
{
	struct venus_inst *inst = to_inst(file);
	unsigned int i;
	int ret;

	if (!inst->core->msm_vidc || buf->memory != V4L2_MEMORY_USERPTR)
		return v4l2_m2m_ioctl_dqbuf(file, fh, buf);

	buf->memory = V4L2_MEMORY_DMABUF;
	ret = v4l2_m2m_ioctl_dqbuf(file, fh, buf);
	buf->memory = V4L2_MEMORY_USERPTR;
	if (ret)
		return ret;

	for (i = 0; i < buf->length; i++) {
		struct v4l2_plane *plane = &buf->m.planes[i];

		plane->reserved[0] = plane->m.fd;
		plane->reserved[1] = plane->data_offset;
		plane->bytesused -= min(plane->bytesused, plane->data_offset);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(venus_msm_dqbuf);

int venus_msm_subscribe(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	struct venus_inst *inst = container_of(fh, struct venus_inst, fh);

	if (!inst->core->msm_vidc)
		return -EINVAL;

	switch (sub->type) {
	case VIDC_MSM_EVENT_RELEASE_BUFFER:
	case VIDC_MSM_EVENT_RELEASE_UNQUEUED:
		return v4l2_event_subscribe(fh, sub, VIDEO_MAX_FRAME, NULL);
	case VIDC_MSM_EVENT_FLUSH_DONE:
	case VIDC_MSM_EVENT_SETTINGS_OK:
	case VIDC_MSM_EVENT_SETTINGS_CHANGE:
	case VIDC_MSM_EVENT_SYS_ERROR:
	case VIDC_MSM_EVENT_OVERLOAD:
	case VIDC_MSM_EVENT_UNSUPPORTED:
		return v4l2_event_subscribe(fh, sub, 4, NULL);
	default:
		return -EINVAL;
	}
}
EXPORT_SYMBOL_GPL(venus_msm_subscribe);

void venus_msm_event(struct venus_inst *inst, u32 type, const u32 *data, size_t size)
{
	struct v4l2_event event = { .type = type };

	if (!inst->core->msm_vidc)
		return;

	if (data)
		memcpy(event.u.data, data, min(size, sizeof(event.u.data)));
	v4l2_event_queue_fh(&inst->fh, &event);
}
EXPORT_SYMBOL_GPL(venus_msm_event);

int venus_msm_flush(struct venus_inst *inst, u32 flags)
{
	struct venus_core *core = inst->core;
	struct device *dev = inst->session_type == VIDC_SESSION_TYPE_DEC ?
			     core->dev_dec : core->dev_enc;
	u32 flush_type;
	int ret = 0;

	switch (flags) {
	case VIDC_MSM_FLUSH_OUTPUT:
		flush_type = HFI_FLUSH_INPUT;
		break;
	case VIDC_MSM_FLUSH_CAPTURE:
		flush_type = HFI_FLUSH_OUTPUT;
		break;
	case VIDC_MSM_FLUSH_OUTPUT | VIDC_MSM_FLUSH_CAPTURE:
		flush_type = HFI_FLUSH_ALL;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&inst->lock);
	if (inst->state == INST_START) {
		ret = pm_runtime_resume_and_get(dev);
		if (!ret) {
			ret = hfi_session_flush(inst, flush_type, true);
			pm_runtime_put_autosuspend(dev);
		}
	}
	mutex_unlock(&inst->lock);
	if (!ret)
		venus_msm_event(inst, VIDC_MSM_EVENT_FLUSH_DONE, &flags, sizeof(flags));

	return ret;
}
EXPORT_SYMBOL_GPL(venus_msm_flush);

u32 venus_msm_pixel_format(u32 pixfmt, bool to_native)
{
	if (to_native) {
		if (pixfmt == VIDC_MSM_PIX_FMT_NV12_UBWC)
			return V4L2_PIX_FMT_QC08C;
		if (pixfmt == VIDC_MSM_PIX_FMT_TP10_UBWC)
			return V4L2_PIX_FMT_QC10C;
		if (pixfmt == VIDC_MSM_PIX_FMT_P010)
			return V4L2_PIX_FMT_P010;
	} else {
		if (pixfmt == V4L2_PIX_FMT_QC08C)
			return VIDC_MSM_PIX_FMT_NV12_UBWC;
		if (pixfmt == V4L2_PIX_FMT_QC10C)
			return VIDC_MSM_PIX_FMT_TP10_UBWC;
		if (pixfmt == V4L2_PIX_FMT_P010)
			return VIDC_MSM_PIX_FMT_P010;
	}

	return pixfmt;
}
EXPORT_SYMBOL_GPL(venus_msm_pixel_format);

void venus_msm_enum_format(struct v4l2_fmtdesc *f)
{
	/* The generic V4L2 format table only knows the native fourccs. */
	f->pixelformat = venus_msm_pixel_format(f->pixelformat, false);
	switch (f->pixelformat) {
	case VIDC_MSM_PIX_FMT_NV12_UBWC:
		strscpy(f->description, "UBWC Y/CbCr 4:2:0");
		break;
	case VIDC_MSM_PIX_FMT_TP10_UBWC:
		strscpy(f->description, "UBWC Y/CbCr 4:2:0 10bit");
		break;
	case VIDC_MSM_PIX_FMT_P010:
		strscpy(f->description, "Y/CbCr 4:2:0 10bit");
		break;
	}
}
EXPORT_SYMBOL_GPL(venus_msm_enum_format);

void venus_msm_raw_layout(struct v4l2_pix_format_mplane *pixmp)
{
	struct v4l2_plane_pix_format *plane = &pixmp->plane_fmt[0];
	u32 width = pixmp->width;

	switch (pixmp->pixelformat) {
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV21:
	case V4L2_PIX_FMT_QC08C:
		plane->bytesperline = ALIGN(width, 128);
		plane->reserved[0] = ALIGN(pixmp->height, 32);
		break;
	case V4L2_PIX_FMT_QC10C:
		plane->bytesperline = roundup(width, 192) * 4 / 3;
		plane->reserved[0] = ALIGN(pixmp->height, 16);
		break;
	case V4L2_PIX_FMT_P010:
		plane->bytesperline = ALIGN(width * 2, 256);
		plane->reserved[0] = ALIGN(pixmp->height, 32);
		break;
	}
}
EXPORT_SYMBOL_GPL(venus_msm_raw_layout);

u32 venus_msm_buffer_flags(u32 flags, u32 hfi_flags)
{
	if (hfi_flags & HFI_BUFFERFLAG_EOS) {
		flags &= ~V4L2_BUF_FLAG_LAST;
		flags |= VIDC_MSM_BUF_FLAG_EOS;
	}
	if (hfi_flags & HFI_BUFFERFLAG_CODECCONFIG)
		flags |= VIDC_MSM_BUF_FLAG_CODECCONFIG;
	if (hfi_flags & HFI_BUFFERFLAG_READONLY)
		flags |= VIDC_MSM_BUF_FLAG_READONLY;
	if (hfi_flags & HFI_BUFFERFLAG_DROP_FRAME)
		flags |= VIDC_MSM_BUF_FLAG_DROP_FRAME;
	return flags;
}
EXPORT_SYMBOL_GPL(venus_msm_buffer_flags);

int venus_msm_session_properties(struct venus_inst *inst)
{
	struct hfi_enable enable = { .enable = inst->msm_realtime };
	int ret;

	if (!inst->core->msm_vidc)
		return 0;

	ret = hfi_session_set_property(inst, HFI_PROPERTY_CONFIG_REALTIME, &enable);
	if (ret)
		return ret;

	if (inst->msm_operating_rate)
		ret = hfi_session_set_property(inst, HFI_PROPERTY_CONFIG_OPERATING_RATE,
					       &inst->msm_operating_rate);
	return ret;
}
EXPORT_SYMBOL_GPL(venus_msm_session_properties);

int venus_msm_session_control(struct venus_inst *inst, u32 id, u32 value)
{
	struct hfi_enable enable = { .enable = value };
	u32 property;
	void *data;
	int ret = 0;

	mutex_lock(&inst->lock);
	switch (id) {
	case VIDC_MSM_CID_PRIORITY:
		inst->msm_realtime = value;
		property = HFI_PROPERTY_CONFIG_REALTIME;
		data = &enable;
		break;
	case VIDC_MSM_CID_OPERATING_RATE:
		inst->msm_operating_rate = value;
		property = HFI_PROPERTY_CONFIG_OPERATING_RATE;
		data = &value;
		break;
	case VIDC_MSM_CID_LOW_LATENCY:
		inst->msm_low_latency = value;
		property = HFI_PROPERTY_PARAM_VENC_LOW_LATENCY_MODE;
		data = &enable;
		if (inst->session_type == VIDC_SESSION_TYPE_DEC)
			goto out;
		break;
	default:
		ret = -EINVAL;
		goto out;
	}

	if (inst->state == INST_START)
		ret = hfi_session_set_property(inst, property, data);
out:
	mutex_unlock(&inst->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(venus_msm_session_control);
