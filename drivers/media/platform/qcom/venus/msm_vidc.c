// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/dma-buf.h>
#include <linux/log2.h>
#include <linux/math.h>
#include <linux/overflow.h>
#include <linux/pm_runtime.h>
#include <linux/poll.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#include <media/v4l2-ctrls.h>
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
	set_bit(V4L2_FL_QUIRK_INVERTED_CROP, &vdev->flags);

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

int venus_msm_prepare_format(struct file *file, struct vb2_queue *q,
			     unsigned int *restore_count)
{
	struct venus_inst *inst = to_inst(file);
	struct v4l2_requestbuffers release = {
		.type = q->type,
		.memory = V4L2_MEMORY_DMABUF,
	};
	struct device *dev = inst->core->dev;
	unsigned int count, i;
	int ret;

	*restore_count = 0;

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

	if (vb2_is_busy(q)) {
		count = vb2_get_num_buffers(q);
		ret = v4l2_m2m_ioctl_reqbufs(file, NULL, &release);
		if (ret)
			return ret;
		*restore_count = count;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(venus_msm_prepare_format);

int venus_msm_restore_format(struct file *file, void *fh, struct vb2_queue *q,
			     unsigned int count)
{
	struct v4l2_requestbuffers req = {
		.count = count,
		.type = q->type,
		.memory = V4L2_MEMORY_DMABUF,
	};

	if (!count)
		return 0;

	return v4l2_m2m_ioctl_reqbufs(file, fh, &req);
}
EXPORT_SYMBOL_GPL(venus_msm_restore_format);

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

static void venus_msm_log_qbuf_err(struct venus_inst *inst,
				   const struct v4l2_buffer *buf,
				   const struct v4l2_plane *plane, int ret)
{
	struct vb2_queue *q = v4l2_m2m_get_vq(inst->m2m_ctx, buf->type);
	struct vb2_buffer *vb = q ? vb2_get_buffer(q, buf->index) : NULL;
	u32 pixfmt = inst->fmt_out ? inst->fmt_out->pixfmt : 0;

	dev_warn_ratelimited(inst->core->dev,
			     "msm_vidc qbuf failed: ret=%d sess=%u type=%u idx=%u len=%u flags=0x%x fd=%d used=%u plen=%u off=%u nbufs=%u min=%u in=%u fmt=%p4cc %ux%u\n",
			     ret, inst->session_type, buf->type, buf->index,
			     buf->length, buf->flags, plane ? plane->m.fd : -1,
			     plane ? plane->bytesused : 0, plane ? plane->length : 0,
			     plane ? plane->data_offset : 0,
			     q ? vb2_get_num_buffers(q) : 0,
			     vb ? vb->planes[0].min_length : 0,
			     inst->input_buf_size, &pixfmt,
			     inst->out_width, inst->out_height);
}

int venus_msm_qbuf(struct file *file, void *fh, struct v4l2_buffer *buf)
{
	struct venus_inst *inst = to_inst(file);
	struct v4l2_plane planes[VIDEO_MAX_PLANES];
	struct v4l2_plane *user_planes = buf->m.planes;
	struct vb2_queue *vq;
	struct vb2_buffer *vb;
	unsigned int i;
	int ret;

	if (!inst->core->msm_vidc || buf->memory != V4L2_MEMORY_USERPTR)
		return v4l2_m2m_ioctl_qbuf(file, fh, buf);

	if (!V4L2_TYPE_IS_MULTIPLANAR(buf->type) || !user_planes ||
	    !buf->length || buf->length > ARRAY_SIZE(planes)) {
		venus_msm_log_qbuf_err(inst, buf, NULL, -EINVAL);
		return -EINVAL;
	}

	memcpy(planes, user_planes, buf->length * sizeof(*planes));
	for (i = 0; i < buf->length; i++) {
		struct v4l2_plane *plane = &planes[i];

		plane->m.fd = plane->reserved[0];
		plane->data_offset = plane->reserved[1];
		if (!V4L2_TYPE_IS_OUTPUT(buf->type) && plane->data_offset) {
			venus_msm_log_qbuf_err(inst, buf, &planes[0], -EINVAL);
			return -EINVAL;
		}
		if (check_add_overflow(plane->bytesused, plane->data_offset,
				       &plane->bytesused) || plane->bytesused > plane->length) {
			venus_msm_log_qbuf_err(inst, buf, &planes[0], -EINVAL);
			return -EINVAL;
		}
	}

	if (inst->session_type == VIDC_SESSION_TYPE_DEC && V4L2_TYPE_IS_CAPTURE(buf->type)) {
		ret = venus_msm_capture_ref(inst, buf->index, planes);
		if (ret) {
			venus_msm_log_qbuf_err(inst, buf, &planes[0], ret);
			return ret;
		}
	}

	vq = v4l2_m2m_get_vq(inst->m2m_ctx, buf->type);
	vb = vq ? vb2_get_buffer(vq, buf->index) : NULL;
	if (vb && vb->state == VB2_BUF_STATE_DEQUEUED) {
		struct venus_buffer *vbuf =
			to_venus_buffer(to_vb2_v4l2_buffer(vb));

		vbuf->msm_fd = planes[0].m.fd;
		vbuf->msm_offset = planes[0].data_offset;
		vbuf->input_tag = planes[0].reserved[5];
		vbuf->output_tag = planes[0].reserved[6];
	}

	buf->memory = V4L2_MEMORY_DMABUF;
	buf->m.planes = planes;
	ret = v4l2_m2m_ioctl_qbuf(file, fh, buf);
	buf->m.planes = user_planes;
	buf->memory = V4L2_MEMORY_USERPTR;
	if (ret)
		venus_msm_log_qbuf_err(inst, buf, &planes[0], ret);
	return ret;
}
EXPORT_SYMBOL_GPL(venus_msm_qbuf);

int venus_msm_dqbuf(struct file *file, void *fh, struct v4l2_buffer *buf)
{
	struct venus_inst *inst = to_inst(file);
	struct vb2_queue *vq;
	struct vb2_buffer *vb;
	unsigned int i;
	int ret;

	if (!inst->core->msm_vidc || buf->memory != V4L2_MEMORY_USERPTR)
		return v4l2_m2m_ioctl_dqbuf(file, fh, buf);

	vq = v4l2_m2m_get_vq(inst->m2m_ctx, buf->type);
	if (!vq)
		return -EINVAL;

	buf->memory = V4L2_MEMORY_DMABUF;
	ret = vb2_dqbuf(vq, buf, true);
	buf->memory = V4L2_MEMORY_USERPTR;
	if (ret)
		return ret;

	vb = vb2_get_buffer(vq, buf->index);
	for (i = 0; i < buf->length; i++) {
		struct v4l2_plane *plane = &buf->m.planes[i];

		memset(plane->reserved, 0, sizeof(plane->reserved));
		plane->reserved[0] = plane->m.fd;
		plane->reserved[1] = plane->data_offset;
		plane->bytesused -= min(plane->bytesused, plane->data_offset);
	}

	if (vb && buf->length) {
		struct venus_buffer *vbuf =
			to_venus_buffer(to_vb2_v4l2_buffer(vb));

		if (inst->session_type == VIDC_SESSION_TYPE_DEC &&
		    V4L2_TYPE_IS_CAPTURE(buf->type)) {
			struct v4l2_rect crop = vbuf->crop;
			u32 width = vbuf->width;
			u32 height = vbuf->height;

			if (!width || !height) {
				crop = inst->crop;
				width = inst->width;
				height = inst->height;
			}
			buf->m.planes[0].reserved[2] = crop.left;
			buf->m.planes[0].reserved[3] = crop.top;
			buf->m.planes[0].reserved[4] = crop.width;
			buf->m.planes[0].reserved[5] = crop.height;
			buf->m.planes[0].reserved[6] = width;
			buf->m.planes[0].reserved[7] = height;
		} else {
			buf->m.planes[0].reserved[5] = vbuf->input_tag;
			buf->m.planes[0].reserved[6] = vbuf->output_tag;
		}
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

static void venus_msm_flush_queue(struct venus_inst *inst, unsigned int type)
{
	struct vb2_v4l2_buffer *vbuf;
	struct venus_buffer *buf;

	if (type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		while ((vbuf = v4l2_m2m_src_buf_remove(inst->m2m_ctx))) {
			vb2_set_plane_payload(&vbuf->vb2_buf, 0, 0);
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		}
		memset(inst->tss, 0, sizeof(inst->tss));
		return;
	}

	while ((vbuf = v4l2_m2m_dst_buf_remove(inst->m2m_ctx))) {
		buf = to_venus_buffer(vbuf);
		scoped_guard(spinlock, &inst->registeredbufs_lock) {
			list_del_init(&buf->ref_list);
			WRITE_ONCE(buf->flags, 0);
		}
		vb2_set_plane_payload(&vbuf->vb2_buf, 0, 0);
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}

	scoped_guard(spinlock, &inst->registeredbufs_lock) {
		list_for_each_entry(buf, &inst->registeredbufs, reg_list) {
			list_del_init(&buf->ref_list);
			WRITE_ONCE(buf->flags,
				   READ_ONCE(buf->flags) & ~HFI_BUFFERFLAG_READONLY);
		}
	}
}

int venus_msm_flush(struct venus_inst *inst, u32 flags)
{
	struct venus_core *core = inst->core;
	struct device *dev = inst->session_type == VIDC_SESSION_TYPE_DEC ?
			     core->dev_dec : core->dev_enc;
	bool do_hfi;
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

	guard(mutex)(&inst->ctx_q_lock);

	mutex_lock(&inst->lock);
	inst->msm_flushing = true;
	do_hfi = inst->state == INST_START;
	mutex_unlock(&inst->lock);

	if (do_hfi) {
		ret = pm_runtime_resume_and_get(dev);
		if (!ret) {
			/*
			 * Wait outside inst->lock so venus_isr_thread cannot
			 * deadlock in vdec_event_change() ahead of FLUSH_DONE.
			 */
			ret = hfi_session_flush(inst, flush_type, true);
			pm_runtime_put_autosuspend(dev);
		}
		if (ret)
			dev_warn_ratelimited(dev,
					     "msm_vidc flush failed: ret=%d sess=%u flags=0x%x state=%u codec=%u err=%u\n",
					     ret, inst->session_type, flags,
					     inst->state, inst->codec_state,
					     inst->error);
	}

	mutex_lock(&inst->lock);
	inst->msm_flushing = false;
	if (!ret) {
		if (flags & VIDC_MSM_FLUSH_OUTPUT)
			venus_msm_flush_queue(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
		if (flags & VIDC_MSM_FLUSH_CAPTURE)
			venus_msm_flush_queue(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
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
	if (hfi_flags & HFI_BUFFERFLAG_DATACORRUPT)
		flags |= VIDC_MSM_BUF_FLAG_DATACORRUPT;
	if (hfi_flags & HFI_BUFFERFLAG_DROP_FRAME)
		flags |= VIDC_MSM_BUF_FLAG_DROP_FRAME;
	if (hfi_flags & HFI_BUFFERFLAG_ENDOFSUBFRAME)
		flags |= VIDC_MSM_BUF_FLAG_ENDOFSUBFRAME;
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

const char * const venus_msm_hevc_profile_menu[] = {
	"Main", "Main10", "Main Still Pic", NULL,
};
EXPORT_SYMBOL_GPL(venus_msm_hevc_profile_menu);

const char * const venus_msm_hevc_level_menu[] = {
	"Main Tier Level 1", "Main Tier Level 2",
	"Main Tier Level 2.1", "Main Tier Level 3",
	"Main Tier Level 3.1", "Main Tier Level 4",
	"Main Tier Level 4.1", "Main Tier Level 5",
	"Main Tier Level 5.1", "Main Tier Level 5.2",
	"Main Tier Level 6", "Main Tier Level 6.1", "Main Tier Level 6.2",
	"High Tier Level 1", "High Tier Level 2",
	"High Tier Level 2.1", "High Tier Level 3",
	"High Tier Level 3.1", "High Tier Level 4",
	"High Tier Level 4.1", "High Tier Level 5",
	"High Tier Level 5.1", "High Tier Level 5.2",
	"High Tier Level 6", "High Tier Level 6.1", "High Tier Level 6.2",
	"Level unknown", NULL,
};
EXPORT_SYMBOL_GPL(venus_msm_hevc_level_menu);

static const struct hfi_capability *
venus_msm_find_cap(const struct hfi_plat_caps *caps, u32 type)
{
	unsigned int i;

	if (!caps)
		return NULL;

	for (i = 0; i < caps->num_caps; i++)
		if (caps->caps[i].capability_type == type)
			return &caps->caps[i];

	return NULL;
}

static u32 venus_msm_h264_profile_mask(const struct hfi_plat_caps *caps)
{
	static const struct {
		u32 hfi;
		u32 v4l2;
	} map[] = {
		{ HFI_H264_PROFILE_BASELINE, V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE },
		{ HFI_H264_PROFILE_CONSTRAINED_BASE,
		  V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE },
		{ HFI_H264_PROFILE_MAIN, V4L2_MPEG_VIDEO_H264_PROFILE_MAIN },
		{ HFI_H264_PROFILE_HIGH, V4L2_MPEG_VIDEO_H264_PROFILE_HIGH },
		{ HFI_H264_PROFILE_STEREO_HIGH, V4L2_MPEG_VIDEO_H264_PROFILE_STEREO_HIGH },
		{ HFI_H264_PROFILE_MULTIVIEW_HIGH, V4L2_MPEG_VIDEO_H264_PROFILE_MULTIVIEW_HIGH },
		{ HFI_H264_PROFILE_CONSTRAINED_HIGH,
		  V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_HIGH },
	};
	u32 mask = 0;
	unsigned int i, j;

	if (caps) {
		for (i = 0; i < caps->num_pl; i++)
			for (j = 0; j < ARRAY_SIZE(map); j++)
				if (caps->pl[i].profile == map[j].hfi)
					mask |= BIT(map[j].v4l2);
	}

	if (!mask)
		mask = BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
		       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE) |
		       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_MAIN) |
		       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH) |
		       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_HIGH);

	return mask;
}

static u32 venus_msm_hevc_profile_mask(const struct hfi_plat_caps *caps)
{
	u32 mask = 0;
	unsigned int i;

	if (caps) {
		for (i = 0; i < caps->num_pl; i++) {
			switch (caps->pl[i].profile) {
			case HFI_HEVC_PROFILE_MAIN:
				mask |= BIT(0);
				break;
			case HFI_HEVC_PROFILE_MAIN10:
				mask |= BIT(1);
				break;
			case HFI_HEVC_PROFILE_MAIN_STILL_PIC:
				mask |= BIT(2);
				break;
			}
		}
	}

	return mask ?: (BIT(0) | BIT(1) | BIT(2));
}

static s32 venus_msm_h264_max_level(const struct hfi_plat_caps *caps)
{
	u32 max_hfi = 0;
	unsigned int i;

	if (caps)
		for (i = 0; i < caps->num_pl; i++)
			max_hfi = max(max_hfi, caps->pl[i].level);

	if (!max_hfi)
		return V4L2_MPEG_VIDEO_H264_LEVEL_6_0;

	return min_t(u32, ilog2(max_hfi), V4L2_MPEG_VIDEO_H264_LEVEL_6_0);
}

static s32 venus_msm_hevc_max_level(const struct hfi_plat_caps *caps)
{
	s32 max_v4l2 = -1;
	unsigned int i;

	if (caps) {
		for (i = 0; i < caps->num_pl; i++) {
			u32 raw = caps->pl[i].level;
			u32 bits = raw & GENMASK(27, 0);
			u32 tier = raw >> 28;
			s32 level;

			if (!bits)
				continue;
			level = min_t(u32, ilog2(bits), 12) * 2 +
				(tier == HFI_HEVC_TIER_HIGH0 ? 1 : 0);
			max_v4l2 = max(max_v4l2, level);
		}
	}

	return max_v4l2 >= 0 ? max_v4l2 : 21;
}

static s32 venus_msm_vp8_max_level(const struct hfi_plat_caps *caps)
{
	u32 max_hfi = 0;
	unsigned int i;

	if (caps)
		for (i = 0; i < caps->num_pl; i++)
			max_hfi = max(max_hfi, caps->pl[i].level);

	if (!max_hfi)
		return 4;

	return min_t(u32, ilog2(max_hfi) + 1, 4);
}

long venus_msm_queryctrl(struct venus_inst *inst, void __user *arg)
{
	struct v4l2_queryctrl qctrl;
	const struct hfi_plat_caps *caps;
	const struct hfi_capability *cap = NULL;
	u32 codec = inst->hfi_codec;
	u32 id;
	int ret;

	if (copy_from_user(&qctrl, arg, sizeof(qctrl)))
		return -EFAULT;

	id = qctrl.id;
	memset(&qctrl, 0, sizeof(qctrl));
	qctrl.id = id;

	ret = v4l2_queryctrl(inst->fh.ctrl_handler, &qctrl);
	if (ret)
		return ret;

	switch (qctrl.id) {
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
		codec = HFI_VIDEO_CODEC_H264;
		break;
	case VIDC_MSM_CID_HEVC_PROFILE:
	case VIDC_MSM_CID_HEVC_TIER_LEVEL:
		codec = HFI_VIDEO_CODEC_HEVC;
		break;
	case VIDC_MSM_CID_VP8_PROFILE_LEVEL:
		codec = HFI_VIDEO_CODEC_VP8;
		break;
	}

	caps = venus_caps_by_codec(inst->core, codec, inst->session_type);

	switch (qctrl.id) {
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
		qctrl.flags = venus_msm_h264_profile_mask(caps);
		break;
	case VIDC_MSM_CID_HEVC_PROFILE:
		qctrl.flags = venus_msm_hevc_profile_mask(caps);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
		qctrl.maximum = venus_msm_h264_max_level(caps);
		break;
	case VIDC_MSM_CID_HEVC_TIER_LEVEL:
		qctrl.maximum = venus_msm_hevc_max_level(caps);
		break;
	case VIDC_MSM_CID_VP8_PROFILE_LEVEL:
		qctrl.maximum = venus_msm_vp8_max_level(caps);
		break;
	case VIDC_MSM_CID_HIER_P_NUM_LAYERS:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_HIER_P_NUM_ENH_LAYERS);
		break;
	case VIDC_MSM_CID_HIER_B_NUM_LAYERS:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_HIER_B_NUM_ENH_LAYERS);
		break;
	case VIDC_MSM_CID_HYBRID_HIERP_MODE:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_HIER_P_HYBRID_NUM_ENH_LAYERS);
		break;
	case VIDC_MSM_CID_BLUR_WIDTH:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_BLUR_WIDTH);
		break;
	case VIDC_MSM_CID_BLUR_HEIGHT:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_BLUR_HEIGHT);
		break;
	case VIDC_MSM_CID_COLOR_SPACE_CAPS:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_COLOR_SPACE_CONVERSION);
		break;
	case VIDC_MSM_CID_ROTATION_CAPS:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_ROTATION);
		break;
	case VIDC_MSM_CID_B_FRAMES:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_BFRAME);
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_BITRATE);
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE_PEAK:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_PEAKBITRATE);
		break;
	case V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MAX_MB:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_SLICE_MB);
		break;
	case V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MAX_BYTES:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_SLICE_BYTE);
		break;
	case VIDC_MSM_CID_OPERATING_RATE:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_FRAMERATE);
		break;
	}

	if (cap && cap->max >= cap->min) {
		qctrl.minimum = cap->min;
		qctrl.maximum = cap->max;
		qctrl.step = cap->step_size ?: 1;
	}

	if (copy_to_user(arg, &qctrl, sizeof(qctrl)))
		return -EFAULT;

	return 0;
}
EXPORT_SYMBOL_GPL(venus_msm_queryctrl);

__poll_t venus_msm_poll(struct file *file, struct poll_table_struct *wait)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct venus_inst *inst = container_of(fh, struct venus_inst, fh);
	struct v4l2_m2m_ctx *m2m_ctx = fh->m2m_ctx;
	struct vb2_queue *src_q, *dst_q;
	__poll_t rc = 0;
	unsigned long flags;

	if (!inst->core->msm_vidc)
		return v4l2_m2m_fop_poll(file, wait);

	if (m2m_ctx->q_lock)
		mutex_lock(m2m_ctx->q_lock);

	src_q = v4l2_m2m_get_src_vq(m2m_ctx);
	dst_q = v4l2_m2m_get_dst_vq(m2m_ctx);

	poll_wait(file, &src_q->done_wq, wait);
	poll_wait(file, &dst_q->done_wq, wait);
	poll_wait(file, &fh->wait, wait);

	if (v4l2_event_pending(fh))
		rc |= EPOLLPRI;

	spin_lock_irqsave(&dst_q->done_lock, flags);
	if (dst_q->streaming && !dst_q->error && !dst_q->last_buffer_dequeued &&
	    !list_empty(&dst_q->done_list))
		rc |= EPOLLIN | EPOLLRDNORM;
	spin_unlock_irqrestore(&dst_q->done_lock, flags);

	spin_lock_irqsave(&src_q->done_lock, flags);
	if (src_q->streaming && !src_q->error && !src_q->last_buffer_dequeued &&
	    !list_empty(&src_q->done_list))
		rc |= EPOLLOUT | EPOLLWRNORM;
	spin_unlock_irqrestore(&src_q->done_lock, flags);

	if (m2m_ctx->q_lock)
		mutex_unlock(m2m_ctx->q_lock);

	return rc;
}
EXPORT_SYMBOL_GPL(venus_msm_poll);
