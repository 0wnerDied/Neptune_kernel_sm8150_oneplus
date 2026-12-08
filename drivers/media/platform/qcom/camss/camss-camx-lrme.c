// SPDX-License-Identifier: GPL-2.0-only
/* CamX LRME packet handling and request lifetime. */

#include <linux/bitfield.h>
#include <linux/compat.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/overflow.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <uapi/linux/qcom-cam-isp.h>

#include "../cam-req-mgr-mem.h"
#include "../cam-sync.h"
#include "camss-camx-priv.h"
#include "camss-lrme.h"

#define CAMX_LRME_DEVICE_TYPE		(MEDIA_ENT_F_OLD_BASE + 4)
#define CAMX_LRME_FRAME			0x11000000
#define CAMX_LRME_FLUSH_REQ		0x108
#define CAMX_LRME_RESOURCE_SIZE		72
#define CAMX_LRME_MAX_JOBS		32
#define CAMX_LRME_FENCE_TIMEOUT_MS	5000
#define CAMX_LRME_FENCE_SLICE_MS	20

#define CAMX_LRME_INPUT			1
#define CAMX_LRME_PLAIN8			12
#define CAMX_LRME_PLAIN128		20
#define CAMX_LRME_PD10			36
#define CAMX_LRME_Y_ONLY			45

#define CAMX_LRME_CDM_DIRECT		5
#define CAMX_LRME_CDM_CONTINUOUS	3
#define CAMX_LRME_CDM_RANDOM		4
#define CAMX_LRME_CDM_WORDS		(3 * CAMSS_LRME_CLC_REGS)

struct camx_lrme_version {
	u32 gen;
	u32 rev;
	u32 step;
};

struct camx_lrme_caps {
	struct cam_iommu_handle device_iommu;
	struct cam_iommu_handle cdm_iommu;
	u32 num_devices;
	struct camx_lrme_version version[CAMSS_LRME_VERSIONS];
};

struct camx_lrme_flush {
	u64 version;
	s32 session_handle;
	s32 dev_handle;
	u32 type;
	u32 reserved;
	s64 request_id;
};

struct camx_lrme_job {
	struct list_head entry;
	struct camss_lrme_frame frame;
	struct cam_crm_buffer *buffers[CAMSS_LRME_PORTS];
	struct cam_crm_dma_view dma[CAMSS_LRME_PORTS];
	struct dma_fence *fences[CAMSS_LRME_PORTS];
	u64 request_id;
	bool cancelled;
};

struct camx_lrme_device {
	struct list_head entry;
	struct camss_lrme *hw;
	struct file *lease;
	struct list_head jobs;
	struct mutex jobs_lock;
	struct work_struct work;
	wait_queue_head_t idle;
	struct camx_lrme_job *active;
	unsigned int pending;
	s32 session;
	s32 handle;
	bool started;
};

static_assert(sizeof(struct camx_lrme_caps) == 80);
static_assert(sizeof(struct camx_lrme_flush) == 32);

int camss_camx_lrme_prepare(struct camss *camss)
{
	camss->lrme = camss_lrme_get(camss->dev);
	return PTR_ERR_OR_ZERO(camss->lrme);
}

struct device *camss_camx_lrme_dma_dev(struct camss_camx *camx)
{
	return camss_lrme_dma_device(camx->lrme.hw);
}

static int camx_lrme_query(struct camss_lrme *hw, const struct cam_control *ctl)
{
	struct camx_lrme_caps caps = {
		.device_iommu = { .non_secure = CAM_CRM_LRME_DMA_TOKEN, .secure = -1 },
		.cdm_iommu = { .non_secure = -1, .secure = -1 },
		.num_devices = 1,
	};
	u32 versions[CAMSS_LRME_VERSIONS];
	struct cam_query_cap_cmd query;
	unsigned int i;
	int ret;

	if (ctl->size != sizeof(query))
		return -EINVAL;
	if (copy_from_user(&query, u64_to_user_ptr(ctl->handle), sizeof(query)))
		return -EFAULT;
	if (query.handle_type != CAM_HANDLE_USER_POINTER || query.size != sizeof(caps))
		return -EINVAL;

	ret = camss_lrme_read_versions(hw, versions);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(versions); i++)
		caps.version[i] = (struct camx_lrme_version) {
			.gen = FIELD_GET(GENMASK(31, 28), versions[i]),
			.rev = FIELD_GET(GENMASK(27, 16), versions[i]),
			.step = FIELD_GET(GENMASK(15, 0), versions[i]),
		};

	return copy_to_user(u64_to_user_ptr(query.caps_handle), &caps, sizeof(caps)) ?
		-EFAULT : 0;
}

static int camx_lrme_add_reg(struct camss_lrme_frame *frame, u32 reg, u32 value,
			     unsigned long *seen)
{
	unsigned int slot;

	if (!IS_ALIGNED(reg, sizeof(u32)) || reg < CAMSS_LRME_CLC_FIRST ||
	    reg > CAMSS_LRME_CLC_LAST || reg == CAMSS_LRME_CLC_FIRST + sizeof(u32))
		return -EACCES;

	slot = (reg - CAMSS_LRME_CLC_FIRST) / sizeof(u32);
	if (*seen & BIT(slot))
		return -EINVAL;
	*seen |= BIT(slot);

	frame->regs[frame->num_regs].offset = reg;
	frame->regs[frame->num_regs].value = value;
	frame->num_regs++;
	return 0;
}

/* The legacy virtual CDM programs CLC tuning through register writes. */
static int camx_lrme_read_regs(struct cam_crm_memory *mem, const struct camx_cmd_buf *desc,
			      struct camss_lrme_frame *frame)
{
	__le32 data[CAMX_LRME_CDM_WORDS];
	unsigned int index = 0, words = desc->length / sizeof(*data);
	unsigned long seen = 0;
	int ret;

	if (desc->type != CAMX_LRME_CDM_DIRECT || !desc->length ||
	    desc->length > sizeof(data) || desc->length > desc->size ||
	    !IS_ALIGNED(desc->offset | desc->length, sizeof(*data)))
		return -EINVAL;

	ret = camss_camx_read(mem, desc->handle, desc->offset, desc->size, desc->length, data);
	if (ret)
		return ret;

	while (index < words) {
		u32 header = le32_to_cpu(data[index++]);
		unsigned int count = FIELD_GET(GENMASK(15, 0), header);
		unsigned int type = header >> 24;
		u32 start = 0;
		unsigned int i;

		if (header & GENMASK(23, 16) || !count ||
		    count > ARRAY_SIZE(frame->regs) - frame->num_regs)
			return -EINVAL;

		switch (type) {
		case CAMX_LRME_CDM_CONTINUOUS:
			if (count >= words - index)
				return -EINVAL;
			start = le32_to_cpu(data[index++]);
			if (start > CAMSS_LRME_CLC_LAST)
				return -EACCES;
			break;
		case CAMX_LRME_CDM_RANDOM:
			if (count > (words - index) / 2)
				return -EINVAL;
			break;
		default:
			return -EOPNOTSUPP;
		}

		for (i = 0; i < count; i++) {
			u32 reg = type == CAMX_LRME_CDM_RANDOM ? le32_to_cpu(data[index++]) :
				  start + i * sizeof(*data);

			ret = camx_lrme_add_reg(frame, reg, le32_to_cpu(data[index++]), &seen);
			if (ret)
				return ret;
		}
	}

	return seen & BIT(0) ? 0 : -EINVAL;
}

static int camx_lrme_unpack(u32 format, u32 *width)
{
	switch (format) {
	case CAMX_LRME_PD10:
		return 0;
	case CAMX_LRME_Y_ONLY:
	case CAMX_LRME_PLAIN8:
	case CAM_FORMAT_NV12:
	case CAM_FORMAT_NV21:
		return 1;
	case CAM_FORMAT_PLAIN16_10:
		*width *= 2;
		return 0x22;
	default:
		return -EINVAL;
	}
}

static int camx_lrme_read_port(struct cam_crm_memory *mem, struct camx_lrme_job *job,
			      const struct camx_io_config *io)
{
	struct camss_lrme_port *port;
	struct cam_crm_dma_view *view;
	struct cam_crm_buffer *buffer;
	const struct camx_io_plane *plane = &io->planes[0];
	u32 width = plane->width;
	unsigned int id = io->resource_type;
	enum dma_data_direction direction;
	bool input;
	int unpack = 0, ret;
	size_t length;

	if (id >= CAMSS_LRME_PORTS || job->buffers[id] || !width || width > U16_MAX ||
	    !plane->height || plane->height > U16_MAX || plane->stride > U16_MAX ||
	    plane->meta_size)
		return -EINVAL;

	input = id <= CAMSS_LRME_REFERENCE;
	if (io->direction != (input ? CAMX_LRME_INPUT : CAMX_IO_OUTPUT))
		return -EINVAL;

	if (input) {
		unpack = camx_lrme_unpack(io->format, &width);
		if (unpack < 0)
			return unpack;
	} else if (id == CAMSS_LRME_RESULT ? io->format != CAMX_LRME_PLAIN128 :
		   io->format != CAMX_LRME_PLAIN8 && io->format != CAMX_LRME_Y_ONLY) {
		return -EINVAL;
	}

	if (plane->stride < width ||
	    check_mul_overflow((size_t)plane->stride, (size_t)plane->height, &length))
		return -EINVAL;

	buffer = cam_crm_mem_get(mem, io->handles[0]);
	if (!buffer)
		return -ENOENT;

	job->buffers[id] = buffer;
	view = &job->dma[id];
	direction = input ? DMA_TO_DEVICE : DMA_FROM_DEVICE;
	ret = cam_crm_mem_dma_view(buffer, CAM_CRM_LRME_DMA_TOKEN, direction,
				   io->offsets[0], length, view);
	if (ret)
		return ret;
	if (upper_32_bits(view->iova) || length - 1 > U32_MAX - view->iova)
		return -ERANGE;

	port = &job->frame.ports[id];
	port->address = view->iova;
	port->width = width;
	port->height = plane->height;
	port->stride = plane->stride;
	port->unpack = unpack;

	if (io->fence > 0) {
		struct dma_fence *fence = input ? cam_sync_input_fence_get(io->fence) :
						cam_sync_output_fence_get(io->fence);

		if (IS_ERR(fence))
			return PTR_ERR(fence);
		job->fences[id] = fence;
	}

	return 0;
}

static int camx_lrme_read_packet(struct cam_crm_memory *mem, const struct cam_config_dev_cmd *cfg,
				struct camx_lrme_job *job)
{
	struct camx_io_config io[CAMSS_LRME_PORTS];
	struct camx_cmd_buf cmd;
	struct camx_packet pkt;
	unsigned int i, j;
	size_t offset;
	int ret;

	if (upper_32_bits(cfg->packet_handle) || check_add_overflow(cfg->offset, 0, &offset) ||
	    !IS_ALIGNED(cfg->offset, sizeof(u64)))
		return -EINVAL;

	ret = camss_camx_read(mem, cfg->packet_handle, offset, sizeof(pkt), sizeof(pkt), &pkt);
	if (ret)
		return ret;

	if (pkt.op_code != CAMX_LRME_FRAME || !pkt.request_id || pkt.num_cmd_buf != 1 ||
	    pkt.num_patches || pkt.num_io_configs < 2 || pkt.num_io_configs > ARRAY_SIZE(io) ||
	    pkt.kmd_cmd_buf_index)
		return -EINVAL;

	ret = camss_camx_read_packet_section(mem, cfg, &pkt, pkt.cmd_buf_offset, sizeof(cmd), &cmd);
	if (ret)
		return ret;
	if (pkt.kmd_cmd_buf_offset != cmd.length)
		return -EINVAL;

	ret = camx_lrme_read_regs(mem, &cmd, &job->frame);
	if (ret)
		return ret;

	ret = camss_camx_read_packet_section(mem, cfg, &pkt, pkt.io_configs_offset,
					    pkt.num_io_configs * sizeof(*io), io);
	if (ret)
		return ret;

	for (i = 0; i < pkt.num_io_configs; i++) {
		ret = camx_lrme_read_port(mem, job, &io[i]);
		if (ret)
			return ret;
	}

	if (!job->buffers[CAMSS_LRME_TARGET] ||
	    (!job->buffers[CAMSS_LRME_RESULT] && !job->buffers[CAMSS_LRME_DS2]))
		return -EINVAL;

	for (i = CAMSS_LRME_TARGET; i <= CAMSS_LRME_REFERENCE; i++)
		for (j = CAMSS_LRME_RESULT; job->fences[i] && j < CAMSS_LRME_PORTS; j++)
			if (job->fences[i] == job->fences[j])
				return -EINVAL;

	job->request_id = pkt.request_id;
	return 0;
}

static void camx_lrme_job_free(struct camx_lrme_job *job, bool signal, int error)
{
	unsigned int i;

	for (i = 0; i < CAMSS_LRME_PORTS; i++) {
		if (signal && i >= CAMSS_LRME_RESULT && job->fences[i])
			cam_sync_fence_signal(job->fences[i], error);
		dma_fence_put(job->fences[i]);
		if (job->buffers[i])
			cam_crm_mem_put(job->buffers[i]);
	}
	kfree(job);
}

static int camx_lrme_wait_inputs(const struct camx_lrme_job *job)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(CAMX_LRME_FENCE_TIMEOUT_MS);
	unsigned int i;

	for (i = CAMSS_LRME_TARGET; i <= CAMSS_LRME_REFERENCE; i++) {
		struct dma_fence *fence = job->fences[i];
		int status;

		if (!fence)
			continue;

		while (!(status = dma_fence_get_status(fence))) {
			if (READ_ONCE(job->cancelled))
				return -ECANCELED;
			if (time_after_eq(jiffies, deadline))
				return -ETIMEDOUT;

			dma_fence_wait_timeout(fence, false,
					       msecs_to_jiffies(CAMX_LRME_FENCE_SLICE_MS));
		}
		if (status < 0)
			return status;
	}

	return READ_ONCE(job->cancelled) ? -ECANCELED : 0;
}

static int camx_lrme_run_job(struct camss_lrme *hw, const struct camx_lrme_job *job)
{
	const struct cam_crm_dma_view *view;
	unsigned int i;
	int ret;

	ret = camx_lrme_wait_inputs(job);
	if (ret)
		return ret;

	for (i = 0; i < CAMSS_LRME_PORTS; i++) {
		view = &job->dma[i];
		if (view->sgt)
			dma_sync_sgtable_for_device(view->dev, view->sgt, view->direction);
	}

	ret = camss_lrme_run(hw, &job->frame, &job->cancelled);
	for (i = CAMSS_LRME_RESULT; i < CAMSS_LRME_PORTS; i++) {
		view = &job->dma[i];
		if (view->sgt)
			dma_sync_sgtable_for_cpu(view->dev, view->sgt, view->direction);
	}

	return ret;
}

static void camx_lrme_worker(struct work_struct *work)
{
	struct camx_lrme_device *dev = container_of(work, struct camx_lrme_device, work);
	struct camx_lrme_job *job;
	int ret;

	for (;;) {
		scoped_guard(mutex, &dev->jobs_lock) {
			job = list_first_entry_or_null(&dev->jobs, struct camx_lrme_job, entry);
			if (!job)
				return;

			list_del(&job->entry);
			WRITE_ONCE(dev->active, job);
		}

		ret = camx_lrme_run_job(dev->hw, job);

		scoped_guard(mutex, &dev->jobs_lock) {
			if (READ_ONCE(job->cancelled))
				ret = -ECANCELED;
			camx_lrme_job_free(job, true, ret);
			WRITE_ONCE(dev->active, NULL);
			dev->pending--;
		}
		wake_up_all(&dev->idle);
	}
}

static int camx_lrme_queue(struct camx_lrme_device *dev, struct cam_crm_memory *mem,
			   const struct cam_config_dev_cmd *cfg)
{
	struct camx_lrme_job *job, *queued;
	int ret;

	if (!dev->started)
		return -EINVAL;

	job = kzalloc_obj(*job, GFP_KERNEL_ACCOUNT);
	if (!job)
		return -ENOMEM;

	ret = camx_lrme_read_packet(mem, cfg, job);
	if (ret)
		goto free_job;

	scoped_guard(mutex, &dev->jobs_lock) {
		ret = -ENOSPC;
		if (dev->pending >= CAMX_LRME_MAX_JOBS)
			break;

		ret = -EALREADY;
		if (dev->active && dev->active->request_id == job->request_id)
			break;

		list_for_each_entry(queued, &dev->jobs, entry)
			if (queued->request_id == job->request_id)
				goto free_job;

		list_add_tail(&job->entry, &dev->jobs);
		dev->pending++;
		schedule_work(&dev->work);
		return 0;
	}

free_job:
	camx_lrme_job_free(job, false, ret);
	return ret;
}

static void camx_lrme_cancel(struct camx_lrme_device *dev, u64 request_id)
{
	struct camx_lrme_job *job, *next, *active = NULL;
	LIST_HEAD(cancelled);

	scoped_guard(mutex, &dev->jobs_lock) {
		list_for_each_entry_safe(job, next, &dev->jobs, entry) {
			if (request_id && request_id != job->request_id)
				continue;

			list_move_tail(&job->entry, &cancelled);
			dev->pending--;
		}

		job = dev->active;
		if (job && (!request_id || job->request_id == request_id)) {
			active = job;
			WRITE_ONCE(job->cancelled, true);
			camss_lrme_wake(dev->hw);
		}
	}

	list_for_each_entry_safe(job, next, &cancelled, entry) {
		list_del(&job->entry);
		camx_lrme_job_free(job, true, -ECANCELED);
	}

	if (active)
		wait_event(dev->idle, READ_ONCE(dev->active) != active);
}

static struct camx_lrme_device *camx_lrme_find(struct camss_camx *camx,
					      struct file *file, s32 session, s32 handle)
{
	struct camx_lrme_device *dev;

	list_for_each_entry(dev, &camx->lrme.devices, entry)
		if (dev->lease == file && dev->session == session && dev->handle == handle)
			return dev;

	return NULL;
}

static void camx_lrme_stop(struct camx_lrme_device *dev)
{
	camx_lrme_cancel(dev, 0);
	cancel_work_sync(&dev->work);
	camss_lrme_power_put(dev->hw);
	dev->started = false;
}

static void camx_lrme_destroy(struct camss_camx *camx, struct camx_lrme_device *dev)
{
	if (dev->started)
		camx_lrme_stop(dev);

	camss_camx_handle_drop(camx->owner, dev->handle);
	list_del(&dev->entry);
	mutex_destroy(&dev->jobs_lock);
	kfree(dev);
}

static int camx_lrme_acquire(struct camss_camx *camx, struct file *file,
			     const struct cam_control *ctl)
{
	void __user *arg = u64_to_user_ptr(ctl->handle);
	struct cam_acquire_dev_cmd cmd;
	u8 resource[CAMX_LRME_RESOURCE_SIZE];
	struct camx_lrme_device *dev;
	int handle;

	if (ctl->size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	if (cmd.handle_type != CAM_HANDLE_USER_POINTER || cmd.num_resources != 1)
		return -EINVAL;
	if (!camss_camx_handle_is_live(camx->owner, cmd.session_handle, CAMX_SESSION_HANDLE))
		return -ENOENT;
	if (copy_from_user(resource, u64_to_user_ptr(cmd.resource_hdl), sizeof(resource)))
		return -EFAULT;

	dev = kzalloc_obj(*dev, GFP_KERNEL_ACCOUNT);
	if (!dev)
		return -ENOMEM;

	handle = camss_camx_handle_alloc(camx->owner, CAMX_DEVICE_HANDLE, cmd.session_handle);
	if (handle < 0) {
		kfree(dev);
		return handle;
	}

	cmd.dev_handle = handle;
	if (copy_to_user(arg, &cmd, sizeof(cmd))) {
		camss_camx_handle_drop(camx->owner, handle);
		kfree(dev);
		return -EFAULT;
	}

	dev->hw = camx->lrme.hw;
	dev->lease = file;
	dev->session = cmd.session_handle;
	dev->handle = handle;
	INIT_LIST_HEAD(&dev->jobs);
	mutex_init(&dev->jobs_lock);
	init_waitqueue_head(&dev->idle);
	INIT_WORK(&dev->work, camx_lrme_worker);
	list_add_tail(&dev->entry, &camx->lrme.devices);

	return 0;
}

static long camx_lrme_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct camss_camx *camx = video_drvdata(file);
	struct cam_start_stop_dev_cmd lifecycle;
	struct cam_config_dev_cmd config;
	struct camx_lrme_flush flush;
	struct camx_lrme_device *dev;
	struct cam_control ctl;
	void __user *data;
	int ret;

	if (cmd != VIDIOC_CAM_CONTROL)
		return camss_camx_event_ioctl(file, cmd, arg);
	if (copy_from_user(&ctl, (void __user *)arg, sizeof(ctl)))
		return -EFAULT;
	if (ctl.handle_type != CAM_HANDLE_USER_POINTER || !ctl.handle || ctl.reserved)
		return -EINVAL;

	guard(mutex)(&camx->lock);
	if (!camx->online)
		return -ENODEV;
	if (ctl.op_code == CAM_QUERY_CAP)
		return camx_lrme_query(camx->lrme.hw, &ctl);
	if (!camx->owner || camx->owner->tgid != task_tgid(current))
		return -EACCES;

	data = u64_to_user_ptr(ctl.handle);
	switch (ctl.op_code) {
	case CAM_ACQUIRE_DEV:
		return camx_lrme_acquire(camx, file, &ctl);
	case CAM_CONFIG_DEV:
		if (ctl.size != sizeof(config))
			return -EINVAL;
		if (copy_from_user(&config, data, sizeof(config)))
			return -EFAULT;
		dev = camx_lrme_find(camx, file, config.session_handle, config.dev_handle);
		return dev ? camx_lrme_queue(dev, camx->owner->mem, &config) : -ENOENT;
	case CAMX_LRME_FLUSH_REQ:
		if (ctl.size != sizeof(flush))
			return -EINVAL;
		if (copy_from_user(&flush, data, sizeof(flush)))
			return -EFAULT;
		if (flush.reserved || flush.type > 1 || (!flush.type && flush.request_id <= 0))
			return -EINVAL;
		dev = camx_lrme_find(camx, file, flush.session_handle, flush.dev_handle);
		if (!dev)
			return -ENOENT;
		camx_lrme_cancel(dev, flush.type ? 0 : flush.request_id);
		return 0;
	case CAM_START_DEV:
	case CAM_STOP_DEV:
	case CAM_RELEASE_DEV:
		break;
	default:
		return -ENOTTY;
	}

	if (ctl.size != sizeof(lifecycle))
		return -EINVAL;
	if (copy_from_user(&lifecycle, data, sizeof(lifecycle)))
		return -EFAULT;

	dev = camx_lrme_find(camx, file, lifecycle.session_handle, lifecycle.dev_handle);
	if (!dev)
		return -ENOENT;

	switch (ctl.op_code) {
	case CAM_START_DEV:
		if (dev->started)
			return -EALREADY;
		ret = camss_lrme_power_get(dev->hw);
		if (!ret)
			dev->started = true;
		return ret;
	case CAM_STOP_DEV:
		if (!dev->started)
			return -EINVAL;
		camx_lrme_stop(dev);
		return 0;
	case CAM_RELEASE_DEV:
		camx_lrme_destroy(camx, dev);
		return 0;
	}

	return -ENOTTY;
}

static int camx_lrme_open(struct file *file)
{
	struct camss_camx *camx = video_drvdata(file);

	guard(mutex)(&camx->lock);
	return camx->online ? v4l2_fh_open(file) : -ENODEV;
}

static int camx_lrme_release(struct file *file)
{
	struct camss_camx *camx = video_drvdata(file);
	struct camx_lrme_device *dev, *next;

	scoped_guard(mutex, &camx->lock)
		list_for_each_entry_safe(dev, next, &camx->lrme.devices, entry)
			if (dev->lease == file)
				camx_lrme_destroy(camx, dev);

	return v4l2_fh_release(file);
}

#ifdef CONFIG_COMPAT
static long camx_lrme_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return camx_lrme_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct v4l2_file_operations camx_lrme_fops = {
	.owner = THIS_MODULE,
	.open = camx_lrme_open,
	.release = camx_lrme_release,
	.poll = camss_camx_poll,
	.unlocked_ioctl = camx_lrme_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camx_lrme_compat_ioctl,
#endif
};

int camss_camx_lrme_register(struct camss *camss, struct camss_camx *camx)
{
	struct video_device *node;
	int ret;

	INIT_LIST_HEAD(&camx->lrme.devices);
	if (!camss->lrme)
		return 0;

	node = video_device_alloc();
	if (!node)
		return -ENOMEM;

	strscpy(node->name, "cam-lrme");
	node->dev_parent = camss->dev;
	node->fops = &camx_lrme_fops;
	node->release = video_device_release;
	video_set_drvdata(node, camx);
	ret = camss_camx_register_devnode(camx, node, CAMX_LRME_DEVICE_TYPE);
	if (ret)
		return ret;

	camx->lrme.hw = camss->lrme;
	camx->lrme.node = node;

	return 0;
}

void camss_camx_lrme_unregister(struct camss_camx *camx)
{
	if (camx->lrme.node)
		video_unregister_device(camx->lrme.node);
}

void camss_camx_lrme_release(struct camss_camx *camx)
{
	struct camx_lrme_device *dev, *next;

	list_for_each_entry_safe(dev, next, &camx->lrme.devices, entry)
		camx_lrme_destroy(camx, dev);
}
