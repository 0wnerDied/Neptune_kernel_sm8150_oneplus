// SPDX-License-Identifier: GPL-2.0-only
/* CamX JPEG device handles and asynchronous buffer completion. */

#include <linux/compat.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/iosys-map.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <uapi/linux/qcom-cam-isp.h>

#include "../cam-sync.h"
#include "camss-camx-jpeg.h"
#include "camss-camx-priv.h"

#define CAMX_JPEG_DEVICE_TYPE	(MEDIA_ENT_F_OLD_BASE + 5)
#define CAMX_JPEG_FLUSH_REQ	0x108
#define CAMX_JPEG_MAX_DEVICES	20
#define CAMX_JPEG_MAX_JOBS	32
#define CAMX_JPEG_FENCE_WAIT_MS	5000

struct camx_jpeg_version {
	u32 size;
	u32 type;
	struct cam_hw_version version;
};

struct camx_jpeg_caps {
	struct cam_iommu_handle iommu;
	struct cam_iommu_handle cdm_iommu;
	u32 num_encoder;
	u32 num_dma;
	struct camx_jpeg_version engines[CAMSS_JPEG_ENGINES];
};

struct camx_jpeg_flush {
	u64 version;
	s32 session_handle;
	s32 device_handle;
	u32 type;
	u32 reserved;
	u64 request_id;
};

struct camx_jpeg_device {
	struct list_head entry;
	struct camss_jpeg *hw;
	struct file *file;
	struct work_struct work;
	struct list_head jobs;
	/* Protect the queue and the active job against concurrent flush. */
	spinlock_t jobs_lock;
	struct camx_jpeg_job *active;
	unsigned int pending;
	enum camss_jpeg_engine kind;
	s32 session_handle;
	s32 device_handle;
};

static_assert(sizeof(struct camx_jpeg_caps) == 72);
static_assert(sizeof(struct camx_jpeg_flush) == 32);

int camss_camx_jpeg_prepare(struct camss *camss)
{
	camss->jpeg = camss_jpeg_get(camss->dev);

	return PTR_ERR_OR_ZERO(camss->jpeg);
}

struct device *camss_camx_jpeg_dma_dev(struct camss_camx *camx)
{
	return camss_jpeg_dma_device(camx->jpeg.hw);
}

static void camx_jpeg_job_free(struct camx_jpeg_job *job)
{
	unsigned int i;

	if (!IS_ERR_OR_NULL(job->input_fence))
		dma_fence_put(job->input_fence);
	if (!IS_ERR_OR_NULL(job->output_fence))
		dma_fence_put(job->output_fence);
	if (job->params)
		cam_crm_mem_put(job->params);

	for (i = 0; i < CAMSS_JPEG_MAX_PLANES; i++) {
		if (job->input[i].buffer)
			cam_crm_mem_put(job->input[i].buffer);
		if (job->output[i].buffer)
			cam_crm_mem_put(job->output[i].buffer);
	}

	kfree(job);
}

static int camx_jpeg_wait_input(const struct camx_jpeg_job *job)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(CAMX_JPEG_FENCE_WAIT_MS);
	int status;

	if (job->input_fence) {
		while (!(status = dma_fence_get_status(job->input_fence))) {
			if (READ_ONCE(job->cancelled))
				return -ECANCELED;
			if (time_after_eq(jiffies, deadline))
				return -ETIMEDOUT;

			dma_fence_wait_timeout(job->input_fence, false, msecs_to_jiffies(20));
		}
		if (status < 0)
			return status;
	}

	return READ_ONCE(job->cancelled) ? -ECANCELED : 0;
}

static void camx_jpeg_sync_planes(const struct camx_jpeg_plane *planes, bool for_device)
{
	unsigned int i, j;

	for (i = 0; i < CAMSS_JPEG_MAX_PLANES && planes[i].buffer; i++) {
		const struct cam_crm_dma_view *dma = &planes[i].dma;

		for (j = 0; j < i; j++)
			if (planes[j].dma.sgt == dma->sgt)
				break;
		if (j != i)
			continue;

		if (for_device)
			dma_sync_sgtable_for_device(dma->dev, dma->sgt, dma->direction);
		else
			dma_sync_sgtable_for_cpu(dma->dev, dma->sgt, dma->direction);
	}
}

static int camx_jpeg_process(struct camx_jpeg_device *dev, struct camx_jpeg_job *job,
			     u32 *size)
{
	int ret;

	ret = camx_jpeg_wait_input(job);
	if (ret)
		return ret;

	camx_jpeg_sync_planes(job->input, true);
	camx_jpeg_sync_planes(job->output, true);
	ret = camss_jpeg_run(dev->hw, dev->kind, &job->frame, &job->cancelled, size);
	camx_jpeg_sync_planes(job->output, false);

	return ret;
}

static int camx_jpeg_result(const struct camx_jpeg_job *job, s32 size)
{
	struct iosys_map map;
	int ret;

	ret = cam_crm_mem_cpu_begin(job->params, DMA_TO_DEVICE,
				    job->result_offset, sizeof(size), &map);
	if (ret)
		return ret;

	iosys_map_memcpy_to(&map, 0, &size, sizeof(size));

	return cam_crm_mem_cpu_end(job->params, DMA_TO_DEVICE);
}

static void camx_jpeg_worker(struct work_struct *work)
{
	struct camx_jpeg_device *dev = container_of(work, struct camx_jpeg_device, work);
	struct camx_jpeg_job *job;

	for (;;) {
		u32 size = 0;
		int ret, written;

		spin_lock(&dev->jobs_lock);
		job = list_first_entry_or_null(&dev->jobs, struct camx_jpeg_job, entry);
		if (job) {
			list_del(&job->entry);
			dev->active = job;
		}
		spin_unlock(&dev->jobs_lock);
		if (!job)
			return;

		ret = camx_jpeg_process(dev, job, &size);

		spin_lock(&dev->jobs_lock);
		if (READ_ONCE(job->cancelled))
			ret = -ECANCELED;
		dev->active = NULL;
		dev->pending--;
		spin_unlock(&dev->jobs_lock);

		written = camx_jpeg_result(job, ret ? -1 : (s32)size);
		cam_sync_fence_signal(job->output_fence, ret ?: written);
		camx_jpeg_job_free(job);
	}
}

static int camx_jpeg_enqueue(struct camx_jpeg_device *dev, struct cam_crm_memory *mem,
			     const struct cam_config_dev_cmd *config)
{
	struct camx_jpeg_job *job, *entry;
	int ret;

	job = kzalloc(sizeof(*job), GFP_KERNEL_ACCOUNT);
	if (!job)
		return -ENOMEM;

	ret = camx_jpeg_parse(mem, config, dev->kind, job);
	if (ret)
		goto free;

	spin_lock(&dev->jobs_lock);
	if (dev->pending >= CAMX_JPEG_MAX_JOBS) {
		ret = -EBUSY;
		goto unlock;
	}
	if (dev->active && dev->active->request_id == job->request_id) {
		ret = -EEXIST;
		goto unlock;
	}
	list_for_each_entry(entry, &dev->jobs, entry)
		if (entry->request_id == job->request_id) {
			ret = -EEXIST;
			goto unlock;
		}

	dev->pending++;
	list_add_tail(&job->entry, &dev->jobs);
	spin_unlock(&dev->jobs_lock);
	schedule_work(&dev->work);

	return 0;

unlock:
	spin_unlock(&dev->jobs_lock);
free:
	camx_jpeg_job_free(job);

	return ret;
}

static int camx_jpeg_cancel(struct camx_jpeg_device *dev, u64 request_id)
{
	struct camx_jpeg_job *job;

	guard(spinlock)(&dev->jobs_lock);
	if (dev->active && dev->active->request_id == request_id) {
		WRITE_ONCE(dev->active->cancelled, true);
		return 0;
	}

	list_for_each_entry(job, &dev->jobs, entry)
		if (job->request_id == request_id) {
			WRITE_ONCE(job->cancelled, true);
			return 0;
		}

	return -ENOENT;
}

static void camx_jpeg_stop(struct camx_jpeg_device *dev)
{
	struct camx_jpeg_job *job;

	scoped_guard(spinlock, &dev->jobs_lock) {
		if (dev->active)
			WRITE_ONCE(dev->active->cancelled, true);
		list_for_each_entry(job, &dev->jobs, entry)
			WRITE_ONCE(job->cancelled, true);
	}
	flush_work(&dev->work);
}

static int camx_jpeg_query(const struct cam_control *ctl)
{
	const struct camx_jpeg_caps caps = {
		.iommu = { .non_secure = CAM_CRM_JPEG_DMA_TOKEN, .secure = -1 },
		.cdm_iommu = { .non_secure = -1, .secure = -1 },
		.num_encoder = 1,
		.num_dma = 1,
		.engines = {
			[CAMSS_JPEG_ENCODER] = {
				.size = sizeof(struct camx_jpeg_version),
				.type = CAMSS_JPEG_ENCODER,
				.version = { .major = 4, .minor = 2 },
			},
			[CAMSS_JPEG_DMA] = {
				.size = sizeof(struct camx_jpeg_version),
				.type = CAMSS_JPEG_DMA,
				.version = { .major = 4, .minor = 2 },
			},
		},
	};
	struct cam_query_cap_cmd query;

	if (ctl->size != sizeof(query))
		return -EINVAL;
	if (copy_from_user(&query, u64_to_user_ptr(ctl->handle), sizeof(query)))
		return -EFAULT;
	if (query.handle_type != CAM_HANDLE_USER_POINTER || query.size != sizeof(caps))
		return -EINVAL;

	return copy_to_user(u64_to_user_ptr(query.caps_handle), &caps, sizeof(caps)) ?
		-EFAULT : 0;
}

static int camx_jpeg_acquire(struct camss_camx *camx, struct file *file,
			     const struct cam_control *ctl)
{
	struct camss_camx_file *owner = camx->owner;
	struct cam_acquire_dev_cmd cmd;
	struct camx_jpeg_device *dev;
	void __user *data = u64_to_user_ptr(ctl->handle);
	unsigned int count = 0;
	u32 type;
	int handle;

	if (ctl->size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, data, sizeof(cmd)))
		return -EFAULT;
	if (cmd.handle_type != CAM_HANDLE_USER_POINTER || cmd.num_resources > 1 ||
	    !cmd.resource_hdl)
		return -EINVAL;
	if (!camss_camx_handle_is_live(owner, cmd.session_handle, CAMX_SESSION_HANDLE))
		return -ENOENT;

	/* The HAL supplies just the device type. Per-frame geometry is in the packet. */
	if (copy_from_user(&type, u64_to_user_ptr(cmd.resource_hdl), sizeof(type)))
		return -EFAULT;
	if (type >= CAMSS_JPEG_ENGINES)
		return -EINVAL;

	list_for_each_entry(dev, &camx->jpeg.devices, entry)
		count++;
	if (count >= CAMX_JPEG_MAX_DEVICES)
		return -ENOSPC;

	dev = kzalloc(sizeof(*dev), GFP_KERNEL_ACCOUNT);
	if (!dev)
		return -ENOMEM;

	handle = camss_camx_handle_alloc(owner, CAMX_DEVICE_HANDLE, cmd.session_handle);
	if (handle < 0) {
		kfree(dev);
		return handle;
	}

	cmd.dev_handle = handle;
	if (copy_to_user(data, &cmd, sizeof(cmd))) {
		camss_camx_handle_drop(owner, handle);
		kfree(dev);
		return -EFAULT;
	}

	dev->hw = camx->jpeg.hw;
	dev->file = file;
	dev->kind = type;
	dev->session_handle = cmd.session_handle;
	dev->device_handle = handle;
	spin_lock_init(&dev->jobs_lock);
	INIT_LIST_HEAD(&dev->jobs);
	INIT_WORK(&dev->work, camx_jpeg_worker);
	list_add_tail(&dev->entry, &camx->jpeg.devices);

	return 0;
}

static struct camx_jpeg_device *camx_jpeg_find(struct camss_camx *camx, struct file *file,
					      s32 session, s32 handle)
{
	struct camx_jpeg_device *dev;

	list_for_each_entry(dev, &camx->jpeg.devices, entry)
		if (dev->file == file && dev->session_handle == session &&
		    dev->device_handle == handle)
			return dev;

	return NULL;
}

static void camx_jpeg_destroy(struct camss_camx *camx, struct camx_jpeg_device *dev)
{
	camx_jpeg_stop(dev);
	camss_camx_handle_drop(camx->owner, dev->device_handle);
	list_del(&dev->entry);
	kfree(dev);
}

static long camx_jpeg_ioctl(struct file *file, unsigned int ioctl, unsigned long arg)
{
	struct camss_camx *camx = video_drvdata(file);
	struct cam_start_stop_dev_cmd lifecycle;
	struct cam_config_dev_cmd config;
	struct camx_jpeg_device *dev;
	struct camx_jpeg_flush flush;
	struct cam_control ctl;
	void __user *data;

	if (ioctl != VIDIOC_CAM_CONTROL)
		return camss_camx_event_ioctl(file, ioctl, arg);
	if (copy_from_user(&ctl, (void __user *)arg, sizeof(ctl)))
		return -EFAULT;
	if (ctl.handle_type != CAM_HANDLE_USER_POINTER || !ctl.handle || ctl.reserved)
		return -EINVAL;

	guard(mutex)(&camx->lock);
	if (!camx->online)
		return -ENODEV;
	if (ctl.op_code == CAM_QUERY_CAP)
		return camx_jpeg_query(&ctl);
	if (!camx->owner || camx->owner->tgid != task_tgid(current))
		return -EACCES;
	if (ctl.op_code == CAM_ACQUIRE_DEV)
		return camx_jpeg_acquire(camx, file, &ctl);

	data = u64_to_user_ptr(ctl.handle);
	switch (ctl.op_code) {
	case CAM_CONFIG_DEV:
		if (ctl.size != sizeof(config))
			return -EINVAL;
		if (copy_from_user(&config, data, sizeof(config)))
			return -EFAULT;
		dev = camx_jpeg_find(camx, file, config.session_handle, config.dev_handle);
		return dev ? camx_jpeg_enqueue(dev, camx->owner->mem, &config) : -ENOENT;

	case CAMX_JPEG_FLUSH_REQ:
		if (ctl.size != sizeof(flush))
			return -EINVAL;
		if (copy_from_user(&flush, data, sizeof(flush)))
			return -EFAULT;
		if (flush.reserved || flush.type > 1 || (!flush.type && !flush.request_id))
			return -EINVAL;
		dev = camx_jpeg_find(camx, file, flush.session_handle, flush.device_handle);
		if (!dev)
			return -ENOENT;
		if (!flush.type)
			return camx_jpeg_cancel(dev, flush.request_id);
		camx_jpeg_stop(dev);
		return 0;

	case CAM_START_DEV:
	case CAM_STOP_DEV:
	case CAM_RELEASE_DEV:
		if (ctl.size != sizeof(lifecycle))
			return -EINVAL;
		if (copy_from_user(&lifecycle, data, sizeof(lifecycle)))
			return -EFAULT;
		dev = camx_jpeg_find(camx, file, lifecycle.session_handle, lifecycle.dev_handle);
		if (!dev)
			return ctl.op_code == CAM_START_DEV ? -EINVAL : -ENOENT;
		if (ctl.op_code == CAM_START_DEV)
			return 0;
		if (ctl.op_code == CAM_STOP_DEV)
			camx_jpeg_stop(dev);
		else
			camx_jpeg_destroy(camx, dev);
		return 0;

	default:
		return -ENOTTY;
	}
}

static int camx_jpeg_open(struct file *file)
{
	struct camss_camx *camx = video_drvdata(file);

	guard(mutex)(&camx->lock);
	return camx->online ? v4l2_fh_open(file) : -ENODEV;
}

static int camx_jpeg_close(struct file *file)
{
	struct camss_camx *camx = video_drvdata(file);
	struct camx_jpeg_device *dev, *tmp;

	scoped_guard(mutex, &camx->lock)
		list_for_each_entry_safe(dev, tmp, &camx->jpeg.devices, entry)
			if (dev->file == file)
				camx_jpeg_destroy(camx, dev);

	return v4l2_fh_release(file);
}

#ifdef CONFIG_COMPAT
static long camx_jpeg_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return camx_jpeg_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct v4l2_file_operations camx_jpeg_fops = {
	.owner = THIS_MODULE,
	.open = camx_jpeg_open,
	.release = camx_jpeg_close,
	.poll = camss_camx_poll,
	.unlocked_ioctl = camx_jpeg_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camx_jpeg_compat_ioctl,
#endif
};

int camss_camx_jpeg_register(struct camss *camss, struct camss_camx *camx)
{
	struct video_device *node;
	int ret;

	INIT_LIST_HEAD(&camx->jpeg.devices);
	if (!camss->jpeg)
		return 0;

	node = video_device_alloc();
	if (!node)
		return -ENOMEM;
	strscpy(node->name, "cam-jpeg");
	node->dev_parent = camss->dev;
	node->fops = &camx_jpeg_fops;
	node->release = video_device_release;
	video_set_drvdata(node, camx);
	ret = camss_camx_register_devnode(camx, node, CAMX_JPEG_DEVICE_TYPE);
	if (ret)
		return ret;

	camx->jpeg.hw = camss->jpeg;
	camx->jpeg.node = node;

	return 0;
}

void camss_camx_jpeg_unregister(struct camss_camx *camx)
{
	if (camx->jpeg.node)
		video_unregister_device(camx->jpeg.node);
}

void camss_camx_jpeg_release(struct camss_camx *camx)
{
	struct camx_jpeg_device *dev, *tmp;

	list_for_each_entry_safe(dev, tmp, &camx->jpeg.devices, entry)
		camx_jpeg_destroy(camx, dev);
}
