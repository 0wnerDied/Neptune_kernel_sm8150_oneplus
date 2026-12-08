// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm CamX face detection control and frame ownership. */

#include <linux/bitfield.h>
#include <linux/compat.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/iosys-map.h>
#include <linux/jiffies.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <uapi/linux/qcom-cam-isp.h>

#include "../cam-sync.h"
#include "camss-camx-fd.h"
#include "camss-camx-priv.h"

#define CAMX_FD_DEVICE_TYPE	(MEDIA_ENT_F_OLD_BASE + 6)
#define CAMX_FD_FLUSH_REQ	0x108
#define CAMX_FD_MODE_DETECT	BIT(0)
#define CAMX_FD_MODE_PYRAMID	BIT(1)
#define CAMX_FD_MAX_JOBS		32
#define CAMX_FD_FENCE_WAIT_MS	5000

struct camx_fd_caps {
	struct cam_iommu_handle device_iommu;
	struct cam_iommu_handle cdm_iommu;
	struct cam_hw_version core;
	struct cam_hw_version wrapper;
	u32 raw_results;
	u32 modes;
	u64 reserved[2];
};

struct camx_fd_acquire {
	struct camx_fd_vote vote;
	u32 priority;
	u32 mode;
	u32 raw_results;
	u32 reserved[13];
};

struct camx_fd_flush {
	u64 version;
	s32 session;
	s32 device;
	u32 type;
	u32 reserved;
	s64 request_id;
};

struct camx_fd_job {
	struct list_head entry;
	struct camx_fd_request req;
	struct camss_fd_results results;
	__le32 raw[CAMSS_FD_RAW_WORDS];
	bool cancelled;
};

struct camx_fd_device {
	struct list_head entry;
	struct file *lease;
	struct camss_fd *hw;
	struct camx_fd_vote vote;
	struct work_struct work;
	struct list_head jobs;
	spinlock_t jobs_lock;
	struct camx_fd_job *active;
	wait_queue_head_t idle;
	unsigned int pending;
	s32 session;
	s32 handle;
	bool started;
};

static_assert(sizeof(struct camx_fd_caps) == 72);
static_assert(sizeof(struct camx_fd_acquire) == 112);
static_assert(sizeof(struct camx_fd_flush) == 32);
static_assert(sizeof(struct camss_fd_results) == 576);

int camss_camx_fd_prepare(struct camss *camss)
{
	camss->fd = camss_fd_get(camss->dev);
	return PTR_ERR_OR_ZERO(camss->fd);
}

struct device *camss_camx_fd_dma_dev(struct camss_camx *camx)
{
	return camss_fd_dma_device(camx->fd.hw);
}

static int camx_fd_query(struct camss_fd *hw, const struct cam_control *ctl)
{
	struct camx_fd_caps caps = {
		.device_iommu = { .non_secure = CAM_CRM_FD_DMA_TOKEN, .secure = -1 },
		.cdm_iommu = { .non_secure = -1, .secure = -1 },
		.raw_results = 1,
		.modes = CAMX_FD_MODE_DETECT | CAMX_FD_MODE_PYRAMID,
	};
	struct cam_query_cap_cmd query;
	struct camss_fd_caps actual;
	int ret;

	if (ctl->size != sizeof(query))
		return -EINVAL;
	if (copy_from_user(&query, u64_to_user_ptr(ctl->handle), sizeof(query)))
		return -EFAULT;
	if (query.handle_type != CAM_HANDLE_USER_POINTER || query.size != sizeof(caps) ||
	    !query.caps_handle)
		return -EINVAL;

	ret = camss_fd_get_caps(hw, &actual);
	if (ret)
		return ret;

	caps.core.major = FIELD_GET(GENMASK(11, 8), actual.core);
	caps.core.minor = FIELD_GET(GENMASK(7, 4), actual.core);
	caps.core.incr = FIELD_GET(GENMASK(3, 0), actual.core);
	caps.wrapper.major = FIELD_GET(GENMASK(31, 28), actual.wrapper);
	caps.wrapper.minor = FIELD_GET(GENMASK(27, 16), actual.wrapper);
	caps.wrapper.incr = FIELD_GET(GENMASK(15, 0), actual.wrapper);

	return copy_to_user(u64_to_user_ptr(query.caps_handle), &caps, sizeof(caps)) ?
		-EFAULT : 0;
}

static void camx_fd_finish(struct camx_fd_job *job, bool signal, int error)
{
	unsigned int i;

	for (i = 0; i < CAMX_FD_PORTS; i++) {
		struct camx_fd_buffer *buf = &job->req.buffers[i];

		if (signal && i != CAMX_FD_INPUT && buf->fence)
			cam_sync_fence_signal(buf->fence, error);
		dma_fence_put(buf->fence);
		if (buf->mem)
			cam_crm_mem_put(buf->mem);
	}
}

static int camx_fd_wait_input(const struct camx_fd_job *job)
{
	struct dma_fence *in = job->req.buffers[CAMX_FD_INPUT].fence;
	unsigned long deadline = jiffies + msecs_to_jiffies(CAMX_FD_FENCE_WAIT_MS);
	int status;

	if (in) {
		while (!(status = dma_fence_get_status(in))) {
			if (READ_ONCE(job->cancelled))
				return -ECANCELED;
			if (time_after_eq(jiffies, deadline))
				return -ETIMEDOUT;
			dma_fence_wait_timeout(in, false, msecs_to_jiffies(20));
		}
		if (status < 0)
			return status;
	}

	return READ_ONCE(job->cancelled) ? -ECANCELED : 0;
}

static void camx_fd_sync_for_device(const struct camx_fd_buffer *buf)
{
	const struct cam_crm_dma_view *dma = &buf->dma;

	dma_sync_sgtable_for_device(dma->dev, dma->sgt, dma->direction);
}

static void camx_fd_sync_for_cpu(const struct camx_fd_buffer *buf)
{
	const struct cam_crm_dma_view *dma = &buf->dma;

	dma_sync_sgtable_for_cpu(dma->dev, dma->sgt, dma->direction);
}

static int camx_fd_copy_output(const struct camx_fd_buffer *buf, const void *data,
				size_t size, enum dma_data_direction direction)
{
	struct iosys_map map;
	int ret;

	ret = cam_crm_mem_cpu_begin(buf->mem, direction, buf->offset, size, &map);
	if (ret)
		return ret;
	iosys_map_memcpy_to(&map, 0, data, size);

	return cam_crm_mem_cpu_end(buf->mem, direction);
}

static int camx_fd_run(struct camx_fd_device *dev, struct camx_fd_job *job)
{
	const struct camx_fd_buffer *buf = job->req.buffers;
	int ret;

	ret = camx_fd_wait_input(job);
	if (ret)
		return ret;

	camx_fd_sync_for_device(&buf[CAMX_FD_INPUT]);
	camx_fd_sync_for_device(&buf[CAMX_FD_RESULTS]);
	camx_fd_sync_for_device(&buf[CAMX_FD_WORK]);
	ret = camss_fd_process(dev->hw, &job->req.frame, &job->cancelled, &job->results,
				job->req.raw ? job->raw : NULL);
	camx_fd_sync_for_cpu(&buf[CAMX_FD_INPUT]);
	camx_fd_sync_for_cpu(&buf[CAMX_FD_RESULTS]);
	camx_fd_sync_for_cpu(&buf[CAMX_FD_WORK]);
	if (ret)
		return ret;

	ret = camx_fd_copy_output(&buf[CAMX_FD_RESULTS], &job->results,
				   sizeof(job->results), DMA_BIDIRECTIONAL);
	if (!ret && job->req.raw)
		ret = camx_fd_copy_output(&buf[CAMX_FD_RAW], job->raw, sizeof(job->raw),
					   DMA_TO_DEVICE);

	return ret;
}

static void camx_fd_worker(struct work_struct *work)
{
	struct camx_fd_device *dev = container_of(work, struct camx_fd_device, work);
	struct camx_fd_job *job;
	int ret;

	for (;;) {
		spin_lock(&dev->jobs_lock);
		job = list_first_entry_or_null(&dev->jobs, struct camx_fd_job, entry);
		if (job) {
			list_del(&job->entry);
			WRITE_ONCE(dev->active, job);
		}
		spin_unlock(&dev->jobs_lock);
		if (!job)
			return;

		ret = camx_fd_run(dev, job);
		camx_fd_finish(job, true, READ_ONCE(job->cancelled) ? -ECANCELED : ret);
		spin_lock(&dev->jobs_lock);
		WRITE_ONCE(dev->active, NULL);
		dev->pending--;
		spin_unlock(&dev->jobs_lock);
		wake_up_all(&dev->idle);
		kfree(job);
	}
}

static void camx_fd_flush_jobs(struct camx_fd_device *dev, u64 id)
{
	struct camx_fd_job *job, *tmp, *active = NULL;
	LIST_HEAD(cancelled);

	spin_lock(&dev->jobs_lock);
	if (dev->active && (!id || dev->active->req.id == id)) {
		active = dev->active;
		WRITE_ONCE(active->cancelled, true);
	}
	list_for_each_entry_safe(job, tmp, &dev->jobs, entry) {
		if (!id || job->req.id == id) {
			list_move_tail(&job->entry, &cancelled);
			dev->pending--;
		}
	}
	spin_unlock(&dev->jobs_lock);

	list_for_each_entry_safe(job, tmp, &cancelled, entry) {
		list_del(&job->entry);
		camx_fd_finish(job, true, -ECANCELED);
		kfree(job);
	}

	if (!id)
		flush_work(&dev->work);
	else if (active)
		wait_event(dev->idle, READ_ONCE(dev->active) != active);
}

static int camx_fd_enqueue(struct camx_fd_device *dev, struct camx_fd_job *job)
{
	struct camx_fd_job *queued;

	guard(spinlock)(&dev->jobs_lock);
	if (dev->pending >= CAMX_FD_MAX_JOBS)
		return -EBUSY;
	if (dev->active && dev->active->req.id == job->req.id)
		return -EALREADY;
	list_for_each_entry(queued, &dev->jobs, entry)
		if (queued->req.id == job->req.id)
			return -EALREADY;

	list_add_tail(&job->entry, &dev->jobs);
	dev->pending++;

	return 0;
}

static int camx_fd_configure(struct camx_fd_device *dev, struct cam_crm_memory *mem,
			      const struct cam_config_dev_cmd *config)
{
	struct camx_fd_job *job;
	int ret;

	job = kzalloc(sizeof(*job), GFP_KERNEL_ACCOUNT);
	if (!job)
		return -ENOMEM;

	ret = camx_fd_parse_request(mem, config, &dev->vote, &job->req);
	if (!ret)
		ret = camx_fd_enqueue(dev, job);
	if (ret) {
		camx_fd_finish(job, false, 0);
		kfree(job);
		return ret;
	}

	if (dev->started)
		queue_work(system_freezable_wq, &dev->work);

	return 0;
}

static int camx_fd_acquire(struct camss_camx *camx, struct file *file,
			    const struct cam_control *ctl)
{
	struct camss_camx_file *owner = camx->owner;
	void __user *arg = u64_to_user_ptr(ctl->handle);
	struct camx_fd_device *dev;
	struct cam_acquire_dev_cmd cmd;
	struct camx_fd_acquire info;
	int handle;

	if (ctl->size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	if (cmd.handle_type != CAM_HANDLE_USER_POINTER || cmd.num_resources != 1 ||
	    !cmd.resource_hdl)
		return -EINVAL;
	if (!camss_camx_handle_is_live(owner, cmd.session_handle, CAMX_SESSION_HANDLE))
		return -ENOENT;
	if (copy_from_user(&info, u64_to_user_ptr(cmd.resource_hdl), sizeof(info)))
		return -EFAULT;
	if ((info.mode != CAMX_FD_MODE_DETECT && info.mode != CAMX_FD_MODE_PYRAMID) ||
	    info.priority > 1 || info.raw_results > 1)
		return -EINVAL;
	if (info.vote.clock > CAMSS_FD_MAX_CLOCK || info.vote.bandwidth > CAMSS_FD_MAX_BANDWIDTH)
		return -ERANGE;

	dev = kzalloc(sizeof(*dev), GFP_KERNEL_ACCOUNT);
	if (!dev)
		return -ENOMEM;

	handle = camss_camx_handle_alloc(owner, CAMX_DEVICE_HANDLE, cmd.session_handle);
	if (handle < 0) {
		kfree(dev);
		return handle;
	}
	cmd.dev_handle = handle;
	if (copy_to_user(arg, &cmd, sizeof(cmd))) {
		camss_camx_handle_drop(owner, handle);
		kfree(dev);
		return -EFAULT;
	}

	dev->lease = file;
	dev->hw = camx->fd.hw;
	dev->vote = info.vote;
	dev->session = cmd.session_handle;
	dev->handle = handle;
	spin_lock_init(&dev->jobs_lock);
	init_waitqueue_head(&dev->idle);
	INIT_WORK(&dev->work, camx_fd_worker);
	INIT_LIST_HEAD(&dev->jobs);
	list_add_tail(&dev->entry, &camx->fd.devices);

	return 0;
}

static void camx_fd_destroy(struct camss_camx *camx, struct camx_fd_device *dev)
{
	camx_fd_flush_jobs(dev, 0);
	camss_camx_handle_drop(camx->owner, dev->handle);
	list_del(&dev->entry);
	kfree(dev);
}

static struct camx_fd_device *camx_fd_find(struct camss_camx *camx, struct file *file,
					   s32 session, s32 handle)
{
	struct camx_fd_device *dev;

	list_for_each_entry(dev, &camx->fd.devices, entry)
		if (dev->lease == file && dev->session == session && dev->handle == handle)
			return dev;

	return NULL;
}

static long camx_fd_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct camss_camx *camx = video_drvdata(file);
	struct cam_start_stop_dev_cmd lifecycle;
	struct cam_config_dev_cmd config;
	struct camx_fd_flush flush;
	struct camx_fd_device *dev;
	struct cam_control ctl;
	void __user *data;

	if (cmd != VIDIOC_CAM_CONTROL)
		return -ENOTTY;
	if (copy_from_user(&ctl, (void __user *)arg, sizeof(ctl)))
		return -EFAULT;
	if (ctl.handle_type != CAM_HANDLE_USER_POINTER || !ctl.handle || ctl.reserved)
		return -EINVAL;

	guard(mutex)(&camx->lock);
	if (!camx->online)
		return -ENODEV;
	if (ctl.op_code == CAM_QUERY_CAP)
		return camx_fd_query(camx->fd.hw, &ctl);
	if (!camx->owner || camx->owner->tgid != task_tgid(current))
		return -EACCES;
	if (ctl.op_code == CAM_ACQUIRE_DEV)
		return camx_fd_acquire(camx, file, &ctl);

	data = u64_to_user_ptr(ctl.handle);
	if (ctl.op_code == CAM_CONFIG_DEV) {
		if (ctl.size != sizeof(config))
			return -EINVAL;
		if (copy_from_user(&config, data, sizeof(config)))
			return -EFAULT;
		dev = camx_fd_find(camx, file, config.session_handle, config.dev_handle);
		return dev ? camx_fd_configure(dev, camx->owner->mem, &config) : -ENOENT;
	}
	if (ctl.op_code == CAMX_FD_FLUSH_REQ) {
		if (ctl.size != sizeof(flush))
			return -EINVAL;
		if (copy_from_user(&flush, data, sizeof(flush)))
			return -EFAULT;
		if (flush.reserved || flush.type > 1 || (!flush.type && flush.request_id <= 0))
			return -EINVAL;
		dev = camx_fd_find(camx, file, flush.session, flush.device);
		if (!dev)
			return -ENOENT;
		camx_fd_flush_jobs(dev, flush.type ? 0 : flush.request_id);
		return 0;
	}

	if (ctl.size != sizeof(lifecycle))
		return -EINVAL;
	if (copy_from_user(&lifecycle, data, sizeof(lifecycle)))
		return -EFAULT;
	dev = camx_fd_find(camx, file, lifecycle.session_handle, lifecycle.dev_handle);
	if (!dev)
		return -ENOENT;

	switch (ctl.op_code) {
	case CAM_START_DEV:
		if (dev->started)
			return -EALREADY;
		dev->started = true;
		queue_work(system_freezable_wq, &dev->work);
		return 0;
	case CAM_STOP_DEV:
		if (!dev->started)
			return -EINVAL;
		dev->started = false;
		camx_fd_flush_jobs(dev, 0);
		return 0;
	case CAM_RELEASE_DEV:
		camx_fd_destroy(camx, dev);
		return 0;
	default:
		return -ENOTTY;
	}
}

static int camx_fd_open(struct file *file)
{
	struct camss_camx *camx = video_drvdata(file);

	guard(mutex)(&camx->lock);
	return camx->online ? v4l2_fh_open(file) : -ENODEV;
}

static int camx_fd_release(struct file *file)
{
	struct camss_camx *camx = video_drvdata(file);
	struct camx_fd_device *dev, *tmp;

	scoped_guard(mutex, &camx->lock)
		list_for_each_entry_safe(dev, tmp, &camx->fd.devices, entry)
			if (dev->lease == file)
				camx_fd_destroy(camx, dev);

	return v4l2_fh_release(file);
}

#ifdef CONFIG_COMPAT
static long camx_fd_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return camx_fd_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct v4l2_file_operations camx_fd_fops = {
	.owner = THIS_MODULE,
	.open = camx_fd_open,
	.release = camx_fd_release,
	.unlocked_ioctl = camx_fd_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camx_fd_compat_ioctl,
#endif
};

int camss_camx_fd_register(struct camss *camss, struct camss_camx *camx)
{
	struct video_device *node;
	int ret;

	INIT_LIST_HEAD(&camx->fd.devices);
	if (!camss->fd)
		return 0;

	node = video_device_alloc();
	if (!node)
		return -ENOMEM;

	strscpy(node->name, "cam-fd");
	node->dev_parent = camss->dev;
	node->fops = &camx_fd_fops;
	node->release = video_device_release;
	video_set_drvdata(node, camx);
	ret = camss_camx_register_devnode(camx, node, CAMX_FD_DEVICE_TYPE);
	if (ret)
		return ret;

	camx->fd.hw = camss->fd;
	camx->fd.node = node;

	return 0;
}

void camss_camx_fd_unregister(struct camss_camx *camx)
{
	if (camx->fd.node)
		video_unregister_device(camx->fd.node);
}

void camss_camx_fd_release(struct camss_camx *camx)
{
	struct camx_fd_device *dev, *tmp;

	list_for_each_entry_safe(dev, tmp, &camx->fd.devices, entry)
		camx_fd_destroy(camx, dev);
}
