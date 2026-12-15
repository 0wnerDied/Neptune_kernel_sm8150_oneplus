// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm CamX IPE/BPS control and buffer ownership. */

#include <linux/bitfield.h>
#include <linux/compat.h>
#include <linux/sched/signal.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <media/v4l2-device.h>
#include <uapi/linux/qcom-cam-isp.h>

#include "camss-camx-icp-priv.h"

static_assert(sizeof(struct camx_icp_query_cap) == 176);
static_assert(offsetof(struct camx_icp_acquire_info, outputs) == 44);

int camss_camx_icp_prepare(struct camss *camss)
{
	camss->icp = camss_icp_get(camss->dev);
	return PTR_ERR_OR_ZERO(camss->icp);
}

struct device *camss_camx_icp_dma_dev(struct camss_camx *camx)
{
	return camss_icp_dma_device(camx->icp.hw);
}

static struct cam_hw_version camx_icp_version(u32 version)
{
	return (struct cam_hw_version) {
		.major = FIELD_GET(GENMASK(31, 24), version),
		.minor = FIELD_GET(GENMASK(23, 16), version),
		.incr = FIELD_GET(GENMASK(15, 0), version),
	};
}

static int camx_icp_query(struct camss_icp *hw, const struct cam_control *ctl)
{
	struct camx_icp_query_cap caps = {
		.device_iommu = { .non_secure = CAM_CRM_ICP_DMA_TOKEN, .secure = -1 },
		.cdm_iommu = { .non_secure = -1, .secure = -1 },
	};
	struct cam_query_cap_cmd query;
	struct camss_icp_caps actual;
	int ret;

	if (ctl->size != sizeof(query))
		return -EINVAL;
	if (copy_from_user(&query, u64_to_user_ptr(ctl->handle), sizeof(query)))
		return -EFAULT;
	if (query.handle_type != CAM_HANDLE_USER_POINTER || query.size != sizeof(caps))
		return -EINVAL;

	ret = camss_icp_query_caps(hw, &actual);
	if (ret)
		return ret;

	caps.firmware = camx_icp_version(actual.firmware);
	caps.api = camx_icp_version(actual.api);
	caps.num_ipe = actual.num_ipe;
	caps.num_bps = actual.num_bps;
	caps.devices[0] = (struct camx_icp_dev_version) {
		.type = CAMX_ICP_DEV_A5, .version = camx_icp_version(actual.a5),
	};
	caps.devices[1] = (struct camx_icp_dev_version) {
		.type = CAMX_ICP_DEV_IPE, .version = camx_icp_version(actual.ipe[0]),
	};
	caps.devices[2] = (struct camx_icp_dev_version) {
		.type = CAMX_ICP_DEV_BPS, .version = camx_icp_version(actual.bps),
	};
	caps.devices[3] = (struct camx_icp_dev_version) {
		.type = CAMX_ICP_DEV_IPE_CDM, .version = camx_icp_version(actual.cdm),
	};
	caps.devices[4] = (struct camx_icp_dev_version) {
		.type = CAMX_ICP_DEV_BPS_CDM, .version = camx_icp_version(actual.cdm),
	};

	return copy_to_user(u64_to_user_ptr(query.caps_handle), &caps, sizeof(caps)) ?
		-EFAULT : 0;
}

static bool camx_icp_image_size(u32 width, u32 height)
{
	return width && width <= ICP_MAX_DIMENSION && height && height <= ICP_MAX_DIMENSION;
}

static bool camx_icp_check_layout(const struct camss_icp_buffer_layout *layout)
{
	u32 stride = le32_to_cpu(layout->stride);
	u32 height = le32_to_cpu(layout->height);

	return stride <= ICP_MAX_STRIDE && height <= ICP_MAX_DIMENSION &&
	       !!stride == !!height;
}

static int camx_icp_check_images(struct camss_icp_image_desc *images,
				 unsigned int count, unsigned int first_output)
{
	unsigned int i, plane;
	bool output = false;

	for (i = 0; i < count; i++) {
		struct camss_icp_image_desc *desc = &images[i];
		u32 format = le32_to_cpu(desc->format);

		if (!format) {
			memset(desc, 0, sizeof(*desc));
			continue;
		}

		if (format >= 29 || format == 11 ||
		    !camx_icp_image_size(le32_to_cpu(desc->width), le32_to_cpu(desc->height)) ||
		    le32_to_cpu(desc->bayer_order) >= 4 ||
		    le32_to_cpu(desc->packing_alignment) > 1 ||
		    le32_to_cpu(desc->yuv422_order) >= 4 ||
		    le32_to_cpu(desc->byte_swap) > 1 ||
		    le32_to_cpu(desc->ubwc_version) > 2 ||
		    le32_to_cpu(desc->ubwc_lossy_mode) > 1 ||
		    !desc->buffers[0].stride)
			return -EINVAL;

		for (plane = 0; plane < CAMSS_ICP_FRAME_PLANES; plane++)
			if (!camx_icp_check_layout(&desc->buffers[plane]) ||
			    !camx_icp_check_layout(&desc->metadata[plane]))
				return -EINVAL;

		output |= i >= first_output;
	}

	return images[0].format && output ? 0 : -EINVAL;
}

int camx_icp_read_config(struct cam_crm_memory *mem, enum camss_icp_engine engine,
			u32 handle, size_t offset, size_t len, union camss_icp_config *config)
{
	size_t size = engine == CAMSS_ICP_BPS ? sizeof(config->bps) : sizeof(config->ipe);
	int ret;

	if (len != size)
		return -EINVAL;
	ret = camss_camx_read(mem, handle, offset, len, size, config);
	if (ret)
		return ret;

	if (engine == CAMSS_ICP_BPS) {
		if (config->bps.secure_mode)
			return -EOPNOTSUPP;
		config->bps.user_arg = 0;
		return camx_icp_check_images(config->bps.images, CAMSS_ICP_BPS_PORTS, 1);
	}

	if (config->ipe.secure_mode)
		return -EOPNOTSUPP;
	if (le32_to_cpu(config->ipe.max_batch_size) > CAMSS_ICP_MAX_BATCH ||
	    le32_to_cpu(config->ipe.margin_width) > ICP_MAX_DIMENSION ||
	    le32_to_cpu(config->ipe.margin_height) > ICP_MAX_DIMENSION ||
	    le32_to_cpu(config->ipe.topology) > 3)
		return -EINVAL;

	config->ipe.user_arg = 0;
	config->ipe.reserved = 0;
	return camx_icp_check_images(config->ipe.images, CAMSS_ICP_IPE_PORTS, 8);
}

static void camx_icp_destroy_device(struct camss_camx *camx, struct camx_icp_device *dev)
{
	camx_icp_jobs_stop(dev);
	camx_icp_jobs_release(dev);
	camx_icp_release_mappings(dev);
	camss_icp_session_destroy(camx->icp.hw, &dev->session);
	camss_icp_close(camx->icp.hw);
	camss_camx_handle_drop(camx->owner, dev->device_handle);
	list_del(&dev->entry);
	kfree(dev);
}

static int camx_icp_acquire(struct camss_camx *camx, struct file *file,
			    const struct cam_control *ctl)
{
	struct camss_camx_file *owner = camx->owner;
	struct camx_icp_acquire_info info;
	struct camx_icp_device *dev;
	struct cam_acquire_dev_cmd cmd;
	void __user *data = u64_to_user_ptr(ctl->handle);
	void __user *resource;
	size_t info_size;
	unsigned int i;
	u32 scratch;
	int dev_handle, ret;

	if (ctl->size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, data, sizeof(cmd)))
		return -EFAULT;
	if (cmd.handle_type != CAM_HANDLE_USER_POINTER || cmd.num_resources != 1 ||
	    !cmd.resource_hdl)
		return -EINVAL;
	if (!camss_camx_handle_is_live(owner, cmd.session_handle, CAMX_SESSION_HANDLE))
		return -ENOENT;

	resource = u64_to_user_ptr(cmd.resource_hdl);
	info_size = offsetof(struct camx_icp_acquire_info, outputs);
	if (copy_from_user(&info, resource, info_size))
		return -EFAULT;

	if (info.secure_mode || info.engine < CAMSS_ICP_BPS || info.engine > CAMSS_ICP_IPE_NON_RT)
		return -EOPNOTSUPP;
	if (!info.num_outputs || info.num_outputs > CAMX_ICP_MAX_OUTPUTS ||
	    !camx_icp_image_size(info.input.width, info.input.height) || info.config_handle <= 0)
		return -EINVAL;
	if (copy_from_user(info.outputs, resource + info_size,
			   array_size(info.num_outputs, sizeof(*info.outputs))))
		return -EFAULT;
	for (i = 0; i < info.num_outputs; i++)
		if (!camx_icp_image_size(info.outputs[i].width, info.outputs[i].height))
			return -EINVAL;

	dev = kzalloc(sizeof(*dev), GFP_KERNEL_ACCOUNT);
	if (!dev)
		return -ENOMEM;

	ret = camx_icp_read_config(owner->mem, info.engine, info.config_handle, 0,
				   info.config_size, &dev->config);
	if (ret)
		goto free_device;

	ret = camss_icp_open(camx->icp.hw, NULL);
	if (ret)
		goto free_device;

	ret = camss_icp_session_create(camx->icp.hw, info.engine, &dev->session);
	if (ret)
		goto close_icp;

	ret = camss_icp_session_configure(camx->icp.hw, &dev->session, &dev->config,
					  &dev->requirements);
	if (ret)
		goto destroy_session;

	dev_handle = camss_camx_handle_alloc(owner, CAMX_DEVICE_HANDLE, cmd.session_handle);
	if (dev_handle < 0) {
		ret = dev_handle;
		goto destroy_session;
	}

	cmd.dev_handle = dev_handle;
	scratch = dev->requirements.scratch_size;
	if (copy_to_user(resource, &scratch, sizeof(scratch)) ||
	    copy_to_user(data, &cmd, sizeof(cmd))) {
		ret = -EFAULT;
		goto drop_handle;
	}

	dev->lease = file;
	dev->hw = camx->icp.hw;
	dev->session_handle = cmd.session_handle;
	dev->device_handle = dev_handle;
	dev->state = CAMX_ICP_ACQUIRED;
	dev->active_config = dev->config;
	INIT_LIST_HEAD(&dev->mappings);
	camx_icp_jobs_init(dev);
	list_add_tail(&dev->entry, &camx->icp.devices);

	return 0;

drop_handle:
	camss_camx_handle_drop(owner, dev_handle);
destroy_session:
	camss_icp_session_destroy(camx->icp.hw, &dev->session);
close_icp:
	camss_icp_close(camx->icp.hw);
free_device:
	kfree(dev);
	return ret;
}

static struct camx_icp_device *camx_icp_find(struct camss_camx *camx,
					    struct file *file, s32 session, s32 handle)
{
	struct camx_icp_device *dev;

	list_for_each_entry(dev, &camx->icp.devices, entry)
		if (dev->lease == file && dev->session_handle == session &&
		    dev->device_handle == handle)
			return dev;

	return NULL;
}

static long camx_icp_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct camss_camx *camx = video_drvdata(file);
	struct cam_start_stop_dev_cmd lifecycle;
	struct cam_config_dev_cmd config;
	struct camx_icp_flush flush;
	struct camx_icp_device *dev;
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
		return camx_icp_query(camx->icp.hw, &ctl);
	if (!camx->owner || camx->owner->tgid != task_tgid(current))
		return -EACCES;
	if (ctl.op_code == CAM_ACQUIRE_DEV)
		return camx_icp_acquire(camx, file, &ctl);

	data = u64_to_user_ptr(ctl.handle);
	if (ctl.op_code == CAM_CONFIG_DEV) {
		if (ctl.size != sizeof(config))
			return -EINVAL;
		if (copy_from_user(&config, data, sizeof(config)))
			return -EFAULT;
		dev = camx_icp_find(camx, file, config.session_handle, config.dev_handle);
		return dev ? camx_icp_configure(dev, camx->owner->mem, &config) : -ENOENT;
	}
	if (ctl.op_code == CAMX_ICP_FLUSH_REQ) {
		if (ctl.size != sizeof(flush))
			return -EINVAL;
		if (copy_from_user(&flush, data, sizeof(flush)))
			return -EFAULT;
		if (flush.reserved || flush.type > 1)
			return -EINVAL;
		dev = camx_icp_find(camx, file, flush.session_handle, flush.device_handle);
		if (!dev)
			return -ENOENT;
		if (!flush.type)
			return flush.request_id ? camx_icp_job_cancel(dev, flush.request_id) : -EINVAL;

		camx_icp_jobs_stop(dev);
		ret = camss_icp_session_abort(camx->icp.hw, &dev->session);
		WRITE_ONCE(dev->stopping, false);
		return ret;
	}

	if (ctl.size != sizeof(lifecycle))
		return -EINVAL;
	if (copy_from_user(&lifecycle, data, sizeof(lifecycle)))
		return -EFAULT;

	dev = camx_icp_find(camx, file, lifecycle.session_handle, lifecycle.dev_handle);
	if (!dev)
		return -ENOENT;

	switch (ctl.op_code) {
	case CAM_START_DEV:
		if (dev->state != CAMX_ICP_ACQUIRED)
			return -EALREADY;
		WRITE_ONCE(dev->stopping, false);
		dev->state = CAMX_ICP_STARTED;
		return 0;
	case CAM_STOP_DEV:
		if (dev->state != CAMX_ICP_STARTED)
			return -EINVAL;
		camx_icp_jobs_stop(dev);
		ret = camss_icp_session_abort(camx->icp.hw, &dev->session);
		dev->state = CAMX_ICP_ACQUIRED;
		return ret;
	case CAM_RELEASE_DEV:
		camx_icp_destroy_device(camx, dev);
		return 0;
	default:
		return -ENOTTY;
	}
}

static int camx_icp_open(struct file *file)
{
	struct camss_camx *camx = video_drvdata(file);

	guard(mutex)(&camx->lock);
	return camx->online ? v4l2_fh_open(file) : -ENODEV;
}

static int camx_icp_release(struct file *file)
{
	struct camss_camx *camx = video_drvdata(file);
	struct camx_icp_device *dev, *tmp;

	scoped_guard(mutex, &camx->lock)
		list_for_each_entry_safe(dev, tmp, &camx->icp.devices, entry)
			if (dev->lease == file)
				camx_icp_destroy_device(camx, dev);

	return v4l2_fh_release(file);
}

#ifdef CONFIG_COMPAT
static long camx_icp_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return camx_icp_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct v4l2_file_operations camx_icp_fops = {
	.owner = THIS_MODULE,
	.open = camx_icp_open,
	.release = camx_icp_release,
	.poll = camss_camx_poll,
	.unlocked_ioctl = camx_icp_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camx_icp_compat_ioctl,
#endif
};

int camss_camx_icp_register(struct camss *camss, struct camss_camx *camx)
{
	struct video_device *node;
	int ret;

	INIT_LIST_HEAD(&camx->icp.devices);
	if (!camss->icp)
		return 0;

	node = video_device_alloc();
	if (!node)
		return -ENOMEM;

	strscpy(node->name, "cam-icp");
	node->dev_parent = camss->dev;
	node->fops = &camx_icp_fops;
	node->release = video_device_release;
	video_set_drvdata(node, camx);
	ret = camss_camx_register_devnode(camx, node, CAMX_ICP_DEVICE_TYPE);
	if (ret)
		return ret;

	camx->icp.hw = camss->icp;
	camx->icp.node = node;

	return 0;
}

void camss_camx_icp_unregister(struct camss_camx *camx)
{
	if (camx->icp.node)
		video_unregister_device(camx->icp.node);
}

void camss_camx_icp_release(struct camss_camx *camx)
{
	struct camx_icp_device *dev, *tmp;

	list_for_each_entry_safe(dev, tmp, &camx->icp.devices, entry)
		camx_icp_destroy_device(camx, dev);
}

