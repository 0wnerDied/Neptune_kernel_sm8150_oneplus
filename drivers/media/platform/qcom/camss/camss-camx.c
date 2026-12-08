// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm SM8150 CamX request manager ABI. */

#include <linux/compat.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/random.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/xarray.h>

#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>

#include <uapi/linux/qcom-cam-req-mgr.h>

#include "../cam-req-mgr-mem.h"
#include "camss-camx.h"
#include "camss.h"

#define CAM_CRM_MAX_EVENTS	30
#define CAM_CRM_MAX_SESSIONS	128
#define CAM_CRM_SESSION_SLOT	GENMASK(7, 0)
#define CAM_CRM_SESSION_TYPE	(2U << 8)
#define CAM_CRM_SESSION_RANDOM	16

struct camss_camx_file {
	struct v4l2_fh fh;
	struct cam_crm_memory *mem;
	struct xarray sessions;
	u32 next_slot;
};

struct camss_camx {
	struct media_device media;
	struct v4l2_device v4l2;
	struct video_device *video;
	struct camss_camx_cpas cpas;
	struct camss_camx_ife ife;
	/* Serialize open, ioctl and detachment of the native DMA device. */
	struct mutex lock;
	struct camss_camx_file *owner;
	bool online;
};

static int camss_camx_session(struct camss_camx_file *ctx,
			      const struct cam_control *ctl)
{
	void __user *arg = u64_to_user_ptr(ctl->handle);
	struct cam_req_mgr_session_info info;
	u32 handle;
	u32 slot;
	int ret;

	if (ctl->size != sizeof(info))
		return -EINVAL;
	if (copy_from_user(&info, arg, sizeof(info)))
		return -EFAULT;

	if (ctl->op_code == CAM_REQ_MGR_DESTROY_SESSION) {
		slot = info.session_hdl & CAM_CRM_SESSION_SLOT;
		handle = (u32)info.session_hdl & ~CAM_CRM_SESSION_SLOT;
		if (xa_load(&ctx->sessions, slot) != xa_mk_value(handle))
			return -ENOENT;
		xa_erase(&ctx->sessions, slot);
		return 0;
	}

	handle = (u32)get_random_u8() << CAM_CRM_SESSION_RANDOM |
		 CAM_CRM_SESSION_TYPE;
	ret = xa_alloc_cyclic(&ctx->sessions, &slot, xa_mk_value(handle),
			      XA_LIMIT(0, CAM_CRM_MAX_SESSIONS - 1),
			      &ctx->next_slot, GFP_KERNEL_ACCOUNT);
	if (ret < 0)
		return ret == -EBUSY ? -ENOSPC : ret;

	info.session_hdl = handle | slot;
	info.reserved = 0;
	if (copy_to_user(arg, &info, sizeof(info))) {
		xa_erase(&ctx->sessions, slot);
		return -EFAULT;
	}

	return 0;
}

static int camss_camx_open(struct file *file)
{
	struct video_device *video = video_devdata(file);
	struct camss_camx *camx = video_get_drvdata(video);
	const struct cam_crm_context context = {
		.dev = video->dev_parent,
		.token = CAM_CRM_DMA_TOKEN,
	};
	struct camss_camx_file *ctx;
	int ret;

	mutex_lock(&camx->lock);
	if (!camx->online) {
		ret = -ENODEV;
		goto unlock;
	}
	if (camx->owner) {
		ret = -EALREADY;
		goto unlock;
	}

	ctx = kzalloc_obj(*ctx, GFP_KERNEL_ACCOUNT);
	if (!ctx) {
		ret = -ENOMEM;
		goto unlock;
	}

	ctx->mem = cam_crm_mem_open(&context, 1);
	if (IS_ERR(ctx->mem)) {
		ret = PTR_ERR(ctx->mem);
		if (ret == -EPROBE_DEFER)
			ret = -ENODEV;
		kfree(ctx);
		goto unlock;
	}

	xa_init_flags(&ctx->sessions, XA_FLAGS_ALLOC);
	v4l2_fh_init(&ctx->fh, video);
	v4l2_fh_add(&ctx->fh, file);
	camx->owner = ctx;
	ret = 0;

unlock:
	mutex_unlock(&camx->lock);
	return ret;
}

static int camss_camx_release(struct file *file)
{
	struct camss_camx *camx = video_drvdata(file);
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camss_camx_file *ctx = container_of(fh, typeof(*ctx), fh);

	mutex_lock(&camx->lock);
	if (ctx->mem)
		cam_crm_mem_close(ctx->mem);
	camx->owner = NULL;
	mutex_unlock(&camx->lock);

	xa_destroy(&ctx->sessions);
	v4l2_fh_del(fh, file);
	v4l2_fh_exit(fh);
	kfree(ctx);

	return 0;
}

static long camss_camx_ioctl(struct file *file, unsigned int cmd,
			     unsigned long user_arg)
{
	struct camss_camx *camx = video_drvdata(file);
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camss_camx_file *ctx = container_of(fh, typeof(*ctx), fh);
	struct cam_control ctl;
	long ret;

	if (cmd != VIDIOC_CAM_CONTROL)
		return video_ioctl2(file, cmd, user_arg);
	if (copy_from_user(&ctl, (void __user *)user_arg, sizeof(ctl)))
		return -EFAULT;
	if (ctl.handle_type != CAM_HANDLE_USER_POINTER || !ctl.handle ||
	    ctl.reserved)
		return -EINVAL;

	mutex_lock(&camx->lock);
	if (!camx->online) {
		ret = -ENODEV;
	} else if (ctl.op_code == CAM_REQ_MGR_CREATE_SESSION ||
		   ctl.op_code == CAM_REQ_MGR_DESTROY_SESSION) {
		ret = camss_camx_session(ctx, &ctl);
	} else {
		ret = cam_crm_mem_ioctl(ctx->mem, &ctl);
		if (ret == -ENOIOCTLCMD)
			ret = -ENOTTY;
	}
	mutex_unlock(&camx->lock);

	return ret;
}

#ifdef CONFIG_COMPAT
static long camss_camx_compat_ioctl(struct file *file, unsigned int cmd,
				    unsigned long user_arg)
{
	return camss_camx_ioctl(file, cmd, (unsigned long)compat_ptr(user_arg));
}

long camss_camx_subdev_compat_ioctl(struct v4l2_subdev *sd, unsigned int cmd,
				    unsigned long arg)
{
	void __user *ptr = compat_ptr(arg);
	struct cam_control control;
	long ret;

	if (cmd != VIDIOC_CAM_CONTROL)
		return -ENOIOCTLCMD;
	if (copy_from_user(&control, ptr, sizeof(control)))
		return -EFAULT;

	ret = v4l2_subdev_call(sd, core, ioctl, cmd, &control);
	if (!ret && copy_to_user(ptr, &control, sizeof(control)))
		return -EFAULT;

	return ret;
}
#endif

static int camss_camx_subscribe(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub)
{
	if (sub->type != V4L_EVENT_CAM_REQ_MGR_EVENT ||
	    sub->id > V4L_EVENT_CAM_REQ_MGR_SOF_BOOT_TS)
		return -EINVAL;

	return v4l2_event_subscribe(fh, sub, CAM_CRM_MAX_EVENTS, NULL);
}

static __poll_t camss_camx_poll(struct file *file, struct poll_table_struct *wait)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);

	poll_wait(file, &fh->wait, wait);

	return v4l2_event_pending(fh) ? EPOLLPRI : 0;
}

static const struct v4l2_ioctl_ops camss_camx_ioctl_ops = {
	.vidioc_subscribe_event = camss_camx_subscribe,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations camss_camx_fops = {
	.owner = THIS_MODULE,
	.open = camss_camx_open,
	.release = camss_camx_release,
	.poll = camss_camx_poll,
	.unlocked_ioctl = camss_camx_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camss_camx_compat_ioctl,
#endif
};

static void camss_camx_free(struct v4l2_device *v4l2)
{
	struct camss_camx *camx = container_of(v4l2, typeof(*camx), v4l2);

	media_device_cleanup(&camx->media);
	mutex_destroy(&camx->lock);
	kfree(camx);
}

static int camss_camx_init(struct camss *camss)
{
	struct device *dev = camss->dev;
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct camss_camx *camx;
	struct video_device *video;
	int ret;

	if (!domain || !iommu_is_dma_domain(domain))
		return -ENODEV;

	camx = kzalloc_obj(*camx);
	if (!camx)
		return -ENOMEM;

	mutex_init(&camx->lock);
	camx->media.dev = dev;
	strscpy(camx->media.model, CAM_REQ_MGR_VNODE_NAME);
	strscpy(camx->media.driver_name, CAM_REQ_MGR_VNODE_NAME);
	media_device_init(&camx->media);
	camx->v4l2.mdev = &camx->media;
	camx->v4l2.release = camss_camx_free;
	ret = v4l2_device_register(dev, &camx->v4l2);
	if (ret) {
		camss_camx_free(&camx->v4l2);
		return ret;
	}

	video = video_device_alloc();
	if (!video) {
		ret = -ENOMEM;
		goto unregister_v4l2;
	}

	strscpy(video->name, CAM_REQ_MGR_VNODE_NAME);
	video->release = video_device_release;
	video->device_caps = V4L2_CAP_IO_MC;
	video->v4l2_dev = &camx->v4l2;
	video->fops = &camss_camx_fops;
	video->ioctl_ops = &camss_camx_ioctl_ops;
	video_set_drvdata(video, camx);
	ret = video_register_device(video, VFL_TYPE_VIDEO, -1);
	if (ret) {
		video_device_release(video);
		goto unregister_v4l2;
	}
	if (!video->entity.graph_obj.mdev) {
		ret = -ENOMEM;
		goto unregister_video;
	}

	/* The HAL enumerates entity 1 and opens the reported name in /dev. */
	video->entity.name = video_device_node_name(video);
	video->entity.function = MEDIA_ENT_F_OLD_BASE;
	ret = camss_camx_cpas_register(dev, &camx->v4l2, &camx->cpas);
	if (ret)
		goto unregister_video;

	ret = camss_camx_ife_register(camss, &camx->v4l2, &camx->ife);
	if (ret)
		goto unregister_video;

	camx->video = video;
	mutex_lock(&camx->lock);
	ret = media_device_register(&camx->media);
	if (!ret) {
		camss->camx = camx;
		camx->online = true;
	}
	mutex_unlock(&camx->lock);
	if (!ret)
		return 0;

unregister_video:
	video_unregister_device(video);
unregister_v4l2:
	v4l2_device_unregister(&camx->v4l2);
	v4l2_device_put(&camx->v4l2);

	return ret;
}

void camss_camx_register(struct camss *camss)
{
	int ret;

	if (camss->res->version != CAMSS_8150)
		return;

	ret = camss_camx_init(camss);
	if (ret)
		dev_warn(camss->dev, "CamX request manager unavailable: %pe\n",
			 ERR_PTR(ret));
}

void camss_camx_unregister(struct camss *camss)
{
	struct camss_camx *camx = camss->camx;

	if (!camx)
		return;

	camss->camx = NULL;
	mutex_lock(&camx->lock);
	camx->online = false;
	if (camx->owner) {
		cam_crm_mem_close(camx->owner->mem);
		camx->owner->mem = NULL;
	}
	mutex_unlock(&camx->lock);

	media_device_unregister(&camx->media);
	video_unregister_device(camx->video);
	v4l2_device_unregister(&camx->v4l2);
	v4l2_device_put(&camx->v4l2);
}
