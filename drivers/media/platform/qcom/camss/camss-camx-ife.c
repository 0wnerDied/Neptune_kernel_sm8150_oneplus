// SPDX-License-Identifier: GPL-2.0-only

#include <linux/uaccess.h>
#include <media/v4l2-device.h>

#include "camss-camx.h"
#include "camss.h"

#define CAM_IFE_DEVICE_TYPE	(MEDIA_ENT_F_OLD_BASE + 2)

static long camss_camx_ife_ioctl(struct v4l2_subdev *sd, unsigned int cmd,
				 void *arg)
{
	struct camss_camx_ife *ife = container_of(sd, typeof(*ife), subdev);
	const struct cam_control *control = arg;
	struct cam_query_cap_cmd query;

	if (cmd != VIDIOC_CAM_CONTROL || control->op_code != CAM_QUERY_CAP)
		return -ENOIOCTLCMD;
	if (control->size != sizeof(query) ||
	    control->handle_type != CAM_HANDLE_USER_POINTER || control->reserved)
		return -EINVAL;
	if (copy_from_user(&query, u64_to_user_ptr(control->handle), sizeof(query)))
		return -EFAULT;
	if (query.size != sizeof(ife->caps) || query.handle_type != CAM_HANDLE_USER_POINTER)
		return -EINVAL;
	if (copy_to_user(u64_to_user_ptr(query.caps_handle), &ife->caps, sizeof(ife->caps)))
		return -EFAULT;

	return 0;
}

static const struct v4l2_subdev_core_ops camss_camx_ife_core_ops = {
	.ioctl = camss_camx_ife_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camss_camx_subdev_compat_ioctl,
#endif
};

static const struct v4l2_subdev_ops camss_camx_ife_ops = {
	.core = &camss_camx_ife_core_ops,
};

int camss_camx_ife_register(struct camss *camss, struct v4l2_device *v4l2,
			    struct camss_camx_ife *ife)
{
	struct cam_isp_query_cap_cmd *caps = &ife->caps;
	struct v4l2_subdev *sd = &ife->subdev;
	unsigned int i;
	int ret;

	caps->device_iommu.non_secure = CAM_CRM_DMA_TOKEN;
	caps->device_iommu.secure = -1;
	caps->cdm_iommu.non_secure = -1;
	caps->cdm_iommu.secure = -1;
	for (i = 0; i < camss->res->vfe_num; i++) {
		struct vfe_device *vfe = &camss->vfe[i];

		if (!vfe->res->camif_wm || vfe_is_lite(vfe))
			continue;
		if (caps->num_dev == ARRAY_SIZE(caps->dev_caps))
			return -EOVERFLOW;

		/* The legacy IFE ABI reports the v17x family on Titan 175. */
		caps->dev_caps[caps->num_dev++] = (struct cam_isp_dev_cap_info) {
			.hw_type = CAM_ISP_HW_IFE,
			.hw_version = { .major = 1, .minor = 7 },
		};
	}
	if (!caps->num_dev)
		return -ENODEV;

	v4l2_subdev_init(sd, &camss_camx_ife_ops);
	strscpy(sd->name, "cam-isp");
	sd->owner = THIS_MODULE;
	sd->dev = camss->dev;
	sd->flags = V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->entity.function = CAM_IFE_DEVICE_TYPE;
	ret = v4l2_device_register_subdev(v4l2, sd);
	if (ret)
		return ret;

	ret = v4l2_device_register_subdev_node(sd);
	if (ret) {
		v4l2_device_unregister_subdev(sd);
		return ret;
	}

	sd->entity.name = video_device_node_name(sd->devnode);
	return 0;
}
