// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/compat.h>
#include <linux/io.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/uaccess.h>

#include <media/v4l2-device.h>

#include "camss-camx.h"

#define CAM_CPAS_DEVICE_TYPE	(MEDIA_ENT_F_OLD_BASE + 7)
#define CAM_FAMILY_CPAS_SS	2

#define TITAN_VERSION		0x0
#define CPAS_VERSION		0x4
#define TITAN_CAPABILITY	0x8

static long camss_camx_cpas_ioctl(struct v4l2_subdev *sd,
				  unsigned int cmd, void *arg)
{
	struct camss_camx_cpas *cpas = container_of(sd, typeof(*cpas), subdev);
	const struct cam_control *control = arg;

	if (cmd != VIDIOC_CAM_CONTROL)
		return -ENOIOCTLCMD;
	if (control->op_code != CAM_QUERY_CAP ||
	    control->size != sizeof(cpas->caps) ||
	    control->handle_type != CAM_HANDLE_USER_POINTER)
		return -EINVAL;

	if (copy_to_user(u64_to_user_ptr(control->handle), &cpas->caps,
			 sizeof(cpas->caps)))
		return -EFAULT;

	return 0;
}

#ifdef CONFIG_COMPAT
static long camss_camx_cpas_compat_ioctl(struct v4l2_subdev *sd,
					 unsigned int cmd, unsigned long arg)
{
	void __user *ptr = compat_ptr(arg);
	struct cam_control control;
	int ret;

	if (cmd != VIDIOC_CAM_CONTROL)
		return -ENOIOCTLCMD;
	if (copy_from_user(&control, ptr, sizeof(control)))
		return -EFAULT;

	ret = camss_camx_cpas_ioctl(sd, cmd, &control);
	if (!ret && copy_to_user(ptr, &control, sizeof(control)))
		return -EFAULT;

	return ret;
}
#endif

static const struct v4l2_subdev_core_ops camss_camx_cpas_core_ops = {
	.ioctl = camss_camx_cpas_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camss_camx_cpas_compat_ioctl,
#endif
};

static const struct v4l2_subdev_ops camss_camx_cpas_ops = {
	.core = &camss_camx_cpas_core_ops,
};

static int camss_camx_cpas_read_caps(struct device *dev,
				     struct cam_cpas_query_cap *caps)
{
	struct resource *resource;
	void __iomem *base;
	struct clk *ahb;
	u32 titan, cpas;
	int ret;

	resource = platform_get_resource_byname(to_platform_device(dev),
						IORESOURCE_MEM, "cpas");
	if (!resource || resource_size(resource) < TITAN_CAPABILITY + sizeof(u32))
		return -EINVAL;

	base = devm_ioremap_resource(dev, resource);
	if (IS_ERR(base))
		return PTR_ERR(base);

	ahb = devm_clk_get(dev, "cpas_ahb");
	if (IS_ERR(ahb))
		return PTR_ERR(ahb);

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ahb);
	if (ret)
		goto put_pm;

	titan = readl(base + TITAN_VERSION);
	cpas = readl(base + CPAS_VERSION);
	caps->reserved = readl(base + TITAN_CAPABILITY);

	clk_disable_unprepare(ahb);
put_pm:
	pm_runtime_put(dev);
	if (ret)
		return ret;

	caps->camera_family = CAM_FAMILY_CPAS_SS;
	caps->camera_version.major = FIELD_GET(GENMASK(23, 16), titan);
	caps->camera_version.minor = FIELD_GET(GENMASK(15, 8), titan);
	caps->camera_version.incr = FIELD_GET(GENMASK(7, 0), titan);
	caps->cpas_version.major = FIELD_GET(GENMASK(31, 28), cpas);
	caps->cpas_version.minor = FIELD_GET(GENMASK(27, 16), cpas);
	caps->cpas_version.incr = FIELD_GET(GENMASK(15, 0), cpas);

	if (caps->camera_version.major != 1 || caps->camera_version.minor != 7 ||
	    caps->camera_version.incr != 5 || caps->cpas_version.major != 1)
		return -ENODEV;

	return 0;
}

int camss_camx_cpas_register(struct device *dev, struct v4l2_device *v4l2,
			     struct camss_camx_cpas *cpas)
{
	struct v4l2_subdev *sd = &cpas->subdev;
	int ret;

	ret = camss_camx_cpas_read_caps(dev, &cpas->caps);
	if (ret)
		return ret;

	v4l2_subdev_init(sd, &camss_camx_cpas_ops);
	strscpy(sd->name, "cam-cpas");
	sd->owner = THIS_MODULE;
	sd->dev = dev;
	sd->flags = V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->entity.function = CAM_CPAS_DEVICE_TYPE;

	/* Its device node keeps the containing legacy V4L2 device alive. */
	ret = v4l2_device_register_subdev(v4l2, sd);
	if (ret)
		return ret;

	ret = v4l2_device_register_subdev_nodes(v4l2);
	if (ret) {
		v4l2_device_unregister_subdev(sd);
		return ret;
	}

	sd->entity.name = video_device_node_name(sd->devnode);
	return 0;
}
