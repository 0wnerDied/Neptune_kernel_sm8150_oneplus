// SPDX-License-Identifier: GPL-2.0-only
/* CamX access to the OnePlus 7 Pro telephoto sensor. */

#include <linux/compat.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pid.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>

#include <media/i2c/s5k3m5.h>
#include <media/v4l2-ctrls.h>

#include <uapi/linux/qcom-cam-req-mgr.h>
#include <uapi/linux/qcom-cam-sensor.h>

#include "camss.h"
#include "camss-camx-priv.h"

#define CAMX_SENSOR_ENTITY	(MEDIA_ENT_F_OLD_BASE + 1)
#define GUAC_TELEPHOTO_SLOT	1
#define GUAC_TELEPHOTO_PHY	0
#define GUAC_EEPROM_MASTER	1

struct camss_camx_sensor_file {
	struct v4l2_fh fh;
	u64 generation;
	s32 session;
	s32 device;
};

struct camss_camx_sensor {
	struct camss_camx *camx;
	struct v4l2_subdev *sd;
	struct video_device *video;
	struct camss_camx_sensor_file *lease;
	u64 probed_generation;
};

static struct i2c_adapter *camx_eeprom_adapter(struct i2c_client *sensor)
{
	struct device_node *cci = dev_of_node(sensor->adapter->dev.parent);

	if (!of_device_is_compatible(cci, "qcom,sm8150-cci"))
		return NULL;

	for_each_available_child_of_node_scoped(cci, node) {
		u32 index;

		if (!of_property_read_u32(node, "reg", &index) && index == GUAC_EEPROM_MASTER)
			return of_get_i2c_adapter_by_node(node);
	}

	return NULL;
}

static int camx_read_vendor(struct i2c_client *sensor, u32 expected)
{
	struct i2c_adapter *adapter = camx_eeprom_adapter(sensor);
	struct i2c_client *eeprom;
	u8 address[2], vendor[2];
	struct i2c_msg msgs[] = {
		{ .addr = CAMX_TELEPHOTO_EEPROM_ADDR, .len = sizeof(address), .buf = address },
		{ .addr = CAMX_TELEPHOTO_EEPROM_ADDR, .flags = I2C_M_RD,
		  .len = sizeof(vendor), .buf = vendor },
	};
	int ret;

	if (!adapter)
		return -ENODEV;

	eeprom = i2c_new_dummy_device(adapter, CAMX_TELEPHOTO_EEPROM_ADDR);
	if (IS_ERR(eeprom)) {
		ret = PTR_ERR(eeprom);
		goto put_adapter;
	}

	put_unaligned_be16(CAMX_TELEPHOTO_VENDOR_REG, address);
	ret = i2c_transfer(adapter, msgs, ARRAY_SIZE(msgs));
	if (ret == ARRAY_SIZE(msgs))
		ret = get_unaligned_le16(vendor) == expected ? 0 : -ENODEV;
	else if (ret >= 0)
		ret = -EIO;
	i2c_unregister_device(eeprom);

put_adapter:
	i2c_put_adapter(adapter);

	return ret;
}

static int camx_probe_sensor(struct camss_camx_sensor *sensor,
			     struct camss_camx_file *owner,
			     const struct cam_control *ctl)
{
	struct i2c_client *client = to_i2c_client(sensor->sd->dev);
	struct camx_probe_info probe;
	u32 handle = ctl->handle;
	int ret;

	if (ctl->handle_type != CAM_HANDLE_MEM_HANDLE || ctl->size != sizeof(u64) ||
	    (ctl->handle != handle && ctl->handle != (u64)(s64)(s32)handle))
		return -EINVAL;

	ret = camss_camx_parse_probe(owner->mem, handle, client->addr,
				     GUAC_TELEPHOTO_SLOT, &probe);
	if (ret)
		return ret;

	ret = s5k3m5_camx_acquire(sensor->sd);
	if (ret)
		return ret;

	ret = s5k3m5_camx_identify(sensor->sd, probe.chip_reg, probe.chip_id);
	if (!ret)
		ret = camx_read_vendor(client, probe.vendor_id);
	s5k3m5_camx_release(sensor->sd);
	if (!ret)
		sensor->probed_generation = owner->generation;

	return ret;
}

static int camx_sensor_query(struct camss_camx_sensor *sensor, void __user *arg,
			     u32 size)
{
	struct v4l2_ctrl *rotation = v4l2_ctrl_find(sensor->sd->ctrl_handler,
						    V4L2_CID_CAMERA_SENSOR_ROTATION);
	struct cam_sensor_query_cap caps = {
		.slot_info = GUAC_TELEPHOTO_SLOT,
		.pos_yaw = 180,
		.actuator_slot_id = U32_MAX,
		.eeprom_slot_id = U32_MAX,
		.ois_slot_id = U32_MAX,
		.flash_slot_id = U32_MAX,
		.csiphy_slot_id = GUAC_TELEPHOTO_PHY,
		.ir_led_slot_id = U32_MAX,
	};

	if (size != sizeof(caps))
		return -EINVAL;
	if (!rotation)
		return -ENODEV;

	caps.pos_roll = v4l2_ctrl_g_ctrl(rotation);

	return copy_to_user(arg, &caps, sizeof(caps)) ? -EFAULT : 0;
}

static int camx_sensor_acquire(struct camss_camx_sensor *sensor,
			       struct camss_camx_sensor_file *ctx,
			       struct camss_camx_file *owner, void __user *arg, u32 size)
{
	struct cam_sensor_acquire_dev acquire;
	s32 handle;
	int ret;

	if (size != sizeof(acquire))
		return -EINVAL;
	if (copy_from_user(&acquire, arg, sizeof(acquire)))
		return -EFAULT;
	if (acquire.handle_type != CAM_HANDLE_USER_POINTER || acquire.reserved ||
	    acquire.info_handle)
		return -EINVAL;
	if (!camss_camx_handle_is_live(owner, acquire.session_handle, CAMX_SESSION_HANDLE))
		return -ENOENT;
	if (sensor->probed_generation != owner->generation)
		return -ENODEV;
	if (sensor->lease)
		return -EBUSY;

	handle = camss_camx_handle_alloc(owner, CAMX_DEVICE_HANDLE);
	if (handle < 0)
		return handle;
	ret = s5k3m5_camx_acquire(sensor->sd);
	if (ret)
		goto drop;

	acquire.device_handle = handle;
	if (copy_to_user(arg, &acquire, sizeof(acquire))) {
		s5k3m5_camx_release(sensor->sd);
		ret = -EFAULT;
		goto drop;
	}
	ctx->session = acquire.session_handle;
	ctx->device = handle;
	sensor->lease = ctx;

	return 0;

drop:
	camss_camx_handle_drop(owner, handle);

	return ret;
}

void camss_camx_sensor_release(struct camss_camx *camx)
{
	struct camss_camx_sensor *sensor = camx->sensor;

	lockdep_assert_held(&camx->lock);
	if (!sensor || !sensor->lease)
		return;

	s5k3m5_camx_release(sensor->sd);
	camss_camx_handle_drop(camx->owner, sensor->lease->device);
	sensor->lease = NULL;
}

bool camss_camx_sensor_session_busy(struct camss_camx *camx, s32 session_handle)
{
	struct camss_camx_sensor *sensor = camx->sensor;

	lockdep_assert_held(&camx->lock);
	return sensor && sensor->lease && sensor->lease->session == session_handle;
}

static int camx_sensor_release(struct camss_camx_sensor *sensor,
			       struct camss_camx_sensor_file *ctx,
			       void __user *arg, u32 size)
{
	struct cam_release_dev_cmd release;

	if (size != sizeof(release))
		return -EINVAL;
	if (copy_from_user(&release, arg, sizeof(release)))
		return -EFAULT;
	if (sensor->lease != ctx || release.dev_handle != ctx->device ||
	    release.session_handle != ctx->session)
		return -ENOENT;

	camss_camx_sensor_release(sensor->camx);

	return 0;
}

static int camx_sensor_open(struct file *file)
{
	struct video_device *video = video_devdata(file);
	struct camss_camx_sensor *sensor = video_get_drvdata(video);
	struct camss_camx *camx = sensor->camx;
	struct camss_camx_sensor_file *ctx;

	guard(mutex)(&camx->lock);
	if (camx->sensor != sensor || !camx->online)
		return -ENODEV;
	if (!camx->owner || camx->owner->tgid != task_tgid(current))
		return -EACCES;

	ctx = kzalloc_obj(*ctx, GFP_KERNEL_ACCOUNT);
	if (!ctx)
		return -ENOMEM;
	ctx->generation = camx->owner->generation;
	v4l2_fh_init(&ctx->fh, video);
	v4l2_fh_add(&ctx->fh, file);

	return 0;
}

static int camx_sensor_close(struct file *file)
{
	struct camss_camx_sensor *sensor = video_drvdata(file);
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camss_camx_sensor_file *ctx = container_of(fh, typeof(*ctx), fh);

	scoped_guard(mutex, &sensor->camx->lock) {
		if (sensor->lease == ctx)
			camss_camx_sensor_release(sensor->camx);
	}
	v4l2_fh_del(fh, file);
	v4l2_fh_exit(fh);
	kfree(ctx);

	return 0;
}

static long camx_sensor_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct camss_camx_sensor *sensor = video_drvdata(file);
	struct camss_camx *camx = sensor->camx;
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camss_camx_sensor_file *ctx = container_of(fh, typeof(*ctx), fh);
	struct camss_camx_file *owner;
	struct cam_control ctl;
	void __user *data;

	if (cmd != VIDIOC_CAM_CONTROL)
		return -ENOTTY;
	if (copy_from_user(&ctl, (void __user *)arg, sizeof(ctl)))
		return -EFAULT;
	if (!ctl.handle || ctl.reserved)
		return -EINVAL;

	guard(mutex)(&camx->lock);
	if (camx->sensor != sensor || !camx->online)
		return -ENODEV;
	owner = camx->owner;
	if (!owner || owner->generation != ctx->generation || owner->tgid != task_tgid(current))
		return -EACCES;
	if (ctl.op_code == CAM_SENSOR_PROBE_CMD)
		return camx_probe_sensor(sensor, owner, &ctl);
	if (ctl.handle_type != CAM_HANDLE_USER_POINTER)
		return -EINVAL;

	data = u64_to_user_ptr(ctl.handle);
	switch (ctl.op_code) {
	case CAM_QUERY_CAP:
		return camx_sensor_query(sensor, data, ctl.size);
	case CAM_ACQUIRE_DEV:
		return camx_sensor_acquire(sensor, ctx, owner, data, ctl.size);
	case CAM_RELEASE_DEV:
		return camx_sensor_release(sensor, ctx, data, ctl.size);
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
static long camx_sensor_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return camx_sensor_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct v4l2_file_operations camx_sensor_fops = {
	.owner = THIS_MODULE,
	.open = camx_sensor_open,
	.release = camx_sensor_close,
	.unlocked_ioctl = camx_sensor_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camx_sensor_compat_ioctl,
#endif
};

static void camx_sensor_free(struct video_device *video)
{
	kfree(video_get_drvdata(video));
	video_device_release(video);
}

static int camx_sensor_register(struct camss_camx *camx, struct v4l2_subdev *sd)
{
	struct camss_camx_sensor *sensor;
	struct video_device *video;
	struct media_link *link;
	int ret;

	guard(mutex)(&camx->lock);
	if (camx->sensor)
		return -EBUSY;

	sensor = kzalloc_obj(*sensor);
	if (!sensor)
		return -ENOMEM;
	video = video_device_alloc();
	if (!video) {
		kfree(sensor);
		return -ENOMEM;
	}
	sensor->camx = camx;
	sensor->sd = sd;
	sensor->video = video;
	strscpy(video->name, sd->name);
	video->dev_parent = sd->dev;
	video->v4l2_dev = &camx->v4l2;
	video->fops = &camx_sensor_fops;
	video->release = camx_sensor_free;
	video_set_drvdata(video, sensor);
	ret = video_register_device(video, VFL_TYPE_SUBDEV, -1);
	if (ret) {
		camx_sensor_free(video);
		return ret;
	}

	if (!video->intf_devnode) {
		ret = -ENOMEM;
		goto unregister_video;
	}
	video->entity.name = video_device_node_name(video);
	video->entity.function = CAMX_SENSOR_ENTITY;
	video->entity.info.dev.major = VIDEO_MAJOR;
	video->entity.info.dev.minor = video->minor;
	ret = media_device_register_entity(&camx->media, &video->entity);
	if (ret)
		goto unregister_video;

	link = media_create_intf_link(&video->entity, &video->intf_devnode->intf,
				      MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (!link) {
		ret = -ENOMEM;
		goto unregister_entity;
	}
	camx->sensor = sensor;

	return 0;

unregister_entity:
	media_device_unregister_entity(&video->entity);
unregister_video:
	video_unregister_device(video);

	return ret;
}

void camss_camx_bind_sensor(struct camss *camss, struct v4l2_subdev *sd, u8 phy)
{
	int ret;

	if (!camss->camx || phy != GUAC_TELEPHOTO_PHY || !sd->dev ||
	    !of_device_is_compatible(dev_of_node(sd->dev), "oneplus,guacamole-s5k3m5"))
		return;

	ret = camx_sensor_register(camss->camx, sd);
	if (ret)
		dev_warn(sd->dev, "CamX sensor unavailable: %pe\n", ERR_PTR(ret));
}

void camss_camx_unbind_sensor(struct camss *camss, struct v4l2_subdev *sd)
{
	struct camss_camx *camx = camss->camx;
	struct camss_camx_sensor *sensor;

	if (!camx)
		return;

	scoped_guard(mutex, &camx->lock) {
		sensor = camx->sensor;
		if (!sensor || (sd && sensor->sd != sd))
			return;

		camss_camx_sensor_release(camx);
		camx->sensor = NULL;
	}
	media_device_unregister_entity(&sensor->video->entity);
	video_unregister_device(sensor->video);
}
