// SPDX-License-Identifier: GPL-2.0-only
/* CamX access to the OnePlus 7 Pro main optical stabilizer. */

#include <linux/compat.h>
#include <linux/i2c.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/property.h>
#include <linux/sched/signal.h>
#include <linux/uaccess.h>

#include <media/i2c/lc898124ep3.h>

#include <uapi/linux/qcom-cam-sensor.h>

#include "camss.h"
#include "camss-camx-priv.h"

#define CAMX_OIS_ENTITY		(MEDIA_ENT_F_OLD_BASE + 13)
#define CAMX_MAIN_OIS_SLOT	2
#define CAMX_TELEPHOTO_OIS_SLOT	3
#define CAMX_OIS_INIT		0x06000000
#define CAMX_OIS_CONTROL	0x06000001
#define CAMX_CMD_BUF_GENERIC	9
#define CAMX_OIS_BUS_INFO	4
#define CAMX_OIS_FAST_PLUS	3
#define CAMX_OIS_WRITE(count)	(0x05010000 | (count))
#define CAMX_OIS_I2C_WIDTHS	0x0204
#define CAMX_OIS_WAIT_MS(ms)	(0x09030000 | (ms))

enum camx_ois_state {
	CAMX_OIS_ACQUIRED,
	CAMX_OIS_CONFIGURED,
	CAMX_OIS_STARTED,
};

struct camx_ois_file {
	struct v4l2_fh fh;
	u64 generation;
	s32 session;
	s32 device;
};

struct camss_camx_ois {
	struct camss_camx *camx;
	struct v4l2_subdev *sd;
	struct video_device *video;
	struct camx_ois_file *lease;
	enum camx_ois_state state;
	enum camx_sensor_slot sensor_slot;
	u32 slot;
};

struct camx_ois_bus_info {
	u16 slave_addr;
	u8 frequency;
	u8 type;
	u8 firmware;
	u8 calibration;
	char name[32];
	/* The HAL commits 13 words of the packed 54-byte bus command. */
	u8 opcode[14];
};

static const u32 camx_ois_power[] = {
	0x02000003, 3, 0, 0, 4, 0, 0, 2, 0, 0, CAMX_OIS_WAIT_MS(10),
	0x03000003, 2, 0, 0, 4, 0, 0, 3, 0, 0,
};

static const u32 camx_ois_poll[] = {
	0x09010204, 1, LC898124EP3_STATUS, 0, 0xffff,
};

static int camx_ois_read_cmd(struct cam_crm_memory *mem, const struct camx_cmd_buf *cmd,
			     u32 type, size_t length, void *data)
{
	if (cmd->type != type || cmd->length != length || cmd->length > cmd->size ||
	    !IS_ALIGNED(cmd->offset, sizeof(u32)))
		return -EINVAL;

	return camss_camx_read(mem, cmd->handle, cmd->offset, cmd->size, length, data);
}

static int camx_ois_validate_init(struct camss_camx_ois *ois,
				 struct cam_crm_memory *mem, const struct camx_cmd_buf *cmd,
				 bool ofilm)
{
	struct i2c_client *client = to_i2c_client(ois->sd->dev);
	struct camx_ois_bus_info info;
	u32 power[ARRAY_SIZE(camx_ois_power)];
	int ret;

	ret = camx_ois_read_cmd(mem, &cmd[0], CAMX_CMD_BUF_GENERIC, sizeof(info), &info);
	if (ret)
		return ret;
	if (info.slave_addr != client->addr << 1 || info.frequency != CAMX_OIS_FAST_PLUS ||
	    info.type != CAMX_OIS_BUS_INFO || info.firmware != 1 || info.calibration ||
	    memchr_inv(info.opcode, 0, sizeof(info.opcode)) ||
	    strncmp(info.name, lc898124ep3_module_name(ois->sd, ofilm), sizeof(info.name)))
		return -EINVAL;

	ret = camx_ois_read_cmd(mem, &cmd[1], CAMX_CMD_BUF_GENERIC, sizeof(power), power);
	if (ret)
		return ret;
	return memcmp(power, camx_ois_power, sizeof(power)) ? -EINVAL : 0;
}

static int camx_ois_apply(struct camss_camx_ois *ois, struct cam_crm_memory *mem,
			  const struct camx_cmd_buf *cmd, bool init, bool ofilm)
{
	u32 settings[5 + ARRAY_SIZE(camx_ois_poll)];
	unsigned int words, next = 4;
	u32 reg, value;
	int ret;

	if (!IS_ALIGNED(cmd->length, sizeof(u32)) || cmd->length > sizeof(settings) ||
	    cmd->length < 4 * sizeof(u32))
		return -EINVAL;
	ret = camx_ois_read_cmd(mem, cmd, CAMX_CMD_BUF_I2C, cmd->length, settings);
	if (ret)
		return ret;

	words = cmd->length / sizeof(u32);
	reg = settings[2];
	value = settings[3];
	if (settings[1] != CAMX_OIS_I2C_WIDTHS)
		return -EINVAL;
	if (!init && words == 6 && settings[0] == CAMX_OIS_WRITE(2) &&
	    reg == LC898124EP3_SHIFT_X && settings[4] == LC898124EP3_SHIFT_Y)
		return lc898124ep3_set_shift(ois->sd, (s32)value, (s32)settings[5]);

	if (reg == LC898124EP3_CENTER && value == LC898124EP3_CENTER_ON) {
		if (words <= next ||
		    settings[next++] != CAMX_OIS_WAIT_MS(LC898124EP3_CENTER_DELAY_MS))
			return -EINVAL;
	}
	if (settings[0] != CAMX_OIS_WRITE(1) || words != next + ARRAY_SIZE(camx_ois_poll) ||
	    memcmp(settings + next, camx_ois_poll, sizeof(camx_ois_poll)))
		return -EINVAL;

	if (init) {
		if (reg != LC898124EP3_INIT || value)
			return -EINVAL;
		return lc898124ep3_resume(ois->sd, ofilm);
	}

	return lc898124ep3_set_mode(ois->sd, reg, value);
}

static int camx_ois_config(struct camss_camx_ois *ois, struct camx_ois_file *ctx,
			   struct cam_crm_memory *mem, void __user *arg, u32 size)
{
	struct cam_config_dev_cmd config;
	struct camx_cmd_buf cmd[3];
	struct camx_packet pkt;
	size_t cmd_offset, offset, cmd_size;
	bool init, ofilm = false;
	int ret;

	if (size != sizeof(config))
		return -EINVAL;
	if (copy_from_user(&config, arg, sizeof(config)))
		return -EFAULT;
	if (ois->lease != ctx || config.session_handle != ctx->session ||
	    config.dev_handle != ctx->device)
		return -ENOENT;
	if (upper_32_bits(config.packet_handle) || config.offset > SIZE_MAX ||
	    !IS_ALIGNED(config.offset, sizeof(u32)))
		return -EINVAL;

	ret = camss_camx_read(mem, config.packet_handle, config.offset,
			     sizeof(pkt), sizeof(pkt), &pkt);
	if (ret)
		return ret;

	init = pkt.op_code == CAMX_OIS_INIT;
	if ((!init && pkt.op_code != CAMX_OIS_CONTROL) ||
	    init != (ois->state == CAMX_OIS_ACQUIRED) ||
	    pkt.num_cmd_buf != (init ? ARRAY_SIZE(cmd) : 1) ||
	    pkt.request_id || pkt.num_io_configs || pkt.num_patches ||
	    !IS_ALIGNED(pkt.cmd_buf_offset, sizeof(u32)))
		return -EINVAL;

	cmd_size = pkt.num_cmd_buf * sizeof(*cmd);
	if (check_add_overflow(sizeof(pkt), pkt.cmd_buf_offset, &cmd_offset) ||
	    cmd_offset > pkt.size || cmd_size > pkt.size - cmd_offset ||
	    check_add_overflow((size_t)config.offset, cmd_offset, &offset))
		return -EINVAL;
	ret = camss_camx_read(mem, config.packet_handle, offset,
			     pkt.size - cmd_offset, cmd_size, cmd);
	if (ret)
		return ret;
	if (!init)
		return camx_ois_apply(ois, mem, cmd, false, false);

	if (ois->sensor_slot == CAMX_TELEPHOTO_SLOT) {
		ret = camss_camx_sensor_is_ofilm(ois->camx, ois->sensor_slot, &ofilm);
		if (ret)
			return ret;
	}
	ret = camx_ois_validate_init(ois, mem, cmd, ofilm);
	if (ret)
		return ret;
	ret = camx_ois_apply(ois, mem, &cmd[2], true, ofilm);
	if (!ret)
		ois->state = CAMX_OIS_CONFIGURED;

	return ret;
}

static int camx_ois_acquire(struct camss_camx_ois *ois, struct camx_ois_file *ctx,
			    struct camss_camx_file *owner, void __user *arg, u32 size)
{
	struct cam_sensor_acquire_dev acquire;
	s32 handle;

	if (size != sizeof(acquire))
		return -EINVAL;
	if (copy_from_user(&acquire, arg, sizeof(acquire)))
		return -EFAULT;
	if (acquire.handle_type != CAM_HANDLE_USER_POINTER || acquire.reserved ||
	    acquire.info_handle)
		return -EINVAL;
	if (!camss_camx_handle_is_live(owner, acquire.session_handle, CAMX_SESSION_HANDLE))
		return -ENOENT;
	if (!ois->camx->sensors[ois->sensor_slot])
		return -ENODEV;
	if (ois->lease)
		return -EBUSY;

	handle = camss_camx_handle_alloc(owner, CAMX_DEVICE_HANDLE, acquire.session_handle);
	if (handle < 0)
		return handle;
	acquire.device_handle = handle;
	if (copy_to_user(arg, &acquire, sizeof(acquire))) {
		camss_camx_handle_drop(owner, handle);
		return -EFAULT;
	}

	ctx->session = acquire.session_handle;
	ctx->device = handle;
	ois->lease = ctx;
	ois->state = CAMX_OIS_ACQUIRED;
	return 0;
}

static int camx_ois_drop_lease(struct camss_camx_ois *ois)
{
	int ret = 0;

	if (!ois->lease)
		return 0;
	if (ois->state != CAMX_OIS_ACQUIRED)
		ret = lc898124ep3_suspend(ois->sd);
	camss_camx_handle_drop(ois->camx->owner, ois->lease->device);
	ois->lease = NULL;
	if (ret)
		dev_warn(ois->sd->dev, "failed to stop OIS: %pe\n", ERR_PTR(ret));
	return ret;
}

static int camx_ois_change_state(struct camss_camx_ois *ois, struct camx_ois_file *ctx,
				const struct cam_control *ctl, void __user *arg)
{
	struct cam_release_dev_cmd cmd;

	if (ctl->size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	if (ois->lease != ctx || cmd.session_handle != ctx->session ||
	    cmd.dev_handle != ctx->device)
		return -ENOENT;

	switch (ctl->op_code) {
	case CAM_START_DEV:
		if (ois->state != CAMX_OIS_CONFIGURED)
			return -EINVAL;
		ois->state = CAMX_OIS_STARTED;
		return 0;
	case CAM_STOP_DEV:
		if (ois->state != CAMX_OIS_STARTED)
			return -EINVAL;
		ois->state = CAMX_OIS_CONFIGURED;
		return 0;
	case CAM_RELEASE_DEV:
		if (ois->state == CAMX_OIS_STARTED)
			return -EINVAL;
		return camx_ois_drop_lease(ois);
	default:
		return -ENOTTY;
	}
}

u32 camss_camx_ois_slot(struct camss_camx *camx, enum camx_sensor_slot slot)
{
	lockdep_assert_held(&camx->lock);
	return camx->ois[slot] ? camx->ois[slot]->slot : U32_MAX;
}

void camss_camx_ois_release_slot(struct camss_camx *camx, enum camx_sensor_slot slot)
{
	lockdep_assert_held(&camx->lock);
	if (camx->ois[slot])
		camx_ois_drop_lease(camx->ois[slot]);
}

void camss_camx_ois_release(struct camss_camx *camx)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(camx->ois); i++)
		camss_camx_ois_release_slot(camx, i);
}

static int camx_ois_open(struct file *file)
{
	struct video_device *video = video_devdata(file);
	struct camss_camx_ois *ois = video_get_drvdata(video);
	struct camss_camx *camx = ois->camx;
	struct camx_ois_file *ctx;

	guard(mutex)(&camx->lock);
	if (!camx->online || camx->ois[ois->sensor_slot] != ois)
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

static int camx_ois_close(struct file *file)
{
	struct camss_camx_ois *ois = video_drvdata(file);
	struct camss_camx *camx = ois->camx;
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camx_ois_file *ctx = container_of(fh, typeof(*ctx), fh);
	int ret = 0;

	scoped_guard(mutex, &camx->lock)
		if (ois->lease == ctx)
			ret = camx_ois_drop_lease(ois);
	v4l2_fh_del(fh, file);
	v4l2_fh_exit(fh);
	kfree(ctx);

	return ret;
}

static long camx_ois_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct camss_camx_ois *ois = video_drvdata(file);
	const struct cam_ois_query_cap caps = { .slot_info = ois->slot };
	struct camss_camx *camx = ois->camx;
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camx_ois_file *ctx = container_of(fh, typeof(*ctx), fh);
	struct camss_camx_file *owner;
	struct cam_control ctl;
	void __user *data;

	if (cmd != VIDIOC_CAM_CONTROL)
		return -ENOTTY;
	if (copy_from_user(&ctl, (void __user *)arg, sizeof(ctl)))
		return -EFAULT;
	if (!ctl.handle || ctl.reserved || ctl.handle_type != CAM_HANDLE_USER_POINTER)
		return -EINVAL;
	data = u64_to_user_ptr(ctl.handle);

	guard(mutex)(&camx->lock);
	if (!camx->online || camx->ois[ois->sensor_slot] != ois)
		return -ENODEV;
	owner = camx->owner;
	if (!owner || owner->generation != ctx->generation || owner->tgid != task_tgid(current))
		return -EACCES;

	switch (ctl.op_code) {
	case CAM_QUERY_CAP:
		if (ctl.size != sizeof(caps))
			return -EINVAL;
		return copy_to_user(data, &caps, sizeof(caps)) ? -EFAULT : 0;
	case CAM_ACQUIRE_DEV:
		return camx_ois_acquire(ois, ctx, owner, data, ctl.size);
	case CAM_CONFIG_DEV:
		return camx_ois_config(ois, ctx, owner->mem, data, ctl.size);
	case CAM_START_DEV:
	case CAM_STOP_DEV:
	case CAM_RELEASE_DEV:
		return camx_ois_change_state(ois, ctx, &ctl, data);
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
static long camx_ois_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return camx_ois_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct v4l2_file_operations camx_ois_fops = {
	.owner = THIS_MODULE,
	.open = camx_ois_open,
	.release = camx_ois_close,
	.unlocked_ioctl = camx_ois_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camx_ois_compat_ioctl,
#endif
};

static void camx_ois_free(struct video_device *video)
{
	kfree(video_get_drvdata(video));
	video_device_release(video);
}

static enum camx_sensor_slot camx_ois_sensor_slot(struct v4l2_subdev *sd)
{
	struct device_node *node = dev_of_node(sd->dev);

	if (of_device_is_compatible(node, LC898124EP3_COMPATIBLE) ||
	    of_device_is_compatible(node, LC898124EP3_STANDALONE_COMPATIBLE))
		return CAMX_MAIN_SLOT;
	if (of_device_is_compatible(node, LC898124EP3_TELEPHOTO_COMPATIBLE))
		return CAMX_TELEPHOTO_SLOT;
	return CAMX_SENSOR_SLOTS;
}

static int camx_ois_bound(struct v4l2_async_notifier *notifier, struct v4l2_subdev *sd,
			 struct v4l2_async_connection *asc)
{
	struct camss_camx *camx = container_of(notifier, typeof(*camx), ois_notifier);
	enum camx_sensor_slot slot = camx_ois_sensor_slot(sd);
	struct camss_camx_ois *ois;
	struct video_device *video;
	int ret;

	if (slot == CAMX_SENSOR_SLOTS)
		return -ENODEV;

	guard(mutex)(&camx->lock);
	if (camx->ois[slot])
		return -EBUSY;
	ois = kzalloc_obj(*ois);
	if (!ois)
		return -ENOMEM;
	video = video_device_alloc();
	if (!video) {
		kfree(ois);
		return -ENOMEM;
	}
	ois->camx = camx;
	ois->sd = sd;
	ois->video = video;
	ois->sensor_slot = slot;
	ois->slot = slot == CAMX_MAIN_SLOT ? CAMX_MAIN_OIS_SLOT : CAMX_TELEPHOTO_OIS_SLOT;
	strscpy(video->name, "cam-ois");
	video->dev_parent = sd->dev;
	video->fops = &camx_ois_fops;
	video->release = camx_ois_free;
	video_set_drvdata(video, ois);

	ret = camss_camx_register_devnode(camx, video, CAMX_OIS_ENTITY);
	if (!ret)
		camx->ois[slot] = ois;
	return ret;
}

static void camx_ois_unbind(struct v4l2_async_notifier *notifier, struct v4l2_subdev *sd,
				struct v4l2_async_connection *asc)
{
	struct camss_camx *camx = container_of(notifier, typeof(*camx), ois_notifier);
	enum camx_sensor_slot slot = camx_ois_sensor_slot(sd);
	struct camss_camx_ois *ois;

	scoped_guard(mutex, &camx->lock) {
		ois = camx->ois[slot];
		camss_camx_ois_release_slot(camx, slot);
		camx->ois[slot] = NULL;
	}
	media_device_unregister_entity(&ois->video->entity);
	video_unregister_device(ois->video);
}

static const struct v4l2_async_notifier_operations camx_ois_async_ops = {
	.bound = camx_ois_bound,
	.unbind = camx_ois_unbind,
};

void camss_camx_ois_register(struct camss *camss)
{
	struct camss_camx *camx = camss->camx;
	struct fwnode_handle *ep;
	int ret;

	v4l2_async_nf_init(&camx->ois_notifier, &camss->v4l2_dev);
	camx->ois_notifier.ops = &camx_ois_async_ops;

	fwnode_graph_for_each_endpoint(dev_fwnode(camss->dev), ep) {
		struct fwnode_handle *sensor __free(fwnode_handle) =
			fwnode_graph_get_remote_port_parent(ep);
		struct v4l2_async_connection *asc;
		struct fwnode_reference_args ois;

		if (!fwnode_device_is_available(sensor) ||
		    fwnode_property_get_reference_args(sensor, "ois-controller", NULL, 0, 0, &ois))
			continue;

		asc = v4l2_async_nf_add_fwnode(&camx->ois_notifier, ois.fwnode,
					      struct v4l2_async_connection);
		fwnode_handle_put(ois.fwnode);
		if (IS_ERR(asc)) {
			ret = PTR_ERR(asc);
			fwnode_handle_put(ep);
			goto fail;
		}
	}
	ret = v4l2_async_nf_register(&camx->ois_notifier);
	if (!ret)
		return;
fail:
	v4l2_async_nf_cleanup(&camx->ois_notifier);
	dev_warn(camss->dev, "CamX OIS unavailable: %pe\n", ERR_PTR(ret));
}

void camss_camx_ois_unregister(struct camss_camx *camx)
{
	v4l2_async_nf_unregister(&camx->ois_notifier);
	v4l2_async_nf_cleanup(&camx->ois_notifier);
}
