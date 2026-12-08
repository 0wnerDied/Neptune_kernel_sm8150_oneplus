// SPDX-License-Identifier: GPL-2.0-only

#include <linux/compat.h>
#include <linux/math64.h>
#include <linux/overflow.h>
#include <linux/sched/signal.h>
#include <linux/uaccess.h>
#include <media/v4l2-mc.h>
#include <uapi/linux/qcom-cam-sensor.h>

#include "camss.h"
#include "camss-camx-priv.h"

#define CAM_CSIPHY_DEVICE_TYPE	(MEDIA_ENT_F_OLD_BASE + 8)
#define CAM_CSIPHY_VERSION_1_1	0x11
#define CAM_CSIPHY_SETTLE_SCALE	200000000
#define CAM_CSIPHY_DPHY_CLK	BIT(1)
#define CAMX_CMD_BUF_GENERIC	9

static_assert(sizeof(struct cam_csiphy_query_cap) == 16);
static_assert(sizeof(struct cam_csiphy_acquire_dev_info) == 8);
static_assert(sizeof(struct cam_csiphy_info) == 24);

static int camx_csiphy_query(const struct camss_camx_csiphy *csiphy,
			    void __user *arg, u32 size)
{
	const struct cam_csiphy_query_cap caps = {
		.slot_info = csiphy->phy->id,
		.version = CAM_CSIPHY_VERSION_1_1,
	};

	if (size != sizeof(caps))
		return -EINVAL;
	return copy_to_user(arg, &caps, sizeof(caps)) ? -EFAULT : 0;
}

static int camx_csiphy_acquire(struct camss_camx_csiphy *csiphy, struct file *file,
			      void __user *arg, u32 size)
{
	struct camss_camx_file *owner = csiphy->camx->owner;
	struct cam_csiphy_acquire_dev_info params;
	struct cam_sensor_acquire_dev cmd;
	s32 handle;

	if (size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	if (cmd.handle_type != CAM_HANDLE_USER_POINTER || cmd.reserved || !cmd.info_handle)
		return -EINVAL;
	if (!camss_camx_handle_is_live(owner, cmd.session_handle, CAMX_SESSION_HANDLE))
		return -ENOENT;
	if (csiphy->lease)
		return -EBUSY;
	if (copy_from_user(&params, u64_to_user_ptr(cmd.info_handle), sizeof(params)))
		return -EFAULT;
	if (params.reserved)
		return -EINVAL;
	if (params.combo_mode)
		return -EOPNOTSUPP;

	handle = camss_camx_handle_alloc(owner, CAMX_DEVICE_HANDLE);
	if (handle < 0)
		return handle;
	cmd.device_handle = handle;
	if (copy_to_user(arg, &cmd, sizeof(cmd))) {
		camss_camx_handle_drop(owner, handle);
		return -EFAULT;
	}
	csiphy->lease = file;
	csiphy->session = cmd.session_handle;
	csiphy->device = handle;
	csiphy->settle_count = -1;

	return 0;
}

static int camx_csiphy_read_packet(struct cam_crm_memory *mem,
				  const struct cam_config_dev_cmd *config,
				  struct cam_csiphy_info *info)
{
	struct camx_packet packet;
	struct camx_cmd_buf cmd;
	size_t offset;
	int ret;

	if (config->packet_handle > U32_MAX || !IS_ALIGNED(config->offset, sizeof(u64)) ||
	    check_add_overflow(config->offset, sizeof(packet), &offset))
		return -EINVAL;
	ret = camss_camx_read(mem, config->packet_handle, config->offset,
			      sizeof(packet), sizeof(packet), &packet);
	if (ret)
		return ret;
	if (packet.op_code || packet.request_id || packet.num_cmd_buf != 1 ||
	    packet.num_io_configs || packet.num_patches ||
	    !IS_ALIGNED(packet.cmd_buf_offset, sizeof(u32)) ||
	    packet.size < sizeof(packet) + sizeof(cmd) ||
	    packet.cmd_buf_offset > packet.size - sizeof(packet) - sizeof(cmd) ||
	    check_add_overflow(offset, packet.cmd_buf_offset, &offset))
		return -EINVAL;

	ret = camss_camx_read(mem, config->packet_handle, offset,
			      packet.size - sizeof(packet) - packet.cmd_buf_offset,
			      sizeof(cmd), &cmd);
	if (ret)
		return ret;
	if (cmd.type != CAMX_CMD_BUF_GENERIC || cmd.length != sizeof(*info) ||
	    cmd.length > cmd.size || !IS_ALIGNED(cmd.offset, sizeof(u32)))
		return -EINVAL;

	return camss_camx_read(mem, cmd.handle, cmd.offset, cmd.size, sizeof(*info), info);
}

static int camx_csiphy_validate_lanes(struct csiphy_device *phy,
				     const struct cam_csiphy_info *info)
{
	const struct csiphy_lanes_cfg *lanes;
	u16 mask, assign = 0;
	bool cphy;
	int i;

	guard(mutex)(&phy->camss->media_dev.graph_mutex);
	if (!phy->cfg.csi2 || !media_pad_remote_pad_first(&phy->pads[MSM_CSIPHY_PAD_SINK]))
		return -ENOLINK;
	lanes = &phy->cfg.csi2->lane_cfg;
	cphy = lanes->bus_type == V4L2_MBUS_CSI2_CPHY;
	if (info->csiphy_3phase != cphy || info->lane_cnt != lanes->num_data)
		return -EINVAL;

	mask = cphy ? 0 : CAM_CSIPHY_DPHY_CLK;
	for (i = 0; i < lanes->num_data; i++) {
		u8 lane = lanes->data[i].pos;

		assign |= lane << (i * 4);
		mask |= BIT(cphy || !lane ? lane : lane + 1);
	}

	if (info->lane_assign != assign)
		return -EINVAL;
	/* The HAL includes an extra clock bit above the C-PHY trios. */
	if (info->lane_mask == mask || (cphy && info->lane_mask == (mask | BIT(lanes->num_data))))
		return 0;

	return -EINVAL;
}

static bool camx_csiphy_matches(const struct camss_camx_csiphy *csiphy, s32 session, s32 device)
{
	return csiphy->session == session && csiphy->device == device;
}

static int camx_csiphy_config(struct camss_camx_csiphy *csiphy, void __user *arg, u32 size)
{
	struct cam_config_dev_cmd config;
	struct cam_csiphy_info info;
	u64 count;
	int ret;

	if (size != sizeof(config))
		return -EINVAL;
	if (copy_from_user(&config, arg, sizeof(config)))
		return -EFAULT;
	if (!camx_csiphy_matches(csiphy, config.session_handle, config.dev_handle))
		return -ENOENT;
	if (csiphy->video)
		return -EBUSY;

	ret = camx_csiphy_read_packet(csiphy->camx->owner->mem, &config, &info);
	if (ret)
		return ret;
	if (info.combo_mode || info.secure_mode)
		return -EOPNOTSUPP;
	ret = camx_csiphy_validate_lanes(csiphy->phy, &info);
	if (ret)
		return ret;

	count = div_u64(info.settle_time, CAM_CSIPHY_SETTLE_SCALE);
	if (count > (info.csiphy_3phase ? U16_MAX : U8_MAX))
		return -ERANGE;
	csiphy->settle_count = count;

	return 0;
}

static void camx_csiphy_stop(struct camss_camx_csiphy *csiphy)
{
	if (!csiphy->video)
		return;

	msm_csiphy_stream_off(csiphy->phy);
	v4l2_pipeline_pm_put(&csiphy->video->vdev.entity);
	csiphy->video = NULL;
}

static int camx_csiphy_start(struct camss_camx_csiphy *csiphy)
{
	struct camss_video *video;
	int ret;

	if (csiphy->video)
		return -EBUSY;
	if (csiphy->settle_count < 0)
		return -EPIPE;
	video = camss_camx_ife_phy_ready(csiphy->camx, csiphy->session, csiphy->phy);
	if (!video)
		return -ENOLINK;

	/* Keep the PHY powered through the separate IFE and sensor stops. */
	ret = v4l2_pipeline_pm_get(&video->vdev.entity);
	if (ret)
		return ret;
	ret = msm_csiphy_stream_on(csiphy->phy, csiphy->settle_count);
	if (ret) {
		v4l2_pipeline_pm_put(&video->vdev.entity);
		return ret;
	}
	csiphy->video = video;

	return 0;
}

static int camx_csiphy_set_stream(struct camss_camx_csiphy *csiphy, void __user *arg,
				 u32 size, bool enable)
{
	struct cam_start_stop_dev_cmd cmd;

	if (size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	if (!camx_csiphy_matches(csiphy, cmd.session_handle, cmd.dev_handle))
		return -ENOENT;
	if (enable)
		return camx_csiphy_start(csiphy);
	camx_csiphy_stop(csiphy);

	return 0;
}

static void camx_csiphy_drop_lease(struct camss_camx_csiphy *csiphy)
{
	if (!csiphy->lease)
		return;

	camx_csiphy_stop(csiphy);
	camss_camx_handle_drop(csiphy->camx->owner, csiphy->device);
	csiphy->lease = NULL;
	csiphy->session = 0;
	csiphy->device = 0;
}

static int camx_csiphy_release(struct camss_camx_csiphy *csiphy, void __user *arg, u32 size)
{
	struct cam_release_dev_cmd cmd;

	if (size != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	if (!camx_csiphy_matches(csiphy, cmd.session_handle, cmd.dev_handle))
		return -ENOENT;
	camx_csiphy_drop_lease(csiphy);

	return 0;
}

void camss_camx_csiphy_release_route(struct camss_camx *camx)
{
	unsigned int i;

	lockdep_assert_held(&camx->lock);
	for (i = 0; i < camx->num_csiphys; i++) {
		struct camss_camx_csiphy *csiphy = &camx->csiphys[i];

		if (csiphy->video == camx->ife.video)
			camx_csiphy_stop(csiphy);
	}
}

void camss_camx_csiphy_release_all(struct camss_camx *camx)
{
	unsigned int i;

	lockdep_assert_held(&camx->lock);
	for (i = 0; i < camx->num_csiphys; i++)
		camx_csiphy_drop_lease(&camx->csiphys[i]);
}

bool camss_camx_csiphy_session_busy(struct camss_camx *camx, s32 session)
{
	unsigned int i;

	lockdep_assert_held(&camx->lock);
	for (i = 0; i < camx->num_csiphys; i++) {
		if (camx->csiphys[i].session == session)
			return true;
	}

	return false;
}

static long camx_csiphy_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct camss_camx_csiphy *csiphy = video_drvdata(file);
	struct camss_camx *camx = csiphy->camx;
	struct cam_control control;
	void __user *data;

	if (cmd != VIDIOC_CAM_CONTROL)
		return -ENOTTY;
	if (copy_from_user(&control, (void __user *)arg, sizeof(control)))
		return -EFAULT;
	if (control.handle_type != CAM_HANDLE_USER_POINTER || control.reserved)
		return -EINVAL;

	guard(mutex)(&camx->lock);
	if (!camx->online)
		return -ENODEV;
	data = u64_to_user_ptr(control.handle);
	if (control.op_code == CAM_QUERY_CAP)
		return camx_csiphy_query(csiphy, data, control.size);
	if (!camx->owner || camx->owner->tgid != task_tgid(current))
		return -EACCES;
	if (control.op_code == CAM_ACQUIRE_DEV)
		return camx_csiphy_acquire(csiphy, file, data, control.size);
	if (csiphy->lease != file)
		return -ENOENT;

	switch (control.op_code) {
	case CAM_CONFIG_DEV:
		return camx_csiphy_config(csiphy, data, control.size);
	case CAM_START_DEV:
	case CAM_STOP_DEV:
		return camx_csiphy_set_stream(csiphy, data, control.size,
					     control.op_code == CAM_START_DEV);
	case CAM_RELEASE_DEV:
		return camx_csiphy_release(csiphy, data, control.size);
	default:
		return -ENOTTY;
	}
}

static int camx_csiphy_open(struct file *file)
{
	struct camss_camx_csiphy *csiphy = video_drvdata(file);

	guard(mutex)(&csiphy->camx->lock);
	if (!csiphy->camx->online)
		return -ENODEV;
	return v4l2_fh_open(file);
}

static int camx_csiphy_close(struct file *file)
{
	struct camss_camx_csiphy *csiphy = video_drvdata(file);

	scoped_guard(mutex, &csiphy->camx->lock) {
		if (csiphy->lease == file)
			camx_csiphy_drop_lease(csiphy);
	}
	return v4l2_fh_release(file);
}

#ifdef CONFIG_COMPAT
static long camx_csiphy_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return camx_csiphy_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct v4l2_file_operations camx_csiphy_fops = {
	.owner = THIS_MODULE,
	.open = camx_csiphy_open,
	.release = camx_csiphy_close,
	.unlocked_ioctl = camx_csiphy_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camx_csiphy_compat_ioctl,
#endif
};

void camss_camx_csiphy_unregister(struct camss_camx *camx)
{
	unsigned int i;

	for (i = 0; i < camx->num_csiphys; i++)
		video_unregister_device(camx->csiphys[i].node);
}

int camss_camx_csiphy_register(struct camss *camss, struct camss_camx *camx)
{
	unsigned int i;
	int ret;

	camx->num_csiphys = camss->res->csiphy_num;
	for (i = 0; i < camx->num_csiphys; i++) {
		struct camss_camx_csiphy *csiphy = &camx->csiphys[i];
		struct video_device *node = video_device_alloc();

		if (!node) {
			ret = -ENOMEM;
			goto unregister;
		}
		csiphy->camx = camx;
		csiphy->phy = &camss->csiphy[i];
		strscpy(node->name, "cam-csiphy-driver");
		node->dev_parent = camss->dev;
		node->fops = &camx_csiphy_fops;
		node->release = video_device_release;
		video_set_drvdata(node, csiphy);
		ret = camss_camx_register_devnode(camx, node, CAM_CSIPHY_DEVICE_TYPE);
		if (ret)
			goto unregister;
		csiphy->node = node;
	}

	return 0;

unregister:
	camss_camx_csiphy_unregister(camx);
	return ret;
}
