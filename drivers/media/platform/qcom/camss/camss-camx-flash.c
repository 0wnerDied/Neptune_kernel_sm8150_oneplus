// SPDX-License-Identifier: GPL-2.0-only
/* Guacamole CamX access to the two PM8150L flash outputs. */

#include <linux/compat.h>
#include <linux/iosys-map.h>
#include <linux/led-class-flash.h>
#include <linux/leds-qcom-flash.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/units.h>

#include <uapi/linux/qcom-cam-flash.h>
#include <uapi/linux/qcom-cam-sensor.h>

#include "../cam-req-mgr-mem.h"
#include "camss.h"
#include "camss-camx-priv.h"

#define CAMX_FLASH_ENTITY	(MEDIA_ENT_F_OLD_BASE + 11)
#define CAMX_FLASH_INIT_PACKET	0x07000000
#define CAMX_FLASH_NRT_PACKET	0x07000002
#define CAMX_FLASH_INIT_INFO	10
#define CAMX_FLASH_QUERY_CURR	13
#define CAMX_FLASH_WIDGET	14
#define CAMX_FLASH_INIT_FIRE	16
#define CAMX_FLASH_OFF		1
#define CAMX_FLASH_LOW		2
#define CAMX_FLASH_HIGH		3
#define CAMX_FLASH_PMIC		0
#define CAMX_FLASH_QUERY_BYTES	8
#define CAMX_FLASH_OP_BYTES	16

/* Signed Guacamole rear sensor slots and their aliases on one flash pair. */
static const s8 rear_flash_slots[] = { 7, 8, -1, 9 };

struct camx_flash_file {
	struct v4l2_fh fh;
	s32 session;
	s32 handle;
	bool started;
};

struct camx_flash_node {
	struct video_device video;
	struct camss_camx *camx;
	unsigned int sensor_slot;
};

struct camss_camx_flash {
	struct qcom_flash_pair pair;
	struct cam_flash_query_cap_info caps;
	struct camx_flash_file *leases[ARRAY_SIZE(rear_flash_slots)];
	struct camx_flash_file *active;
	s32 session;
	struct video_device *nodes[ARRAY_SIZE(rear_flash_slots)];
};

static_assert(sizeof(struct cam_flash_query_cap_info) == 40);
static_assert(sizeof(struct cam_sensor_acquire_dev) == 24);
static_assert(sizeof(struct cam_config_dev_cmd) == 24);

u32 camss_camx_flash_sensor_slot(struct camss_camx *camx, unsigned int slot)
{
	lockdep_assert_held(&camx->lock);
	if (!camx->flash || slot >= ARRAY_SIZE(rear_flash_slots) || !camx->flash->nodes[slot])
		return U32_MAX;

	return rear_flash_slots[slot];
}

int camss_camx_flash_prepare(struct camss *camss)
{
	struct device *dev = camss->dev;
	struct camss_camx_flash *flash;
	struct led_classdev *led;
	unsigned int i;
	int ret;

	if (!of_machine_is_compatible("oneplus,guacamole") ||
	    !device_property_present(dev, "leds"))
		return 0;

	flash = devm_kzalloc(dev, sizeof(*flash), GFP_KERNEL);
	if (!flash)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(flash->pair.leds); i++) {
		led = devm_of_led_get(dev, i);
		if (IS_ERR(led))
			return PTR_ERR(led);
		if (!(led->flags & LED_DEV_CAP_FLASH))
			return -EINVAL;
		flash->pair.leds[i] = lcdev_to_flcdev(led);
		flash->caps.max_current_flash[i] = flash->pair.leds[i]->brightness.max / MILLI;
		flash->caps.max_duration_flash[i] = flash->pair.leds[i]->timeout.max / MILLI;
	}

	if (!device_link_add(dev, led->dev->parent, DL_FLAG_AUTOREMOVE_CONSUMER))
		return -EINVAL;
	if (!device_is_bound(led->dev->parent))
		return -EPROBE_DEFER;

	ret = qcom_flash_pair_get_limits(&flash->pair, flash->caps.max_current_torch);
	if (ret)
		return ret;

	camss->flash = flash;
	return 0;
}

static int camx_flash_acquire(struct camss_camx *camx, struct camx_flash_file *ctx,
			      unsigned int slot, void __user *arg, u32 size)
{
	struct camss_camx_flash *flash = camx->flash;
	struct cam_sensor_acquire_dev acquire;
	int ret;
	s32 handle;

	if (size != sizeof(acquire))
		return -EINVAL;
	if (copy_from_user(&acquire, arg, sizeof(acquire)))
		return -EFAULT;
	if (acquire.handle_type != CAM_HANDLE_USER_POINTER || acquire.reserved ||
	    acquire.info_handle)
		return -EINVAL;
	if (!camss_camx_handle_is_live(camx->owner, acquire.session_handle, CAMX_SESSION_HANDLE))
		return -ENOENT;
	if (flash->leases[slot] || (flash->session && flash->session != acquire.session_handle))
		return -EBUSY;

	handle = camss_camx_handle_alloc(camx->owner, CAMX_DEVICE_HANDLE);
	if (handle < 0)
		return handle;
	if (!flash->session) {
		ret = qcom_flash_pair_acquire(&flash->pair);
		if (ret)
			goto drop_handle;
	}

	acquire.device_handle = handle;
	if (copy_to_user(arg, &acquire, sizeof(acquire))) {
		if (!flash->session)
			qcom_flash_pair_release(&flash->pair);
		ret = -EFAULT;
		goto drop_handle;
	}

	ctx->session = acquire.session_handle;
	ctx->handle = handle;
	ctx->started = false;
	flash->session = ctx->session;
	flash->leases[slot] = ctx;
	return 0;

drop_handle:
	camss_camx_handle_drop(camx->owner, handle);
	return ret;
}

static int camx_flash_off(struct camss_camx_flash *flash)
{
	const u32 current_ma[ARRAY_SIZE(flash->pair.leds)] = {};
	int ret = qcom_flash_pair_set(&flash->pair, false, current_ma);

	if (!ret)
		flash->active = NULL;
	return ret;
}

static int camx_flash_release(struct camss_camx *camx, unsigned int slot)
{
	struct camss_camx_flash *flash = camx->flash;
	struct camx_flash_file *ctx = flash->leases[slot];
	unsigned int i;
	int ret = 0;

	lockdep_assert_held(&camx->lock);
	if (flash->active == ctx) {
		ret = camx_flash_off(flash);
		flash->active = NULL;
	}
	camss_camx_handle_drop(camx->owner, ctx->handle);
	flash->leases[slot] = NULL;
	for (i = 0; i < ARRAY_SIZE(flash->leases); i++)
		if (flash->leases[i])
			return ret;

	flash->session = 0;
	return qcom_flash_pair_release(&flash->pair);
}

static void camx_flash_close_slot(struct camss_camx *camx, unsigned int slot)
{
	int ret = camx_flash_release(camx, slot);

	if (ret)
		dev_err(camx->media.dev, "Could not switch off the camera flash: %pe\n",
			ERR_PTR(ret));
}

void camss_camx_flash_release(struct camss_camx *camx)
{
	struct camss_camx_flash *flash = camx->flash;
	unsigned int i;

	lockdep_assert_held(&camx->lock);
	if (!flash)
		return;

	for (i = 0; i < ARRAY_SIZE(flash->leases); i++)
		if (flash->leases[i])
			camx_flash_close_slot(camx, i);
}

bool camss_camx_flash_session_busy(struct camss_camx *camx, s32 handle)
{
	struct camss_camx_flash *flash = camx->flash;

	lockdep_assert_held(&camx->lock);
	return flash && flash->session == handle;
}

static int camx_flash_request(struct camss_camx *camx, struct camx_flash_file *ctx,
			      unsigned int slot, const struct cam_control *ctl)
{
	struct camss_camx_flash *flash = camx->flash;
	struct cam_release_dev_cmd pair;
	int ret;

	if (ctl->size != sizeof(pair))
		return -EINVAL;
	if (copy_from_user(&pair, u64_to_user_ptr(ctl->handle), sizeof(pair)))
		return -EFAULT;
	if (pair.dev_handle != ctx->handle || pair.session_handle != ctx->session)
		return -ENOENT;

	switch (ctl->op_code) {
	case CAM_RELEASE_DEV:
		return camx_flash_release(camx, slot);
	case CAM_START_DEV:
		if (ctx->started)
			return -EINVAL;
		ctx->started = true;
		return 0;
	case CAM_STOP_DEV:
		if (!ctx->started)
			return -EINVAL;
		ret = camx_flash_off(flash);
		if (!ret)
			ctx->started = false;
		return ret;
	default:
		return -ENOTTY;
	}
}

static int camx_flash_read_packet(struct cam_crm_memory *mem, const struct cam_config_dev_cmd *cfg,
				  u32 *opcode, struct camx_cmd_buf *cmd)
{
	u32 handle = cfg->packet_handle;
	struct camx_packet pkt;
	size_t pos, cmd_offset;
	int ret;

	if ((cfg->packet_handle != handle && cfg->packet_handle != (u64)(s64)(s32)handle) ||
	    cfg->offset > SIZE_MAX || !IS_ALIGNED(cfg->offset, sizeof(u32)))
		return -EINVAL;

	ret = camss_camx_read(mem, handle, cfg->offset, sizeof(pkt), sizeof(pkt), &pkt);
	if (ret)
		return ret;
	if (pkt.op_code != CAMX_FLASH_INIT_PACKET && pkt.op_code != CAMX_FLASH_NRT_PACKET)
		return -EOPNOTSUPP;
	if (pkt.num_cmd_buf != 1 || pkt.num_io_configs || pkt.num_patches ||
	    !IS_ALIGNED(pkt.cmd_buf_offset, sizeof(u32)) ||
	    check_add_overflow(sizeof(pkt), pkt.cmd_buf_offset, &cmd_offset) ||
	    cmd_offset > pkt.size || sizeof(*cmd) > pkt.size - cmd_offset ||
	    check_add_overflow((size_t)cfg->offset, cmd_offset, &pos))
		return -EINVAL;

	ret = camss_camx_read(mem, handle, pos, pkt.size - cmd_offset, sizeof(*cmd), cmd);
	if (ret)
		return ret;
	if (cmd->length < 4 || cmd->length > CAMX_FLASH_OP_BYTES || cmd->length > cmd->size ||
	    !IS_ALIGNED(cmd->offset, sizeof(u32)))
		return -EINVAL;

	*opcode = pkt.op_code;
	return 0;
}

static int camx_flash_command(struct camss_camx_flash *flash, struct camx_flash_file *ctx,
			      struct cam_crm_memory *mem, const struct camx_cmd_buf *cmd,
			      u32 opcode)
{
	u32 current_ma[ARRAY_SIZE(flash->pair.leds)] = {};
	struct cam_crm_buffer *buffer;
	u8 data[CAMX_FLASH_OP_BYTES];
	struct iosys_map map;
	bool turn_on, strobe;
	u32 available;
	__le32 result;
	u16 count;
	int ret, sync;
	unsigned int i;

	buffer = cam_crm_mem_get(mem, cmd->handle);
	if (!buffer)
		return -ENOENT;
	ret = cam_crm_mem_cpu_begin(buffer, DMA_BIDIRECTIONAL, cmd->offset, cmd->size, &map);
	if (ret)
		goto put;

	iosys_map_memcpy_from(data, &map, 0, cmd->length);
	if (opcode == CAMX_FLASH_NRT_PACKET && data[3] == CAMX_FLASH_QUERY_CURR) {
		ret = -EINVAL;
		if (cmd->length == CAMX_FLASH_QUERY_BYTES) {
			ret = qcom_flash_pair_available(&flash->pair, &available);
			if (!ret) {
				result = cpu_to_le32(available / MILLI);
				iosys_map_memcpy_to(&map, 4, &result, sizeof(result));
			}
		}
	}
	sync = cam_crm_mem_cpu_end(buffer, DMA_BIDIRECTIONAL);

put:
	cam_crm_mem_put(buffer);
	if (ret)
		return ret;
	if (sync)
		return sync;

	if (opcode == CAMX_FLASH_NRT_PACKET && data[3] == CAMX_FLASH_QUERY_CURR)
		return 0;

	/* The signed PM8150L switch has no separate enable regulator. */
	if (opcode == CAMX_FLASH_INIT_PACKET && data[3] == CAMX_FLASH_INIT_INFO)
		return cmd->length == 4 && data[0] == CAMX_FLASH_PMIC ? 0 : -EINVAL;

	if ((opcode != CAMX_FLASH_NRT_PACKET || data[3] != CAMX_FLASH_WIDGET) &&
	    (opcode != CAMX_FLASH_INIT_PACKET || data[3] != CAMX_FLASH_INIT_FIRE))
		return -EOPNOTSUPP;
	if (cmd->length != CAMX_FLASH_OP_BYTES)
		return -EINVAL;

	turn_on = data[2] != CAMX_FLASH_OFF;
	strobe = data[2] == CAMX_FLASH_HIGH;
	count = get_unaligned_le16(data);
	if (count > ARRAY_SIZE(current_ma))
		return -EINVAL;
	if ((strobe && data[3] != CAMX_FLASH_INIT_FIRE) ||
	    (turn_on && data[3] == CAMX_FLASH_INIT_FIRE && ctx->started))
		return -EOPNOTSUPP;
	if (turn_on && data[2] != CAMX_FLASH_LOW && !strobe)
		return -EINVAL;
	if (turn_on && !count)
		return -EINVAL;
	for (i = 0; turn_on && i < count; i++)
		current_ma[i] = get_unaligned_le32(&data[4 + sizeof(u32) * i]);

	if (!turn_on)
		return camx_flash_off(flash);

	flash->active = ctx;
	return qcom_flash_pair_set(&flash->pair, strobe, current_ma);
}

static int camx_flash_configure(struct camss_camx *camx, struct camx_flash_file *ctx,
				void __user *arg, u32 size)
{
	struct camss_camx_flash *flash = camx->flash;
	struct cam_config_dev_cmd cfg;
	struct camx_cmd_buf cmd;
	u32 opcode;
	int ret;

	if (size != sizeof(cfg))
		return -EINVAL;
	if (copy_from_user(&cfg, arg, sizeof(cfg)))
		return -EFAULT;
	if (cfg.dev_handle != ctx->handle || cfg.session_handle != ctx->session)
		return -ENOENT;

	ret = camx_flash_read_packet(camx->owner->mem, &cfg, &opcode, &cmd);
	if (ret)
		return ret;
	return camx_flash_command(flash, ctx, camx->owner->mem, &cmd, opcode);
}

static int camx_flash_open(struct file *file)
{
	struct camx_flash_node *node = video_drvdata(file);
	struct camx_flash_file *ctx;

	guard(mutex)(&node->camx->lock);
	if (!node->camx->online || !node->camx->flash)
		return -ENODEV;

	ctx = kzalloc_obj(*ctx, GFP_KERNEL_ACCOUNT);
	if (!ctx)
		return -ENOMEM;

	v4l2_fh_init(&ctx->fh, &node->video);
	v4l2_fh_add(&ctx->fh, file);
	return 0;
}

static int camx_flash_close(struct file *file)
{
	struct camx_flash_node *node = video_drvdata(file);
	struct camss_camx *camx = node->camx;
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camx_flash_file *ctx = container_of(fh, typeof(*ctx), fh);

	scoped_guard(mutex, &camx->lock) {
		if (camx->flash && camx->flash->leases[node->sensor_slot] == ctx)
			camx_flash_close_slot(camx, node->sensor_slot);
	}

	v4l2_fh_del(fh, file);
	v4l2_fh_exit(fh);
	kfree(ctx);
	return 0;
}

static long camx_flash_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct camx_flash_node *node = video_drvdata(file);
	struct camss_camx *camx = node->camx;
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camx_flash_file *ctx = container_of(fh, typeof(*ctx), fh);
	struct cam_flash_query_cap_info caps;
	struct cam_control ctl;
	void __user *data;

	if (cmd != VIDIOC_CAM_CONTROL)
		return -ENOTTY;
	if (copy_from_user(&ctl, (void __user *)arg, sizeof(ctl)))
		return -EFAULT;
	if (!ctl.handle || ctl.handle_type != CAM_HANDLE_USER_POINTER || ctl.reserved)
		return -EINVAL;
	data = u64_to_user_ptr(ctl.handle);

	guard(mutex)(&camx->lock);
	if (!camx->online || !camx->flash)
		return -ENODEV;
	if (ctl.op_code == CAM_QUERY_CAP) {
		if (ctl.size != sizeof(caps))
			return -EINVAL;
		caps = camx->flash->caps;
		caps.slot_info = rear_flash_slots[node->sensor_slot];
		return copy_to_user(data, &caps, sizeof(caps)) ? -EFAULT : 0;
	}

	if (!camx->owner || camx->owner->tgid != task_tgid(current))
		return -EACCES;
	if (ctl.op_code == CAM_ACQUIRE_DEV)
		return camx_flash_acquire(camx, ctx, node->sensor_slot, data, ctl.size);
	if (camx->flash->leases[node->sensor_slot] != ctx)
		return -ENOENT;

	switch (ctl.op_code) {
	case CAM_CONFIG_DEV:
		return camx_flash_configure(camx, ctx, data, ctl.size);
	case CAM_RELEASE_DEV:
	case CAM_START_DEV:
	case CAM_STOP_DEV:
		return camx_flash_request(camx, ctx, node->sensor_slot, &ctl);
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
static long camx_flash_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return camx_flash_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct v4l2_file_operations camx_flash_fops = {
	.owner = THIS_MODULE,
	.open = camx_flash_open,
	.release = camx_flash_close,
	.unlocked_ioctl = camx_flash_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camx_flash_compat_ioctl,
#endif
};

static void camx_flash_free(struct video_device *video)
{
	kfree(container_of(video, struct camx_flash_node, video));
}

void camss_camx_flash_unregister(struct camss_camx *camx)
{
	struct camss_camx_flash *flash;
	unsigned int i;

	scoped_guard(mutex, &camx->lock) {
		flash = camx->flash;
		camss_camx_flash_release(camx);
		camx->flash = NULL;
	}
	if (!flash)
		return;

	for (i = 0; i < ARRAY_SIZE(flash->nodes); i++) {
		if (!flash->nodes[i])
			continue;
		media_device_unregister_entity(&flash->nodes[i]->entity);
		video_unregister_device(flash->nodes[i]);
		flash->nodes[i] = NULL;
	}
}

int camss_camx_flash_register(struct camss *camss, struct camss_camx *camx)
{
	struct camss_camx_flash *flash = camss->flash;
	struct camx_flash_node *node;
	unsigned int i;
	int ret;

	if (!flash)
		return 0;
	camx->flash = flash;

	for (i = 0; i < ARRAY_SIZE(rear_flash_slots); i++) {
		if (rear_flash_slots[i] < 0)
			continue;

		node = kzalloc_obj(*node);
		if (!node) {
			ret = -ENOMEM;
			goto unregister;
		}
		node->camx = camx;
		node->sensor_slot = i;
		node->video.fops = &camx_flash_fops;
		node->video.release = camx_flash_free;
		node->video.dev_parent = camss->dev;
		strscpy(node->video.name, "cam-flash");
		video_set_drvdata(&node->video, node);
		ret = camss_camx_register_devnode(camx, &node->video, CAMX_FLASH_ENTITY);
		if (ret)
			goto unregister;
		flash->nodes[i] = &node->video;
	}
	return 0;

unregister:
	camss_camx_flash_unregister(camx);
	return ret;
}
