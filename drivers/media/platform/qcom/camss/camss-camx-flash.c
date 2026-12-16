// SPDX-License-Identifier: GPL-2.0-only
/* OnePlus 7 series CamX access to the two PM8150L flash outputs. */

#include <linux/bitfield.h>
#include <linux/compat.h>
#include <linux/iosys-map.h>
#include <linux/led-class-flash.h>
#include <linux/leds-qcom-flash.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/oneplus/guacamole.h>
#include <linux/overflow.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/units.h>

#include <uapi/linux/qcom-cam-flash.h>
#include <uapi/linux/qcom-cam-sensor.h>

#include "../cam-req-mgr-mem.h"
#include "camss.h"
#include "camss-camx-priv.h"

#define CAMX_FLASH_ENTITY	(MEDIA_ENT_F_OLD_BASE + 11)
#define CAMX_FLASH_INIT_PACKET	0
#define CAMX_FLASH_RT_PACKET	1
#define CAMX_FLASH_NRT_PACKET	2
#define CAMX_FLASH_NOP_PACKET	127
#define CAMX_FLASH_INIT_INFO	10
#define CAMX_FLASH_FIRE		11
#define CAMX_FLASH_QUERY_CURR	13
#define CAMX_FLASH_WIDGET	14
#define CAMX_FLASH_INIT_FIRE	16
#define CAMX_FLASH_PMIC		0
#define CAMX_FLASH_DELAY	1

/* The rear sensors share one physical flash pair. */
static const s8 rear_flash_slots[CAMX_SENSOR_SLOTS] = { 7, 8, -1, 9 };
static const s8 guacamoleb_flash_slots[CAMX_SENSOR_SLOTS] = { 0, 1, -1, -1 };

enum camx_flash_operation {
	CAMX_FLASH_NOP,
	CAMX_FLASH_OFF = 1,
	CAMX_FLASH_LOW,
	CAMX_FLASH_HIGH,
};

struct camx_flash_cmd_header {
	__le16 count;
	u8 operation;
	u8 type;
};

struct camx_flash_query_cmd {
	struct camx_flash_cmd_header header;
	__le32 current_ma;
};

union camx_flash_cmd {
	struct camx_flash_cmd_header header;
	struct {
		u8 flash_type;
		u8 reserved[2];
		u8 type;
	} init;
	struct camx_flash_query_cmd query;
	struct {
		struct camx_flash_cmd_header header;
		__le32 current_ma[CAM_FLASH_MAX_LED_TRIGGERS];
	} fire;
};

struct camx_flash_frame {
	enum camx_flash_operation operation;
	u32 current_ma[2];
};

struct camx_flash_file {
	struct v4l2_fh fh;
	struct xarray pending;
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
	const s8 *slot_ids;
	struct cam_flash_query_cap_info caps;
	struct camx_flash_file *leases[CAMX_SENSOR_SLOTS];
	struct camx_flash_file *active;
	u64 active_request;
	s32 session;
	struct video_device *nodes[CAMX_SENSOR_SLOTS];
};

static_assert(sizeof(struct cam_flash_query_cap_info) == 40);
static_assert(sizeof(struct cam_sensor_acquire_dev) == 24);
static_assert(sizeof(struct cam_config_dev_cmd) == 24);
static_assert(sizeof_field(union camx_flash_cmd, init) == 4);
static_assert(sizeof_field(union camx_flash_cmd, query) == 8);
static_assert(sizeof_field(union camx_flash_cmd, fire) == 16);

static const struct camss_camx_timing_ops camx_flash_timing_ops;

u32 camss_camx_flash_sensor_slot(struct camss_camx *camx, unsigned int slot)
{
	lockdep_assert_held(&camx->lock);
	if (!camx->flash || slot >= CAMX_SENSOR_SLOTS || !camx->flash->nodes[slot])
		return U32_MAX;

	return camx->flash->slot_ids[slot];
}

int camss_camx_flash_prepare(struct camss *camss)
{
	struct device *dev = camss->dev;
	struct camss_camx_flash *flash;
	struct led_classdev *led;
	unsigned int i;
	int ret;

	if (!oneplus_sm8150_machine() || !device_property_present(dev, "leds"))
		return 0;

	flash = devm_kzalloc(dev, sizeof(*flash), GFP_KERNEL);
	if (!flash)
		return -ENOMEM;

	flash->slot_ids = of_machine_is_compatible("oneplus,guacamoleb") ?
			  guacamoleb_flash_slots : rear_flash_slots;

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

	handle = camss_camx_handle_alloc(camx->owner, CAMX_DEVICE_HANDLE, acquire.session_handle);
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
	camss_camx_handle_timing(camx->owner, handle, CAMX_FLASH_DELAY, &camx_flash_timing_ops);
	return 0;

drop_handle:
	camss_camx_handle_drop(camx->owner, handle);
	return ret;
}

static int camx_flash_off(struct camss_camx_flash *flash)
{
	const u32 current_ma[ARRAY_SIZE(flash->pair.leds)] = {};
	int ret = qcom_flash_pair_set(&flash->pair, false, current_ma);

	if (!ret) {
		flash->active = NULL;
		flash->active_request = 0;
	}
	return ret;
}

static int camx_flash_fire(struct camss_camx_flash *flash, struct camx_flash_file *ctx,
			  u64 request_id, const struct camx_flash_frame *frame)
{
	if (frame->operation == CAMX_FLASH_OFF)
		return camx_flash_off(flash);

	flash->active = ctx;
	flash->active_request = request_id;
	return qcom_flash_pair_set(&flash->pair, frame->operation == CAMX_FLASH_HIGH,
				   frame->current_ma);
}

#define CAMX_FLASH_PACK_OP	GENMASK(1, 0)
#define CAMX_FLASH_PACK_LED0	GENMASK(15, 2)
#define CAMX_FLASH_PACK_LED1	GENMASK(29, 16)
#define CAMX_FLASH_PACK_MAX_MA	FIELD_MAX(CAMX_FLASH_PACK_LED0)

static void *camx_flash_pack_frame(const struct camx_flash_frame *frame)
{
	unsigned long packed;

	packed = FIELD_PREP(CAMX_FLASH_PACK_OP, frame->operation) |
		 FIELD_PREP(CAMX_FLASH_PACK_LED0,
			    min_t(u32, frame->current_ma[0], CAMX_FLASH_PACK_MAX_MA)) |
		 FIELD_PREP(CAMX_FLASH_PACK_LED1,
			    min_t(u32, frame->current_ma[1], CAMX_FLASH_PACK_MAX_MA));
	return xa_mk_value(packed);
}

static struct camx_flash_frame camx_flash_unpack_frame(void *entry)
{
	unsigned long packed = xa_to_value(entry);

	return (struct camx_flash_frame) {
		.operation = FIELD_GET(CAMX_FLASH_PACK_OP, packed),
		.current_ma = {
			FIELD_GET(CAMX_FLASH_PACK_LED0, packed),
			FIELD_GET(CAMX_FLASH_PACK_LED1, packed),
		},
	};
}

static void camx_flash_clear_pending(struct camx_flash_file *ctx)
{
	xa_destroy(&ctx->pending);
}

static struct camx_flash_file *camx_flash_by_device(struct camss_camx_flash *flash, s32 device)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(flash->leases); i++)
		if (flash->leases[i] && flash->leases[i]->handle == device)
			return flash->leases[i];

	return NULL;
}

static int camx_flash_apply(struct camss_camx *camx, s32 device, u64 request_id)
{
	struct camx_flash_file *ctx = camx_flash_by_device(camx->flash, device);
	struct camx_flash_frame frame;
	void *entry;

	if (!ctx)
		return -ENODEV;
	entry = xa_erase(&ctx->pending, request_id);
	if (!entry)
		return -ENOENT;
	frame = camx_flash_unpack_frame(entry);
	if (frame.operation == CAMX_FLASH_NOP ||
	    (!ctx->started && frame.operation != CAMX_FLASH_OFF))
		return 0;

	return camx_flash_fire(camx->flash, ctx, request_id, &frame);
}

static void camx_flash_cancel(struct camss_camx *camx, s32 device, u64 request_id)
{
	struct camss_camx_flash *flash = camx->flash;
	struct camx_flash_file *ctx = camx_flash_by_device(flash, device);
	int ret;

	if (!ctx)
		return;
	if (request_id)
		xa_erase(&ctx->pending, request_id);
	else
		camx_flash_clear_pending(ctx);

	if (flash->active != ctx || !flash->active_request ||
	    (request_id && flash->active_request != request_id))
		return;

	ret = camx_flash_off(flash);
	if (ret)
		dev_err(camx->media.dev, "Could not switch off the camera flash: %pe\n",
			ERR_PTR(ret));
}

static const struct camss_camx_timing_ops camx_flash_timing_ops = {
	.apply = camx_flash_apply,
	.cancel = camx_flash_cancel,
};

static int camx_flash_release(struct camss_camx *camx, unsigned int slot)
{
	struct camss_camx_flash *flash = camx->flash;
	struct camx_flash_file *ctx = flash->leases[slot];
	unsigned int i;
	int ret = 0;

	lockdep_assert_held(&camx->lock);
	camss_camx_handle_drop(camx->owner, ctx->handle);
	camx_flash_clear_pending(ctx);
	if (flash->active == ctx) {
		ret = camx_flash_off(flash);
		flash->active = NULL;
		flash->active_request = 0;
	}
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
		if (!ret) {
			camx_flash_clear_pending(ctx);
			ctx->started = false;
		}
		return ret;
	default:
		return -ENOTTY;
	}
}

static int camx_flash_read_packet(struct cam_crm_memory *mem, const struct cam_config_dev_cmd *cfg,
				  struct camx_packet *pkt, struct camx_cmd_buf *cmd)
{
	u32 handle = cfg->packet_handle;
	size_t pos, cmd_offset;
	bool nop;
	int ret;

	if ((cfg->packet_handle != handle && cfg->packet_handle != (u64)(s64)(s32)handle) ||
	    cfg->offset > SIZE_MAX || !IS_ALIGNED(cfg->offset, sizeof(u32)))
		return -EINVAL;

	ret = camss_camx_read(mem, handle, cfg->offset, sizeof(*pkt), sizeof(*pkt), pkt);
	if (ret)
		return ret;
	if (pkt->size < sizeof(*pkt) || pkt->num_io_configs || pkt->num_patches)
		return -EINVAL;

	pkt->op_code &= GENMASK(23, 0);
	nop = pkt->op_code == CAMX_FLASH_NOP_PACKET;
	switch (pkt->op_code) {
	case CAMX_FLASH_RT_PACKET:
	case CAMX_FLASH_NOP_PACKET:
		if (!pkt->request_id || pkt->request_id > min_t(u64, S64_MAX, ULONG_MAX))
			return -EINVAL;
		break;
	case CAMX_FLASH_INIT_PACKET:
	case CAMX_FLASH_NRT_PACKET:
		break;
	default:
		return -EOPNOTSUPP;
	}

	if (nop && !pkt->num_cmd_buf)
		return 0;
	if (pkt->num_cmd_buf != 1 || !IS_ALIGNED(pkt->cmd_buf_offset, sizeof(u32)) ||
	    check_add_overflow(sizeof(*pkt), pkt->cmd_buf_offset, &cmd_offset) ||
	    cmd_offset > pkt->size || sizeof(*cmd) > pkt->size - cmd_offset ||
	    check_add_overflow((size_t)cfg->offset, cmd_offset, &pos))
		return -EINVAL;

	ret = camss_camx_read(mem, handle, pos, pkt->size - cmd_offset, sizeof(*cmd), cmd);
	if (ret)
		return ret;
	if (nop)
		return cmd->length ? -EINVAL : 0;
	if (cmd->length < sizeof(struct camx_flash_cmd_header) ||
	    cmd->length > sizeof(union camx_flash_cmd) || cmd->length > cmd->size ||
	    !IS_ALIGNED(cmd->offset, sizeof(u32)))
		return -EINVAL;

	return 0;
}

static int camx_flash_read_command(struct camss_camx_flash *flash, struct cam_crm_memory *mem,
				  const struct camx_cmd_buf *cmd, u32 opcode,
				  union camx_flash_cmd *data)
{
	struct cam_crm_buffer *buffer;
	struct iosys_map map;
	u32 available;
	int ret, sync;

	buffer = cam_crm_mem_get(mem, cmd->handle);
	if (!buffer)
		return -ENOENT;
	ret = cam_crm_mem_cpu_begin(buffer, DMA_BIDIRECTIONAL, cmd->offset, cmd->size, &map);
	if (ret)
		goto put;

	iosys_map_memcpy_from(data, &map, 0, cmd->length);
	if (opcode == CAMX_FLASH_NRT_PACKET && data->header.type == CAMX_FLASH_QUERY_CURR) {
		ret = -EINVAL;
		if (cmd->length == sizeof(data->query)) {
			ret = qcom_flash_pair_available(&flash->pair, &available);
			if (!ret) {
				data->query.current_ma = cpu_to_le32(available / MILLI);
				iosys_map_memcpy_to(&map, offsetof(struct camx_flash_query_cmd, current_ma),
						    &data->query.current_ma,
						    sizeof(data->query.current_ma));
			}
		}
	}
	sync = cam_crm_mem_cpu_end(buffer, DMA_BIDIRECTIONAL);
	ret = ret ?: sync;

put:
	cam_crm_mem_put(buffer);
	return ret;
}

static int camx_flash_decode_fire(const union camx_flash_cmd *data, u32 length,
				  struct camx_flash_frame *frame)
{
	u16 count = le16_to_cpu(data->fire.header.count);

	if (length != sizeof(data->fire) || count > ARRAY_SIZE(frame->current_ma))
		return -EINVAL;

	switch (data->fire.header.operation) {
	case CAMX_FLASH_OFF:
		break;
	case CAMX_FLASH_LOW:
	case CAMX_FLASH_HIGH:
		if (!count)
			return -EINVAL;
		for (unsigned int i = 0; i < count; i++)
			frame->current_ma[i] = le32_to_cpu(data->fire.current_ma[i]);
		break;
	default:
		return -EINVAL;
	}

	frame->operation = data->fire.header.operation;
	return 0;
}

static int camx_flash_stage(struct camss_camx *camx, struct camx_flash_file *ctx,
			   u64 request_id, const struct camx_flash_frame *frame)
{
	enum camss_camx_frame_timing timing = CAMX_FRAME_TIMING_NORMAL;
	int ret;

	if (frame->operation == CAMX_FLASH_OFF)
		timing = CAMX_FRAME_TIMING_FLASH_OFF;
	else if (frame->operation != CAMX_FLASH_NOP)
		timing = CAMX_FRAME_TIMING_FLASH_FIRE;

	ret = xa_insert(&ctx->pending, request_id, camx_flash_pack_frame(frame),
			GFP_KERNEL_ACCOUNT);
	if (ret)
		return ret == -EBUSY ? -EALREADY : ret;
	ret = camss_camx_stage_device_request(camx, ctx->handle, request_id, timing);
	if (ret)
		xa_erase(&ctx->pending, request_id);

	return ret;
}

static int camx_flash_configure(struct camss_camx *camx, struct camx_flash_file *ctx,
				void __user *arg, u32 size)
{
	struct camss_camx_flash *flash = camx->flash;
	struct cam_crm_memory *mem = camx->owner->mem;
	struct cam_config_dev_cmd cfg;
	struct camx_flash_frame frame = {};
	struct camx_cmd_buf cmd;
	union camx_flash_cmd data;
	struct camx_packet pkt;
	int ret;

	if (size != sizeof(cfg))
		return -EINVAL;
	if (copy_from_user(&cfg, arg, sizeof(cfg)))
		return -EFAULT;
	if (cfg.dev_handle != ctx->handle || cfg.session_handle != ctx->session)
		return -ENOENT;

	ret = camx_flash_read_packet(mem, &cfg, &pkt, &cmd);
	if (ret)
		return ret;
	if (pkt.op_code == CAMX_FLASH_NOP_PACKET) {
		ret = camx_flash_stage(camx, ctx, pkt.request_id, &frame);
		return ret == -ENOLINK ? 0 : ret;
	}

	ret = camx_flash_read_command(flash, mem, &cmd, pkt.op_code, &data);
	if (ret)
		return ret;

	switch (pkt.op_code) {
	case CAMX_FLASH_INIT_PACKET:
		/* The signed PM8150L switch has no separate enable regulator. */
		if (data.header.type == CAMX_FLASH_INIT_INFO) {
			if (cmd.length != sizeof(data.init) || data.init.flash_type != CAMX_FLASH_PMIC)
				return -EINVAL;
			return 0;
		}
		if (data.header.type != CAMX_FLASH_INIT_FIRE)
			return -EOPNOTSUPP;
		break;
	case CAMX_FLASH_NRT_PACKET:
		if (data.header.type == CAMX_FLASH_QUERY_CURR)
			return 0;
		if (data.header.type != CAMX_FLASH_WIDGET)
			return -EOPNOTSUPP;
		break;
	case CAMX_FLASH_RT_PACKET:
		if (data.header.type != CAMX_FLASH_FIRE)
			return -EOPNOTSUPP;
		break;
	}

	ret = camx_flash_decode_fire(&data, cmd.length, &frame);
	if (ret)
		return ret;
	if (pkt.op_code == CAMX_FLASH_RT_PACKET) {
		ret = camx_flash_stage(camx, ctx, pkt.request_id, &frame);
		if (ret == -ENOLINK) {
			dev_dbg(camx->media.dev,
				"Ignoring unlinked flash packet for request %llu\n",
				pkt.request_id);
			return 0;
		}
		return ret;
	}
	if ((pkt.op_code == CAMX_FLASH_NRT_PACKET && frame.operation == CAMX_FLASH_HIGH) ||
	    (pkt.op_code == CAMX_FLASH_INIT_PACKET && frame.operation != CAMX_FLASH_OFF &&
	     ctx->started))
		return -EOPNOTSUPP;

	return camx_flash_fire(flash, ctx, 0, &frame);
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

	xa_init(&ctx->pending);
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
	xa_destroy(&ctx->pending);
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
		return camss_camx_event_ioctl(file, cmd, arg);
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
		caps.slot_info = camx->flash->slot_ids[node->sensor_slot];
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
	.poll = camss_camx_poll,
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

	for (i = 0; i < CAMX_SENSOR_SLOTS; i++) {
		if (flash->slot_ids[i] < 0)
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
