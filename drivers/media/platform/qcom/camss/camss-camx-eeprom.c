// SPDX-License-Identifier: GPL-2.0-only
/* OnePlus 7 and 7 Pro CamX module calibration. */

#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iosys-map.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/sched/signal.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <media/i2c/imx471.h>
#include <media/i2c/imx586.h>
#include <uapi/linux/qcom-cam-sensor.h>

#include "../cam-req-mgr-mem.h"
#include "camss-camx-priv.h"

#define CAMX_EEPROM_ENTITY	(MEDIA_ENT_F_OLD_BASE + 12)
#define CAMX_EEPROM_INIT	0x04000000
#define CAMX_EEPROM_BLOB_FORMAT	20
#define CAMX_EEPROM_POWER_BUF	9
#define CAMX_EEPROM_WAIT_SW	3
#define CAMX_EEPROM_FAST_PLUS	3

enum camx_eeprom_command {
	CAMX_EEPROM_POWER_UP = 2,
	CAMX_EEPROM_POWER_DOWN = 3,
	CAMX_EEPROM_I2C_INFO = 4,
	CAMX_EEPROM_CONT_READ = 8,
	CAMX_EEPROM_WAIT = 9,
};

enum camx_eeprom_rail {
	CAMX_EEPROM_MCLK,
	CAMX_EEPROM_VANA,
	CAMX_EEPROM_VDIG,
	CAMX_EEPROM_VIO,
	CAMX_EEPROM_RESET = 8,
	CAMX_EEPROM_CUSTOM1 = 10,
};

struct camx_eeprom_power {
	__le16 count;
	u8 reserved;
	u8 type;
	__le16 rail;
	__le16 padding;
	__le32 value_low;
	__le32 value_high;
};

struct camx_eeprom_power_wait {
	struct camx_eeprom_power power;
	__le16 delay_ms;
	u8 operation;
	u8 type;
};

#define CAMX_POWER_STEP(cmd, seq, val) { \
	.count = cpu_to_le16(1), .type = (cmd), .rail = cpu_to_le16(seq), \
	.value_low = cpu_to_le32(val), \
}

#define CAMX_POWER_WAIT_STEP(cmd, seq, val) { \
	.power = CAMX_POWER_STEP(cmd, seq, val), .delay_ms = cpu_to_le16(1), \
	.operation = CAMX_EEPROM_WAIT_SW, .type = CAMX_EEPROM_WAIT, \
}

static const struct camx_eeprom_power_wait camx_main_power[] = {
	CAMX_POWER_WAIT_STEP(CAMX_EEPROM_POWER_UP, CAMX_EEPROM_VANA, 0),
	CAMX_POWER_WAIT_STEP(CAMX_EEPROM_POWER_UP, CAMX_EEPROM_VDIG, 0),
	CAMX_POWER_WAIT_STEP(CAMX_EEPROM_POWER_UP, CAMX_EEPROM_VIO, 0),
	CAMX_POWER_WAIT_STEP(CAMX_EEPROM_POWER_UP, CAMX_EEPROM_MCLK, 19200000),
	CAMX_POWER_WAIT_STEP(CAMX_EEPROM_POWER_UP, CAMX_EEPROM_RESET, 1),
	CAMX_POWER_WAIT_STEP(CAMX_EEPROM_POWER_DOWN, CAMX_EEPROM_RESET, 0),
	CAMX_POWER_WAIT_STEP(CAMX_EEPROM_POWER_DOWN, CAMX_EEPROM_MCLK, 0),
	CAMX_POWER_WAIT_STEP(CAMX_EEPROM_POWER_DOWN, CAMX_EEPROM_VIO, 0),
	CAMX_POWER_WAIT_STEP(CAMX_EEPROM_POWER_DOWN, CAMX_EEPROM_VDIG, 0),
	CAMX_POWER_WAIT_STEP(CAMX_EEPROM_POWER_DOWN, CAMX_EEPROM_VANA, 0),
};

/* The standard module adds a custom gate around the calibration read. */
static const struct camx_eeprom_power camx_main_gates[] = {
	CAMX_POWER_STEP(CAMX_EEPROM_POWER_UP, CAMX_EEPROM_CUSTOM1, 1),
	{
		.count = cpu_to_le16(2),
		.type = CAMX_EEPROM_POWER_DOWN,
		.rail = cpu_to_le16(CAMX_EEPROM_CUSTOM1),
	},
};

static const struct camx_eeprom_power camx_vio_power[] = {
	CAMX_POWER_STEP(CAMX_EEPROM_POWER_UP, CAMX_EEPROM_VIO, 0),
	CAMX_POWER_STEP(CAMX_EEPROM_POWER_DOWN, CAMX_EEPROM_VIO, 0),
};

static const struct camx_eeprom_power_wait camx_wide_power[] = {
	CAMX_POWER_WAIT_STEP(CAMX_EEPROM_POWER_UP, CAMX_EEPROM_VIO, 0),
	CAMX_POWER_WAIT_STEP(CAMX_EEPROM_POWER_DOWN, CAMX_EEPROM_VIO, 0),
};

struct camx_eeprom_range {
	u16 start;
	u16 length;
};

struct camx_eeprom_layout {
	const void *power;
	size_t power_length;
	struct camx_eeprom_range ranges[2];
	u8 num_ranges;
};

static const struct camx_eeprom_layout camx_eeprom_layouts[] = {
	[CAMX_MAIN_SLOT] = {
		.power = camx_main_power,
		.power_length = sizeof(camx_main_power),
		.ranges = { { 0, SZ_4K }, { 0x2000, SZ_8K } },
		.num_ranges = 2,
	},
	[CAMX_TELEPHOTO_SLOT] = {
		.power = camx_vio_power,
		.power_length = sizeof(camx_vio_power),
		.ranges = { { 0, SZ_8K } },
		.num_ranges = 1,
	},
	[CAMX_FRONT_SLOT] = {
		.power = camx_vio_power,
		.power_length = sizeof(camx_vio_power),
		.ranges = { { 0, 0x1f5d } },
		.num_ranges = 1,
	},
	[CAMX_ULTRAWIDE_SLOT] = {
		.power = camx_wide_power,
		.power_length = sizeof(camx_wide_power),
		.ranges = { { 0, SZ_4K } },
		.num_ranges = 1,
	},
};

static const struct camx_eeprom_layout camx_guacamoleb_main = {
	.power = camx_main_power,
	.power_length = sizeof(camx_main_power) + sizeof(camx_main_gates) - sizeof(__le32),
	.ranges = { { 0, SZ_4K }, { SZ_4K, SZ_4K } },
	.num_ranges = 2,
};

static const struct camx_eeprom_layout camx_guacamoleb_depth = {
	.power = camx_wide_power,
	.power_length = sizeof(camx_wide_power),
	.ranges = { { 0, 0x140a } },
	.num_ranges = 1,
};

static const struct camx_eeprom_layout camx_imx520 = {
	.power = camx_vio_power,
	.power_length = sizeof(camx_vio_power),
	.ranges = { { 0, 0x134d } },
	.num_ranges = 1,
};

static const u32 camx_eeprom_slots[] = {
	[CAMX_MAIN_SLOT] = 7,
	[CAMX_DEPTH_SLOT] = 8,
	[CAMX_FRONT_SLOT] = 9,
	[CAMX_ULTRAWIDE_SLOT] = 10,
};

struct camx_eeprom_read {
	__le16 count;
	u8 operation;
	u8 type;
	u8 data_type;
	u8 addr_type;
	__le16 reserved;
	__le32 start;
};

struct camx_eeprom_map {
	__le16 slave_addr;
	u8 frequency;
	u8 type;
	struct camx_eeprom_read reads[2];
};

struct camx_eeprom_file {
	struct v4l2_fh fh;
	u64 generation;
	s32 session;
	s32 device;
};

struct camss_camx_eeprom {
	struct camss_camx *camx;
	struct v4l2_subdev *sd;
	struct video_device *video;
	struct camx_eeprom_file *lease;
	enum camx_sensor_slot sensor;
	u16 addr;
	bool front_module;
};

static_assert(sizeof(struct cam_eeprom_query_cap) == 8);
static_assert(sizeof(struct camx_eeprom_power) == 16);
static_assert(sizeof(struct camx_eeprom_power_wait) == 20);
static_assert(sizeof(struct camx_eeprom_read) == 12);
static_assert(sizeof(struct camx_eeprom_map) == 28);

int camss_camx_eeprom_read_nvmem(struct device *dev, unsigned int offset,
				void *data, size_t length, unsigned int settle_us)
{
	struct device_node *node __free(device_node) =
		of_parse_phandle(dev_of_node(dev), "nvmem", 0);
	struct device *provider __free(put_device) = NULL;
	struct nvmem_device *nvmem;
	struct i2c_client *client;
	int ret, suspend_ret;

	if (!node)
		return -ENOENT;
	client = of_find_i2c_device_by_node(node);
	if (!client)
		return -ENODEV;
	provider = &client->dev;

	guard(device)(provider);
	if (!device_is_bound(provider))
		return -ENODEV;
	nvmem = nvmem_device_get(dev, "module");
	if (IS_ERR(nvmem))
		return PTR_ERR(nvmem);

	if (settle_us) {
		ret = pm_runtime_resume_and_get(provider);
		if (ret < 0)
			goto put_nvmem;
		fsleep(settle_us);
	}
	ret = nvmem_device_read(nvmem, offset, length, data);
	if (settle_us) {
		suspend_ret = pm_runtime_put_sync_suspend(provider);
		fsleep(settle_us);
		if (ret >= 0 && suspend_ret < 0)
			ret = suspend_ret;
	}
put_nvmem:
	nvmem_device_put(nvmem);

	return ret < 0 ? ret : 0;
}

static int camx_eeprom_read_calibration(struct camss_camx_eeprom *eeprom,
				       enum camx_sensor_slot sensor, void *data, size_t len)
{
	if (IS_BUILTIN(CONFIG_VIDEO_IMX586) && eeprom->sensor == CAMX_MAIN_SLOT) {
		if (sensor == CAMX_MAIN_SLOT)
			return imx586_camx_read_otp(eeprom->sd, 0, data, len);
		if (sensor == CAMX_TELEPHOTO_SLOT)
			return imx586_camx_read_telephoto_otp(eeprom->sd, data, len);
	}

	if (IS_BUILTIN(CONFIG_VIDEO_IMX471) && eeprom->front_module)
		return imx471_camx_read_otp(eeprom->sd, data, len);

	return camss_camx_eeprom_read_nvmem(eeprom->sd->dev, 0, data, len,
					   sensor == CAMX_FRONT_SLOT ? 0 : USEC_PER_MSEC);
}

static int camx_eeprom_read_cmd(struct cam_crm_memory *mem,
			       const struct camx_cmd_buf *cmd, u32 type, size_t bytes, void *data)
{
	if (cmd->type != type || cmd->length != bytes || cmd->length > cmd->size ||
	    !IS_ALIGNED(cmd->offset, sizeof(u32)))
		return -EINVAL;

	return camss_camx_read(mem, cmd->handle, cmd->offset, cmd->size, bytes, data);
}

static bool camx_eeprom_power_matches(const struct camx_eeprom_layout *layout,
				      u8 *power)
{
	const size_t up = sizeof(camx_main_power) / 2;
	const u8 *main = (const u8 *)camx_main_power;
	size_t pos = 0;

	/* Ignore the same command header padding as the sensor parser. */
	while (pos + 4 <= layout->power_length) {
		u8 *cmd = power + pos;

		pos += 4;
		if (cmd[3] == CAMX_EEPROM_WAIT)
			continue;
		if (cmd[3] != CAMX_EEPROM_POWER_UP && cmd[3] != CAMX_EEPROM_POWER_DOWN)
			return false;
		cmd[2] = 0;
		pos += get_unaligned_le16(cmd) * 12;
	}
	if (pos != layout->power_length)
		return false;

	if (layout != &camx_guacamoleb_main)
		return !memcmp(power, layout->power, layout->power_length);

	/* The gate and reset share one power-down command header. */
	return !memcmp(power, main, up) &&
	       !memcmp(power + up, camx_main_gates, sizeof(camx_main_gates)) &&
	       !memcmp(power + up + sizeof(camx_main_gates), main + up + sizeof(__le32),
		       up - sizeof(__le32));
}

static int camx_eeprom_validate(struct camss_camx_eeprom *eeprom,
			       struct cam_crm_memory *mem, const struct camx_cmd_buf cmd[2],
			       enum camx_sensor_slot *sensor)
{
	struct camx_eeprom_map map;
	const struct camx_eeprom_layout *layout;
	u8 power[sizeof(camx_main_power) + sizeof(camx_main_gates)];
	unsigned int i, total = 0;
	size_t map_bytes;
	int ret;

	*sensor = eeprom->sensor;
	if (*sensor == CAMX_MAIN_SLOT && eeprom->addr == IMX586_GUACAMOLEB_EEPROM_ADDR) {
		layout = &camx_guacamoleb_main;
	} else if (*sensor == CAMX_DEPTH_SLOT) {
		layout = &camx_guacamoleb_depth;
	} else if (eeprom->front_module && eeprom->addr == IMX520_GUACAMOLEB_EEPROM_ADDR) {
		layout = &camx_imx520;
	} else {
		if (*sensor == CAMX_MAIN_SLOT && cmd[1].length < sizeof(map))
			*sensor = CAMX_TELEPHOTO_SLOT;
		layout = &camx_eeprom_layouts[*sensor];
	}

	ret = camx_eeprom_read_cmd(mem, &cmd[0], CAMX_EEPROM_POWER_BUF,
				   layout->power_length, power);
	if (ret)
		return ret;
	if (!camx_eeprom_power_matches(layout, power)) {
		dev_warn_ratelimited(eeprom->sd->dev, "unrecognized power sequence for slot %u\n",
				     *sensor);
		return -EINVAL;
	}

	map_bytes = offsetof(struct camx_eeprom_map, reads) +
		    layout->num_ranges * sizeof(map.reads[0]);
	if (cmd[1].length == map_bytes + sizeof(u32)) {
		u8 raw[sizeof(map) + sizeof(u32)];
		const u8 *wait = raw + map_bytes;

		ret = camx_eeprom_read_cmd(mem, &cmd[1], CAMX_CMD_BUF_I2C, cmd[1].length, raw);
		if (ret)
			return ret;
		/* A zero-duration wait at the end of the read is a no-op. */
		if (wait[3] != CAMX_EEPROM_WAIT || wait[2] != CAMX_EEPROM_WAIT_SW ||
		    get_unaligned_le16(wait)) {
			dev_warn_ratelimited(eeprom->sd->dev,
					     "unexpected calibration commands for slot %u: %*ph\n",
					     *sensor, (int)cmd[1].length, raw);
			return -EINVAL;
		}
		memcpy(&map, raw, map_bytes);
	} else {
		ret = camx_eeprom_read_cmd(mem, &cmd[1], CAMX_CMD_BUF_I2C, map_bytes, &map);
		if (ret)
			return ret;
	}
	if (map.type != CAMX_EEPROM_I2C_INFO || map.frequency != CAMX_EEPROM_FAST_PLUS ||
	    le16_to_cpu(map.slave_addr) != eeprom->addr << 1)
		return -EINVAL;

	for (i = 0; i < layout->num_ranges; i++) {
		const struct camx_eeprom_read *read = &map.reads[i];
		const struct camx_eeprom_range *range = &layout->ranges[i];

		if (read->type != CAMX_EEPROM_CONT_READ || read->operation != CAMX_EEPROM_CONT_READ ||
		    read->data_type != 1 || read->addr_type != 2 || read->reserved ||
		    le32_to_cpu(read->start) != range->start || le16_to_cpu(read->count) != range->length)
			return -EINVAL;
		total += range->length;
	}

	return total;
}

static int camx_eeprom_configure(struct camss_camx_eeprom *eeprom,
				struct cam_crm_memory *mem, const struct cam_config_dev_cmd *config)
{
	struct camx_cmd_buf cmd[2];
	struct camx_packet packet;
	struct camx_io_config io;
	struct cam_crm_buffer *buffer;
	struct iosys_map map;
	enum camx_sensor_slot sensor;
	u32 handle = config->packet_handle;
	size_t offset = config->offset;
	int ret, length, sync_ret;
	u8 *data __free(kfree) = NULL;

	if (config->offset != offset || !IS_ALIGNED(offset, sizeof(u32)) ||
	    (config->packet_handle != handle && config->packet_handle != (u64)(s64)(s32)handle))
		return -EINVAL;
	ret = camss_camx_read(mem, handle, offset, sizeof(packet), sizeof(packet), &packet);
	if (ret)
		return ret;
	if (packet.op_code != CAMX_EEPROM_INIT || packet.request_id || packet.num_patches ||
	    packet.num_cmd_buf != ARRAY_SIZE(cmd) || packet.num_io_configs != 1 ||
	    packet.io_configs_offset < packet.cmd_buf_offset ||
	    packet.io_configs_offset - packet.cmd_buf_offset < sizeof(cmd))
		return -EINVAL;

	ret = camss_camx_read_packet_section(mem, config, &packet, packet.cmd_buf_offset,
					    sizeof(cmd), cmd);
	if (ret)
		return ret;
	length = camx_eeprom_validate(eeprom, mem, cmd, &sensor);
	if (length < 0)
		return length;

	ret = camss_camx_read_packet_section(mem, config, &packet, packet.io_configs_offset,
					    sizeof(io), &io);
	if (ret)
		return ret;
	if (io.direction != CAMX_IO_OUTPUT || io.format != CAMX_EEPROM_BLOB_FORMAT ||
	    !io.handles[0] || io.handles[1] || io.handles[2] || io.resource_type ||
	    io.aux.length || io.fence > 0 || io.early_fence > 0)
		return -EINVAL;
	data = kmalloc(length, GFP_KERNEL_ACCOUNT);
	if (!data)
		return -ENOMEM;
	buffer = cam_crm_mem_get(mem, io.handles[0]);
	if (!buffer)
		return -ENOENT;

	ret = cam_crm_mem_cpu_begin(buffer, DMA_BIDIRECTIONAL, io.offsets[0], length, &map);
	if (!ret) {
		ret = camx_eeprom_read_calibration(eeprom, sensor, data, length);
		if (!ret)
			iosys_map_memcpy_to(&map, 0, data, length);
		sync_ret = cam_crm_mem_cpu_end(buffer, DMA_BIDIRECTIONAL);
		if (!ret)
			ret = sync_ret;
	}
	cam_crm_mem_put(buffer);

	return ret;
}

static int camx_eeprom_acquire(struct camss_camx_eeprom *eeprom, struct camx_eeprom_file *ctx,
			       struct camss_camx_file *owner, void __user *arg, u32 size)
{
	struct cam_sensor_acquire_dev acquire;
	s32 handle;

	/* The signed CSL puts the query capability size in the acquire control. */
	if (size != sizeof(acquire) && size != sizeof(struct cam_eeprom_query_cap))
		return -EINVAL;
	if (copy_from_user(&acquire, arg, sizeof(acquire)))
		return -EFAULT;
	if (acquire.handle_type != CAM_HANDLE_USER_POINTER || acquire.reserved || acquire.info_handle)
		return -EINVAL;
	if (!camss_camx_handle_is_live(owner, acquire.session_handle, CAMX_SESSION_HANDLE))
		return -ENOENT;
	if (eeprom->lease)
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
	eeprom->lease = ctx;

	return 0;
}

static void camx_eeprom_drop_lease(struct camss_camx_eeprom *eeprom)
{
	lockdep_assert_held(&eeprom->camx->lock);
	if (!eeprom->lease)
		return;

	camss_camx_handle_drop(eeprom->camx->owner, eeprom->lease->device);
	eeprom->lease = NULL;
}

void camss_camx_eeproms_release(struct camss_camx *camx)
{
	unsigned int i;

	lockdep_assert_held(&camx->lock);
	for (i = 0; i < ARRAY_SIZE(camx->eeproms); i++)
		if (camx->eeproms[i])
			camx_eeprom_drop_lease(camx->eeproms[i]);
}

u32 camss_camx_eeprom_slot(struct camss_camx *camx, enum camx_sensor_slot slot)
{
	lockdep_assert_held(&camx->lock);
	if (slot == CAMX_TELEPHOTO_SLOT && !camx->eeproms[slot] &&
	    camx->eeproms[CAMX_MAIN_SLOT] &&
	    camx->eeproms[CAMX_MAIN_SLOT]->addr == IMX586_PRO_EEPROM_ADDR)
		slot = CAMX_MAIN_SLOT;

	return camx->eeproms[slot] ? camx_eeprom_slots[slot] : U32_MAX;
}

static int camx_eeprom_open(struct file *file)
{
	struct camss_camx_eeprom *eeprom = video_drvdata(file);
	struct camss_camx *camx = eeprom->camx;
	struct camx_eeprom_file *ctx;

	guard(mutex)(&camx->lock);
	if (!camx->online || camx->eeproms[eeprom->sensor] != eeprom)
		return -ENODEV;
	if (!camx->owner || camx->owner->tgid != task_tgid(current))
		return -EACCES;

	ctx = kzalloc_obj(*ctx, GFP_KERNEL_ACCOUNT);
	if (!ctx)
		return -ENOMEM;
	ctx->generation = camx->owner->generation;
	v4l2_fh_init(&ctx->fh, eeprom->video);
	v4l2_fh_add(&ctx->fh, file);

	return 0;
}

static int camx_eeprom_close(struct file *file)
{
	struct camss_camx_eeprom *eeprom = video_drvdata(file);
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camx_eeprom_file *ctx = container_of(fh, typeof(*ctx), fh);

	scoped_guard(mutex, &eeprom->camx->lock) {
		if (eeprom->lease == ctx)
			camx_eeprom_drop_lease(eeprom);
	}
	v4l2_fh_del(fh, file);
	v4l2_fh_exit(fh);
	kfree(ctx);

	return 0;
}

static long camx_eeprom_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct camss_camx_eeprom *eeprom = video_drvdata(file);
	struct camss_camx *camx = eeprom->camx;
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct camx_eeprom_file *ctx = container_of(fh, typeof(*ctx), fh);
	struct camss_camx_file *owner;
	struct cam_control ctl;
	void __user *data;

	if (cmd != VIDIOC_CAM_CONTROL)
		return -ENOTTY;
	if (copy_from_user(&ctl, (void __user *)arg, sizeof(ctl)))
		return -EFAULT;
	if (ctl.handle_type != CAM_HANDLE_USER_POINTER || !ctl.handle || ctl.reserved)
		return -EINVAL;

	guard(mutex)(&camx->lock);
	if (!camx->online || camx->eeproms[eeprom->sensor] != eeprom)
		return -ENODEV;
	owner = camx->owner;
	if (!owner || owner->generation != ctx->generation || owner->tgid != task_tgid(current))
		return -EACCES;

	data = u64_to_user_ptr(ctl.handle);
	switch (ctl.op_code) {
	case CAM_QUERY_CAP: {
		const struct cam_eeprom_query_cap caps = {
			.slot_info = camx_eeprom_slots[eeprom->sensor],
		};

		if (ctl.size != sizeof(caps))
			return -EINVAL;
		return copy_to_user(data, &caps, sizeof(caps)) ? -EFAULT : 0;
	}
	case CAM_ACQUIRE_DEV:
		return camx_eeprom_acquire(eeprom, ctx, owner, data, ctl.size);
	case CAM_CONFIG_DEV: {
		struct cam_config_dev_cmd config;

		if (ctl.size != sizeof(config))
			return -EINVAL;
		if (copy_from_user(&config, data, sizeof(config)))
			return -EFAULT;
		if (eeprom->lease != ctx || ctx->session != config.session_handle ||
		    ctx->device != config.dev_handle)
			return -ENOENT;
		return camx_eeprom_configure(eeprom, owner->mem, &config);
	}
	case CAM_RELEASE_DEV: {
		struct cam_release_dev_cmd release;

		if (ctl.size != sizeof(release))
			return -EINVAL;
		if (copy_from_user(&release, data, sizeof(release)))
			return -EFAULT;
		if (eeprom->lease != ctx || ctx->session != release.session_handle ||
		    ctx->device != release.dev_handle)
			return -ENOENT;
		camx_eeprom_drop_lease(eeprom);
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

#ifdef CONFIG_COMPAT
static long camx_eeprom_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return camx_eeprom_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static const struct v4l2_file_operations camx_eeprom_fops = {
	.owner = THIS_MODULE,
	.open = camx_eeprom_open,
	.release = camx_eeprom_close,
	.unlocked_ioctl = camx_eeprom_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camx_eeprom_compat_ioctl,
#endif
};

static void camx_eeprom_free(struct video_device *video)
{
	kfree(video_get_drvdata(video));
	video_device_release(video);
}

int camss_camx_eeprom_register(struct camss_camx *camx, struct v4l2_subdev *sd,
			      enum camx_sensor_slot slot, u8 addr)
{
	struct device_node *node = dev_of_node(sd->dev);
	bool front_module = slot == CAMX_FRONT_SLOT &&
			    of_property_match_string(node, "reg-names", "imx520-eeprom") >= 0;
	struct camss_camx_eeprom *eeprom;
	struct video_device *video;
	int ret;

	lockdep_assert_held(&camx->lock);
	if (slot == CAMX_MAIN_SLOT) {
		if (of_property_match_string(node, "reg-names", "eeprom") < 0)
			return 0;
	} else if (!front_module &&
		   (!IS_ENABLED(CONFIG_EEPROM_AT24) || !of_property_present(node, "nvmem"))) {
		return 0;
	}

	eeprom = kzalloc_obj(*eeprom);
	if (!eeprom)
		return -ENOMEM;
	video = video_device_alloc();
	if (!video) {
		kfree(eeprom);
		return -ENOMEM;
	}
	eeprom->camx = camx;
	eeprom->sd = sd;
	eeprom->video = video;
	eeprom->sensor = slot;
	eeprom->addr = addr;
	eeprom->front_module = front_module;
	strscpy(video->name, "cam-eeprom");
	video->dev_parent = sd->dev;
	video->fops = &camx_eeprom_fops;
	video->release = camx_eeprom_free;
	video_set_drvdata(video, eeprom);
	ret = camss_camx_register_devnode(camx, video, CAMX_EEPROM_ENTITY);
	if (ret)
		return ret;
	camx->eeproms[slot] = eeprom;

	return 0;
}

void camss_camx_eeprom_unregister(struct camss_camx *camx, enum camx_sensor_slot slot)
{
	struct camss_camx_eeprom *eeprom;

	scoped_guard(mutex, &camx->lock) {
		eeprom = camx->eeproms[slot];
		if (!eeprom)
			return;
		camx_eeprom_drop_lease(eeprom);
		camx->eeproms[slot] = NULL;
	}
	media_device_unregister_entity(&eeprom->video->entity);
	video_unregister_device(eeprom->video);
}
