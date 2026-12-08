// SPDX-License-Identifier: GPL-2.0-only
/* CamX access to the OnePlus 7 and 7 Pro sensors. */

#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pid.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/oneplus/sm8150.h>

#include <media/i2c/gc5035.h>
#include <media/i2c/imx471.h>
#include <media/i2c/imx481.h>
#include <media/i2c/imx586.h>
#include <media/i2c/s5k3m5.h>
#include <media/v4l2-ctrls.h>

#include <uapi/linux/qcom-cam-req-mgr.h>
#include <uapi/linux/qcom-cam-sensor.h>

#include "camss.h"
#include "camss-camx-priv.h"

#define CAMX_SENSOR_ENTITY	(MEDIA_ENT_F_OLD_BASE + 1)
#define ONEPLUS_CAM_EEPROM_MASTER	1
#define ONEPLUS_CAM_FRONT_EEPROM_ADDR	0x54
#define ONEPLUS_CAM_ULTRA_EEPROM_ADDR	0x50
#define ONEPLUS_CAM_ULTRA_VENDOR_REG	0x0000
#define ONEPLUS_CAM_MAIN_VENDOR_REG	0x0000
#define ONEPLUS_CAM_TELE_VENDOR_REG	0x1000
#define ONEPLUS_CAM_VENDOR_SEMCO	3
#define ONEPLUS_CAM_VENDOR_OFILM	6

struct camx_vendor_match {
	u16 reg;
	u16 id;
};

struct camx_sensor_type {
	enum camx_sensor_slot slot;
	const char *compatible;
	int (*acquire)(struct v4l2_subdev *sd);
	void (*release)(struct v4l2_subdev *sd);
	int (*identify)(struct v4l2_subdev *sd, u32 reg, u32 expected);
	int (*verify_vendor)(struct v4l2_subdev *sd, const struct camx_probe_info *probe);
	int (*configure)(struct v4l2_subdev *sd, enum camx_sensor_config config,
			 const u8 digest[SHA256_DIGEST_SIZE]);
	int (*configure_sequence)(struct v4l2_subdev *sd, enum camx_sensor_config config,
				  const struct camx_sensor_sequence *seq);
	bool (*mode_ready)(struct v4l2_subdev *sd);
	struct camx_sensor_pdaf (*pdaf)(struct v4l2_subdev *sd);
	int (*apply)(struct v4l2_subdev *sd, const struct camx_sensor_update *update);
	int (*set_stream)(struct v4l2_subdev *sd, bool enable);
	struct camx_vendor_match vendors[3];
	u16 yaw;
	u16 max_writes;
	bool byte_addr;
	u8 phy;
	u8 data_type;
	u8 eeprom_addr;
};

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
	const struct camx_sensor_type *type;
	enum camx_sensor_slot slot;
	struct camss_camx_sensor_file *lease;
	struct xarray pending;
	u64 probed_generation;
	u16 max_writes;
	u8 eeprom_addr;
	u8 pipeline_delay;
	bool ofilm;
};

#if IS_BUILTIN(CONFIG_VIDEO_S5K3M5) || IS_BUILTIN(CONFIG_VIDEO_IMX481)
static int camx_i2c_read_vendor(struct i2c_adapter *adapter, u16 addr, u16 reg,
				u32 expected)
{
	u8 address[2], vendor[2];
	struct i2c_msg msgs[] = {
		{ .addr = addr, .len = sizeof(address), .buf = address },
		{ .addr = addr, .flags = I2C_M_RD,
		  .len = sizeof(vendor), .buf = vendor },
	};
	int ret;

	put_unaligned_be16(reg, address);
	ret = i2c_transfer(adapter, msgs, ARRAY_SIZE(msgs));
	if (ret == ARRAY_SIZE(msgs))
		return get_unaligned_le16(vendor) == expected ? 0 : -ENODEV;

	return ret < 0 ? ret : -EIO;
}
#endif

#if IS_BUILTIN(CONFIG_VIDEO_S5K3M5)
static struct i2c_adapter *camx_eeprom_adapter(struct i2c_client *sensor)
{
	struct device_node *cci = dev_of_node(sensor->adapter->dev.parent);

	if (!of_device_is_compatible(cci, "qcom,sm8150-cci"))
		return NULL;

	for_each_available_child_of_node_scoped(cci, node) {
		u32 index;

		if (!of_property_read_u32(node, "reg", &index) && index == ONEPLUS_CAM_EEPROM_MASTER)
			return of_get_i2c_adapter_by_node(node);
	}

	return NULL;
}

static int camx_telephoto_vendor(struct v4l2_subdev *sd,
				 const struct camx_probe_info *probe)
{
	struct i2c_adapter *adapter = camx_eeprom_adapter(to_i2c_client(sd->dev));
	int ret;

	if (!adapter)
		return -ENODEV;

	/* This record shares the IMX586 module EEPROM on the same adapter. */
	ret = camx_i2c_read_vendor(adapter, IMX586_PRO_EEPROM_ADDR,
				   ONEPLUS_CAM_TELE_VENDOR_REG, probe->vendor_id);
	i2c_put_adapter(adapter);

	return ret;
}
#endif

#if IS_BUILTIN(CONFIG_VIDEO_IMX481)
static int camx_ultrawide_vendor(struct v4l2_subdev *sd,
				 const struct camx_probe_info *probe)
{
	struct i2c_adapter *adapter = to_i2c_client(sd->dev)->adapter;
	struct i2c_client *eeprom;
	u8 vendor[2];
	int ret;

	if (of_property_present(dev_of_node(sd->dev), "nvmem")) {
		ret = camss_camx_eeprom_read_nvmem(sd->dev, ONEPLUS_CAM_ULTRA_VENDOR_REG,
						 vendor, sizeof(vendor), 0);
		if (ret)
			return ret;
		return get_unaligned_le16(vendor) == probe->vendor_id ? 0 : -ENODEV;
	}

	eeprom = i2c_new_dummy_device(adapter, ONEPLUS_CAM_ULTRA_EEPROM_ADDR);
	if (IS_ERR(eeprom))
		return PTR_ERR(eeprom);

	ret = camx_i2c_read_vendor(adapter, eeprom->addr, ONEPLUS_CAM_ULTRA_VENDOR_REG,
				   probe->vendor_id);
	i2c_unregister_device(eeprom);

	return ret;
}
#endif

#if IS_BUILTIN(CONFIG_VIDEO_IMX586)
static int camx_main_vendor(struct v4l2_subdev *sd,
			    const struct camx_probe_info *probe)
{
	u8 vendor[2];
	int ret;

	ret = imx586_camx_read_otp(sd, (u16)probe->vendor_reg, vendor, sizeof(vendor));
	if (ret)
		return ret;
	if (get_unaligned_le16(vendor) != probe->vendor_id)
		return -ENODEV;

	/* The generic Semco entry excludes the second lens revision. */
	if (probe->vendor_id == ONEPLUS_CAM_VENDOR_SEMCO) {
		ret = imx586_camx_read_otp(sd, IMX586_OTP_LENS_ID, vendor, sizeof(vendor));
		if (ret)
			return ret;
		if (get_unaligned_le16(vendor) == IMX586_OTP_SEMCO_SECOND_LENS)
			return -ENODEV;
	}

	return 0;
}
#endif

static const struct camx_sensor_type camx_sensor_types[] = {
#if IS_BUILTIN(CONFIG_VIDEO_GC5035)
	{
		.slot = CAMX_DEPTH_SLOT,
		.compatible = "galaxycore,gc5035",
		.acquire = gc5035_camx_acquire,
		.release = gc5035_camx_release,
		.identify = gc5035_camx_identify,
		.configure_sequence = gc5035_camx_configure,
		.mode_ready = gc5035_camx_mode_ready,
		.apply = gc5035_camx_apply,
		.set_stream = gc5035_camx_set_stream,
		.yaw = 180,
		.max_writes = GC5035_MAX_WRITES,
		.byte_addr = true,
		.phy = 0,
		.data_type = 1,
		.eeprom_addr = 0x50,
	},
#endif
#if IS_BUILTIN(CONFIG_VIDEO_IMX586)
	{
		.slot = CAMX_MAIN_SLOT,
		.compatible = "oneplus,op7-pro-imx586",
		.acquire = imx586_camx_acquire,
		.release = imx586_camx_release,
		.identify = imx586_camx_identify,
		.verify_vendor = camx_main_vendor,
		.configure = imx586_camx_configure,
		.mode_ready = imx586_camx_mode_ready,
		.pdaf = imx586_camx_pdaf,
		.apply = imx586_camx_apply,
		.set_stream = imx586_camx_set_stream,
		.vendors = {
			{ ONEPLUS_CAM_MAIN_VENDOR_REG, ONEPLUS_CAM_VENDOR_SEMCO },
			{ ONEPLUS_CAM_MAIN_VENDOR_REG, ONEPLUS_CAM_VENDOR_OFILM },
			{ IMX586_OTP_LENS_ID, IMX586_OTP_SEMCO_SECOND_LENS },
		},
		.yaw = 180,
		.phy = 1,
		.data_type = 2,
		.eeprom_addr = IMX586_PRO_EEPROM_ADDR,
	},
#endif
#if IS_BUILTIN(CONFIG_VIDEO_S5K3M5)
	{
		.slot = CAMX_TELEPHOTO_SLOT,
		.compatible = "oneplus,op7-pro-s5k3m5",
		.acquire = s5k3m5_camx_acquire,
		.release = s5k3m5_camx_release,
		.identify = s5k3m5_camx_identify,
		.verify_vendor = camx_telephoto_vendor,
		.configure = s5k3m5_camx_configure,
		.mode_ready = s5k3m5_camx_mode_ready,
		.pdaf = s5k3m5_camx_pdaf,
		.apply = s5k3m5_camx_apply,
		.set_stream = s5k3m5_camx_set_stream,
		.vendors = {
			{ ONEPLUS_CAM_TELE_VENDOR_REG, ONEPLUS_CAM_VENDOR_SEMCO },
			{ ONEPLUS_CAM_TELE_VENDOR_REG, ONEPLUS_CAM_VENDOR_OFILM },
		},
		.yaw = 180,
		.phy = 0,
		.data_type = 2,
		.eeprom_addr = IMX586_PRO_EEPROM_ADDR,
	},
#endif
#if IS_BUILTIN(CONFIG_VIDEO_IMX471)
	{
		.slot = CAMX_FRONT_SLOT,
		.compatible = "oneplus,op7-pro-imx471",
		.acquire = imx471_camx_acquire,
		.release = imx471_camx_release,
		.identify = imx471_camx_identify,
		.configure = imx471_camx_configure,
		.configure_sequence = imx520_camx_configure,
		.mode_ready = imx471_camx_mode_ready,
		.apply = imx471_camx_apply,
		.set_stream = imx471_camx_set_stream,
		.phy = 2,
		.data_type = 1,
		.eeprom_addr = ONEPLUS_CAM_FRONT_EEPROM_ADDR,
	},
#endif
#if IS_BUILTIN(CONFIG_VIDEO_IMX481)
	{
		.slot = CAMX_ULTRAWIDE_SLOT,
		.compatible = "oneplus,op7-pro-imx481",
		.acquire = imx481_camx_acquire,
		.release = imx481_camx_release,
		.identify = imx481_camx_identify,
		.verify_vendor = camx_ultrawide_vendor,
		.configure = imx481_camx_configure,
		.mode_ready = imx481_camx_mode_ready,
		.apply = imx481_camx_apply,
		.set_stream = imx481_camx_set_stream,
		.vendors = {
			{ ONEPLUS_CAM_ULTRA_VENDOR_REG, ONEPLUS_CAM_VENDOR_SEMCO },
			{ ONEPLUS_CAM_ULTRA_VENDOR_REG, ONEPLUS_CAM_VENDOR_OFILM },
		},
		.phy = 3,
		.data_type = 2,
		.eeprom_addr = ONEPLUS_CAM_ULTRA_EEPROM_ADDR,
	},
#endif
};

static bool camx_valid_vendor(const struct camss_camx_sensor *sensor,
			      const struct camx_probe_info *probe)
{
	const struct camx_sensor_type *type = sensor->type;
	unsigned int i;

	if (probe->vendor_addr != sensor->eeprom_addr << 1)
		return false;
	if (!type->verify_vendor)
		return !probe->vendor_reg && !probe->vendor_id;
	if (sensor->slot == CAMX_MAIN_SLOT &&
	    sensor->eeprom_addr == IMX586_OP7_EEPROM_ADDR &&
	    probe->vendor_id != ONEPLUS_CAM_VENDOR_SEMCO)
		return false;

	for (i = 0; i < ARRAY_SIZE(type->vendors); i++) {
		const struct camx_vendor_match *vendor = &type->vendors[i];
		u32 pair = (u32)(vendor->reg + 1) << 16 | vendor->reg;

		if (vendor->id && pair == probe->vendor_reg &&
		    vendor->id == probe->vendor_id)
			return true;
	}

	return false;
}

static int camx_probe_sensor(struct camss_camx_sensor *sensor,
			     struct camss_camx_file *owner,
			     const struct cam_control *ctl)
{
	struct i2c_client *client = to_i2c_client(sensor->sd->dev);
	const struct camx_sensor_type *type = sensor->type;
	struct camx_probe_info probe;
	u32 handle = ctl->handle;
	unsigned int attempts = 3;
	int ret;

	if (ctl->handle_type != CAM_HANDLE_MEM_HANDLE || ctl->size != sizeof(u64) ||
	    (ctl->handle != handle && ctl->handle != (u64)(s64)(s32)handle))
		return -EINVAL;

	ret = camss_camx_parse_probe(owner->mem, handle, client->addr, sensor->slot,
				     type->byte_addr, type->data_type, &probe);
	if (ret)
		return ret;
	if (!camx_valid_vendor(sensor, &probe))
		return -EOPNOTSUPP;

	for (;;) {
		ret = type->acquire(sensor->sd);
		if (ret)
			return ret;

		ret = type->identify(sensor->sd, probe.chip_reg, probe.chip_id);
		if (!ret && type->verify_vendor)
			ret = type->verify_vendor(sensor->sd, &probe);
		type->release(sensor->sd);

		/* Allow the module to discharge after a CCI queue timeout. */
		if (ret != -ETIMEDOUT || !--attempts)
			break;
		msleep(20);
	}

	if (!ret) {
		sensor->probed_generation = owner->generation;
		sensor->pipeline_delay = probe.pipeline_delay;
		sensor->ofilm = probe.vendor_id == ONEPLUS_CAM_VENDOR_OFILM;
	}

	return ret;
}

int camss_camx_sensor_is_ofilm(struct camss_camx *camx, enum camx_sensor_slot slot, bool *ofilm)
{
	struct camss_camx_sensor *sensor = camx->sensors[slot];

	lockdep_assert_held(&camx->lock);
	if (!sensor || !camx->owner || sensor->probed_generation != camx->owner->generation)
		return -ENODEV;
	*ofilm = sensor->ofilm;
	return 0;
}

static int camx_sensor_query(struct camss_camx_sensor *sensor, void __user *arg,
			     u32 size)
{
	struct v4l2_ctrl *rotation = v4l2_ctrl_find(sensor->sd->ctrl_handler,
						    V4L2_CID_CAMERA_SENSOR_ROTATION);
	struct cam_sensor_query_cap caps = {
		.slot_info = sensor->slot,
		.pos_yaw = sensor->type->yaw,
		.actuator_slot_id = camss_camx_actuator_slot(sensor->camx, sensor->slot),
		.eeprom_slot_id = camss_camx_eeprom_slot(sensor->camx, sensor->slot),
		.ois_slot_id = camss_camx_ois_slot(sensor->camx, sensor->slot),
		.csiphy_slot_id = sensor->type->phy,
		.ir_led_slot_id = U32_MAX,
	};

	if (size != sizeof(caps))
		return -EINVAL;
	if (!rotation)
		return -ENODEV;

	caps.pos_roll = v4l2_ctrl_g_ctrl(rotation);
	caps.flash_slot_id = camss_camx_flash_sensor_slot(sensor->camx, caps.slot_info);

	return copy_to_user(arg, &caps, sizeof(caps)) ? -EFAULT : 0;
}

static struct camss_camx_sensor *
camx_sensor_by_device(struct camss_camx *camx, s32 device)
{
	lockdep_assert_held(&camx->lock);
	for (unsigned int i = 0; i < ARRAY_SIZE(camx->sensors); i++) {
		struct camss_camx_sensor *sensor = camx->sensors[i];

		if (sensor && sensor->lease && sensor->lease->device == device)
			return sensor;
	}

	return NULL;
}

struct camx_sensor_pending {
	unsigned int count;
	u8 num_transitions;
	u8 transition_digest[CAMX_SENSOR_MAX_TRANSITIONS][SHA256_DIGEST_SIZE];
	struct camx_sensor_write writes[] __counted_by(count);
};

static void *camx_sensor_pop(struct xarray *xa, unsigned long index)
{
	XA_STATE(xas, xa, index);
	void *entry;

	xa_lock(xa);
	entry = xas_store(&xas, NULL);
	xa_unlock(xa);

	return entry;
}

static int camx_sensor_apply(struct camss_camx *camx, s32 device, u64 request_id)
{
	struct camss_camx_sensor *sensor = camx_sensor_by_device(camx, device);
	struct camx_sensor_update update = {};
	struct camx_sensor_pending *pending;
	void *entry;

	if (!sensor)
		return -ENODEV;
	entry = camx_sensor_pop(&sensor->pending, request_id);
	if (!entry)
		return -ENOENT;
	if (xa_is_zero(entry))
		return 0;

	pending = entry;
	update.count = pending->count;
	update.num_transitions = pending->num_transitions;
	memcpy(update.transition_digest, pending->transition_digest,
	       pending->num_transitions * sizeof(update.transition_digest[0]));
	memcpy(update.writes, pending->writes,
	       pending->count * sizeof(update.writes[0]));
	kfree(pending);

	return sensor->type->apply(sensor->sd, &update);
}

static void camx_sensor_cancel(struct camss_camx *camx, s32 device, u64 request_id)
{
	struct camss_camx_sensor *sensor = camx_sensor_by_device(camx, device);
	struct camx_sensor_pending *pending;
	unsigned long index;

	if (!sensor)
		return;
	if (request_id) {
		kfree(xa_erase(&sensor->pending, request_id));
		return;
	}

	xa_for_each(&sensor->pending, index, pending)
		kfree(pending);
	xa_destroy(&sensor->pending);
}

static const struct camss_camx_timing_ops camx_sensor_timing_ops = {
	.apply = camx_sensor_apply,
	.cancel = camx_sensor_cancel,
};

static int camx_sensor_acquire(struct camss_camx_sensor *sensor,
			       struct camss_camx_sensor_file *ctx,
			       struct camss_camx_file *owner, void __user *arg, u32 size)
{
	struct camss_camx *camx = sensor->camx;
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
	for (unsigned int i = 0; i < camx->num_ifes; i++)
		if (camx->ifes[i].sensor == sensor->sd &&
		    camx->ifes[i].session != acquire.session_handle)
			return -EBUSY;

	handle = camss_camx_handle_alloc(owner, CAMX_DEVICE_HANDLE, acquire.session_handle);
	if (handle < 0)
		return handle;
	ret = sensor->type->acquire(sensor->sd);
	if (ret)
		goto drop;

	acquire.device_handle = handle;
	if (copy_to_user(arg, &acquire, sizeof(acquire))) {
		sensor->type->release(sensor->sd);
		ret = -EFAULT;
		goto drop;
	}
	ctx->session = acquire.session_handle;
	ctx->device = handle;
	sensor->lease = ctx;
	camss_camx_handle_timing(owner, handle, sensor->pipeline_delay, &camx_sensor_timing_ops);

	return 0;

drop:
	camss_camx_handle_drop(owner, handle);

	return ret;
}

static void camx_sensor_drop_lease(struct camss_camx_sensor *sensor)
{
	struct camss_camx *camx = sensor->camx;

	lockdep_assert_held(&camx->lock);
	camss_camx_ife_disconnect_sensor(camx, sensor->sd);
	if (!sensor->lease)
		return;

	sensor->type->release(sensor->sd);
	camss_camx_handle_drop(camx->owner, sensor->lease->device);
	sensor->lease = NULL;
}

void camss_camx_sensors_release(struct camss_camx *camx)
{
	unsigned int i;

	lockdep_assert_held(&camx->lock);
	for (i = 0; i < ARRAY_SIZE(camx->sensors); i++)
		if (camx->sensors[i])
			camx_sensor_drop_lease(camx->sensors[i]);
}

static struct camss_camx_sensor *camx_sensor_by_phy(struct camss_camx *camx, u8 phy)
{
	unsigned int i;

	lockdep_assert_held(&camx->lock);
	for (i = 0; i < ARRAY_SIZE(camx->sensors); i++) {
		struct camss_camx_sensor *sensor = camx->sensors[i];

		if (sensor && sensor->type->phy == phy)
			return sensor;
	}

	return NULL;
}

struct v4l2_subdev *camss_camx_sensor_for_route(struct camss_camx *camx, s32 session, u8 phy)
{
	struct camss_camx_sensor *sensor = camx_sensor_by_phy(camx, phy);

	if (!sensor || sensor->probed_generation != camx->owner->generation ||
	    (sensor->lease && sensor->lease->session != session))
		return NULL;

	return sensor->sd;
}

bool camss_camx_sensor_mode_ready(struct camss_camx *camx, s32 session, u8 phy)
{
	struct camss_camx_sensor *sensor = camx_sensor_by_phy(camx, phy);

	return sensor && sensor->lease && sensor->lease->session == session &&
	       sensor->type->mode_ready(sensor->sd);
}

struct camx_sensor_pdaf camss_camx_sensor_pdaf(struct camss_camx *camx, s32 session, u8 phy)
{
	struct camss_camx_sensor *sensor = camx_sensor_by_phy(camx, phy);

	if (!sensor || !sensor->lease || sensor->lease->session != session || !sensor->type->pdaf)
		return (struct camx_sensor_pdaf) {};

	return sensor->type->pdaf(sensor->sd);
}

static bool camx_sensor_owns_lease(const struct camss_camx_sensor *sensor,
				   const struct camss_camx_sensor_file *ctx,
				   s32 session, s32 device)
{
	return sensor->lease == ctx && ctx->session == session && ctx->device == device;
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
	if (!camx_sensor_owns_lease(sensor, ctx, release.session_handle, release.dev_handle))
		return -ENOENT;

	camx_sensor_drop_lease(sensor);

	return 0;
}

static int camx_sensor_configure(struct camss_camx_sensor *sensor,
				 struct camss_camx_sensor_file *ctx,
				 struct cam_crm_memory *mem, void __user *arg, u32 size)
{
	struct cam_config_dev_cmd config;
	struct camx_sensor_settings settings = { .byte_addr = sensor->type->byte_addr };
	struct camx_sensor_sequence *seq __free(kfree) = NULL;
	u16 addr = to_i2c_client(sensor->sd->dev)->addr;
	int ret;

	if (size != sizeof(config))
		return -EINVAL;
	if (copy_from_user(&config, arg, sizeof(config)))
		return -EFAULT;
	if (!camx_sensor_owns_lease(sensor, ctx, config.session_handle, config.dev_handle))
		return -ENOENT;
	if (sensor->max_writes && sensor->type->configure_sequence) {
		u16 n = sensor->max_writes;

		seq = kzalloc_flex(*seq, writes, n, GFP_KERNEL_ACCOUNT);
		if (!seq)
			return -ENOMEM;
		seq->capacity = n;
		settings.sequence = seq;
	} else if (!sensor->type->configure) {
		return -EOPNOTSUPP;
	}

	ret = camss_camx_parse_sensor_config(mem, &config, addr, &settings);
	if (ret)
		return ret;

	if (settings.request_id) {
		struct camx_sensor_pending *pending = NULL;
		enum camss_camx_frame_timing timing = CAMX_FRAME_TIMING_NORMAL;
		void *entry = XA_ZERO_ENTRY;

		if (settings.request_id > ULONG_MAX)
			return -EINVAL;
		if (settings.operation == CAMX_SENSOR_CONFIG_UPDATE) {
			pending = kmalloc(struct_size(pending, writes, settings.update.count),
					  GFP_KERNEL_ACCOUNT);
			if (!pending)
				return -ENOMEM;
			pending->count = settings.update.count;
			pending->num_transitions = settings.update.num_transitions;
			memcpy(pending->transition_digest, settings.update.transition_digest,
			       pending->num_transitions * sizeof(pending->transition_digest[0]));
			memcpy(pending->writes, settings.update.writes,
			       pending->count * sizeof(pending->writes[0]));
			entry = pending;
		} else if (settings.operation == CAMX_SENSOR_CONFIG_NOP) {
			timing = CAMX_FRAME_TIMING_SENSOR_NOP;
		}
		ret = xa_insert(&sensor->pending, settings.request_id, entry, GFP_KERNEL_ACCOUNT);
		if (ret) {
			kfree(pending);
			return ret == -EBUSY ? -EALREADY : ret;
		}
		ret = camss_camx_stage_device_request(sensor->camx, ctx->device,
						     settings.request_id, timing);
		if (ret)
			kfree(xa_erase(&sensor->pending, settings.request_id));
		return ret;
	}
	if (settings.operation == CAMX_SENSOR_CONFIG_UPDATE)
		return sensor->type->apply(sensor->sd, &settings.update);
	if (settings.operation == CAMX_SENSOR_CONFIG_INIT ||
	    settings.operation == CAMX_SENSOR_CONFIG_MODE) {
		struct camss_camx *camx = sensor->camx;

		for (unsigned int i = 0; i < camx->num_ifes; i++)
			if (camx->ifes[i].sensor == sensor->sd &&
			    camx->ifes[i].state == CAMX_IFE_STREAMING)
				return -EBUSY;
	}

	if (seq)
		return sensor->type->configure_sequence(sensor->sd, settings.operation, seq);

	return sensor->type->configure(sensor->sd, settings.operation, settings.digest);
}

static int camx_sensor_set_stream(struct camss_camx_sensor *sensor,
				  struct camss_camx_sensor_file *ctx,
				  void __user *arg, u32 size, bool enable)
{
	struct cam_start_stop_dev_cmd stream;

	if (size != sizeof(stream))
		return -EINVAL;
	if (copy_from_user(&stream, arg, sizeof(stream)))
		return -EFAULT;
	if (!camx_sensor_owns_lease(sensor, ctx, stream.session_handle, stream.dev_handle))
		return -ENOENT;
	if (!sensor->type->set_stream)
		return -EOPNOTSUPP;

	return sensor->type->set_stream(sensor->sd, enable);
}

static int camx_sensor_open(struct file *file)
{
	struct video_device *video = video_devdata(file);
	struct camss_camx_sensor *sensor = video_get_drvdata(video);
	struct camss_camx *camx = sensor->camx;
	struct camss_camx_sensor_file *ctx;

	guard(mutex)(&camx->lock);
	if (camx->sensors[sensor->slot] != sensor || !camx->online)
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
			camx_sensor_drop_lease(sensor);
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
		return camss_camx_event_ioctl(file, cmd, arg);
	if (copy_from_user(&ctl, (void __user *)arg, sizeof(ctl)))
		return -EFAULT;
	if (!ctl.handle || ctl.reserved)
		return -EINVAL;

	guard(mutex)(&camx->lock);
	if (camx->sensors[sensor->slot] != sensor || !camx->online)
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
	case CAM_CONFIG_DEV:
		return camx_sensor_configure(sensor, ctx, owner->mem, data, ctl.size);
	case CAM_START_DEV:
	case CAM_STOP_DEV:
		return camx_sensor_set_stream(sensor, ctx, data, ctl.size,
					      ctl.op_code == CAM_START_DEV);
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
	.poll = camss_camx_poll,
	.unlocked_ioctl = camx_sensor_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = camx_sensor_compat_ioctl,
#endif
};

static void camx_sensor_free(struct video_device *video)
{
	struct camss_camx_sensor *sensor = video_get_drvdata(video);

	xa_destroy(&sensor->pending);
	kfree(sensor);
	video_device_release(video);
}

static int camx_sensor_register(struct camss_camx *camx, struct v4l2_subdev *sd,
				const struct camx_sensor_type *type)
{
	enum camx_sensor_slot slot = type->slot;
	struct camss_camx_sensor *sensor;
	struct video_device *video;
	int ret;

	guard(mutex)(&camx->lock);
	if (camx->sensors[slot])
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
	sensor->slot = slot;
	sensor->type = type;
	sensor->max_writes = type->max_writes;
	sensor->eeprom_addr = type->eeprom_addr;
	if (slot == CAMX_MAIN_SLOT &&
	    of_device_is_compatible(dev_of_node(sd->dev), IMX586_OP7_COMPATIBLE))
		sensor->eeprom_addr = IMX586_OP7_EEPROM_ADDR;
	if (IS_BUILTIN(CONFIG_VIDEO_IMX471) && slot == CAMX_FRONT_SLOT) {
		if (imx471_camx_is_imx520(sd)) {
			sensor->eeprom_addr = IMX520_OP7_EEPROM_ADDR;
			sensor->max_writes = IMX520_MAX_WRITES;
		} else if (oneplus_op7_machine()) {
			sensor->eeprom_addr = IMX471_OP7_EEPROM_ADDR;
		}
	}
	xa_init(&sensor->pending);
	strscpy(video->name, sd->name);
	video->dev_parent = sd->dev;
	video->fops = &camx_sensor_fops;
	video->release = camx_sensor_free;
	video_set_drvdata(video, sensor);
	ret = camss_camx_register_devnode(camx, video, CAMX_SENSOR_ENTITY);
	if (ret)
		return ret;
	camx->sensors[slot] = sensor;
	ret = camss_camx_eeprom_register(camx, sd, slot, sensor->eeprom_addr);
	if (ret)
		dev_warn(sd->dev, "CamX EEPROM unavailable: %pe\n", ERR_PTR(ret));

	return 0;
}

void camss_camx_bind_sensor(struct camss *camss, struct v4l2_subdev *sd, u8 phy)
{
	struct device_node *node;
	unsigned int i;
	int ret;

	if (!camss->camx || !sd->dev)
		return;
	node = dev_of_node(sd->dev);
	for (i = 0; i < ARRAY_SIZE(camx_sensor_types); i++) {
		const struct camx_sensor_type *type = &camx_sensor_types[i];

		if (phy != type->phy)
			continue;
		if (!of_device_is_compatible(node, type->compatible) &&
		    !(type->slot == CAMX_MAIN_SLOT &&
		      of_device_is_compatible(node, IMX586_OP7_COMPATIBLE)))
			continue;

		ret = camx_sensor_register(camss->camx, sd, type);
		if (ret)
			dev_warn(sd->dev, "CamX sensor unavailable: %pe\n", ERR_PTR(ret));
		return;
	}
}

void camss_camx_unbind_sensor(struct camss *camss, struct v4l2_subdev *sd)
{
	struct camss_camx *camx = camss->camx;
	unsigned int i;

	if (!camx)
		return;

	for (i = 0; i < ARRAY_SIZE(camx->sensors); i++) {
		struct camss_camx_sensor *sensor;

		scoped_guard(mutex, &camx->lock) {
			sensor = camx->sensors[i];
			if (sensor && (!sd || sensor->sd == sd)) {
				camss_camx_actuator_release_slot(camx, i);
				camss_camx_ois_release_slot(camx, i);
				camx_sensor_drop_lease(sensor);
				camx->sensors[i] = NULL;
			} else {
				sensor = NULL;
			}
		}
		if (!sensor)
			continue;

		camss_camx_eeprom_unregister(camx, i);
		media_device_unregister_entity(&sensor->video->entity);
		video_unregister_device(sensor->video);
	}
}
