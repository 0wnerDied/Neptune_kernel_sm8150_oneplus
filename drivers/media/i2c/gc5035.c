// SPDX-License-Identifier: GPL-2.0-only
/* GalaxyCore GC5035 rear depth module on the OnePlus 7. */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/i2c/gc5035.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>

#define GC5035_CHIP_ID		0x5035
#define GC5035_REG_ID		CCI_REG16(0xf0)
#define GC5035_REG_PAGE		CCI_REG8(0xfe)
#define GC5035_REG_MODE		CCI_REG8(0x3e)
#define GC5035_MODE_STANDBY	0x01
#define GC5035_XCLK		24000000
#define GC5035_VANA_UV		3300000
#define GC5035_CODE		MEDIA_BUS_FMT_SRGGB10_1X10

enum gc5035_supply {
	GC5035_VIF,
	GC5035_VDIG,
	GC5035_VANA,
	GC5035_NUM_SUPPLIES,
};

struct gc5035 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler controls;
	struct v4l2_mbus_config_mipi_csi2 bus;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset;
	struct gpio_desc *gate[GC5035_NUM_SUPPLIES];
	struct regulator_bulk_data supplies[GC5035_NUM_SUPPLIES];

	enum camx_sensor_state state;
	struct cci_reg_sequence stream_on[13];
	u8 stream_commands;
};

static const s64 gc5035_link_freq[] = { 526000000 };

static const struct camx_sensor_mode gc5035_mode = {
	.width = 2592,
	.height = 1944,
	.crop = { 0, 0, 2592, 1944 },
	.hts = 2920,
	.vts = 1996,
	.vts_min = 1996,
	.pixel_rate = 175200000,
};

/* SHA-256 of normalized gcoreinc_gc5035 commands, including bank selects. */
static const u8 gc5035_digests[][SHA256_DIGEST_SIZE] = {
	[CAMX_SENSOR_CONFIG_INIT] = {
		0x13, 0x13, 0xc0, 0x4a, 0xf3, 0x5b, 0x8c, 0x2c,
		0x2c, 0x43, 0x00, 0x7c, 0x29, 0xcb, 0xf9, 0x8a,
		0x35, 0x5c, 0xc7, 0x8e, 0xd6, 0x15, 0x80, 0xf7,
		0x30, 0x97, 0x77, 0x8c, 0xb7, 0xa1, 0x4c, 0x74,
	},
	[CAMX_SENSOR_CONFIG_MODE] = {
		0x5c, 0x38, 0x0e, 0x69, 0x62, 0x99, 0x63, 0x6b,
		0x01, 0x16, 0xfc, 0x5c, 0xd0, 0xb3, 0x34, 0xf5,
		0x59, 0xaf, 0x68, 0x93, 0x63, 0x64, 0x75, 0xce,
		0xf4, 0x9f, 0xe1, 0x81, 0x12, 0x21, 0x83, 0x03,
	},
	[CAMX_SENSOR_CONFIG_STREAM_ON] = {
		0x92, 0xf6, 0x09, 0x33, 0x52, 0x2c, 0x98, 0xe9,
		0xf1, 0x78, 0x43, 0xde, 0x00, 0x26, 0xe7, 0x72,
		0xc8, 0x0f, 0xf7, 0x01, 0x3d, 0xf9, 0x6e, 0xc8,
		0xb1, 0x8e, 0xf5, 0x50, 0x63, 0xbb, 0x6f, 0xb6,
	},
	[CAMX_SENSOR_CONFIG_STREAM_OFF] = {
		0xd3, 0x72, 0xb3, 0xa1, 0xd9, 0xf7, 0xb8, 0x4a,
		0xb1, 0xdf, 0x94, 0xe8, 0xd7, 0x1a, 0x7c, 0x07,
		0xfe, 0xe3, 0xf0, 0xce, 0xec, 0x14, 0xc9, 0x1b,
		0x12, 0x0c, 0xd8, 0xad, 0x60, 0x57, 0xdd, 0xb8,
	},
};

static inline struct gc5035 *to_gc5035(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc5035, sd);
}

static void gc5035_shutdown(struct gc5035 *sensor, unsigned int enabled)
{
	struct device *dev = sensor->sd.dev;
	int ret;

	ret = gpiod_set_value_cansleep(sensor->reset, 1);
	if (ret)
		dev_err(dev, "failed to assert reset: %d\n", ret);
	fsleep(USEC_PER_MSEC);
	clk_disable_unprepare(sensor->xclk);
	fsleep(USEC_PER_MSEC);

	while (enabled) {
		struct regulator_bulk_data *rail = &sensor->supplies[--enabled];

		ret = gpiod_set_value_cansleep(sensor->gate[enabled], 0);
		if (ret)
			dev_err(dev, "failed to close %s gate: %d\n", rail->supply, ret);
		ret = regulator_disable(rail->consumer);
		if (ret)
			dev_err(dev, "failed to disable %s: %d\n", rail->supply, ret);
	}
	regulator_set_voltage(sensor->supplies[GC5035_VANA].consumer, 0, INT_MAX);
}

static int gc5035_power_off(struct device *dev)
{
	gc5035_shutdown(to_gc5035(dev_get_drvdata(dev)), GC5035_NUM_SUPPLIES);
	return 0;
}

static int gc5035_power_on(struct device *dev)
{
	struct gc5035 *sensor = to_gc5035(dev_get_drvdata(dev));
	struct regulator *vana = sensor->supplies[GC5035_VANA].consumer;
	unsigned int enabled = 0;
	int ret;

	ret = regulator_set_voltage(vana, GC5035_VANA_UV, GC5035_VANA_UV);
	if (ret)
		return ret;
	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		regulator_set_voltage(vana, 0, INT_MAX);
		return ret;
	}
	fsleep(USEC_PER_MSEC);

	/* The module needs MCLK before VIF, VDIG and VANA, in that order. */
	while (enabled < GC5035_NUM_SUPPLIES) {
		ret = regulator_enable(sensor->supplies[enabled].consumer);
		if (ret)
			goto shutdown;
		ret = gpiod_set_value_cansleep(sensor->gate[enabled], 1);
		enabled++;
		if (ret)
			goto shutdown;
		fsleep(USEC_PER_MSEC);
	}
	ret = gpiod_set_value_cansleep(sensor->reset, 0);
	if (ret)
		goto shutdown;
	fsleep(USEC_PER_MSEC);
	return 0;

shutdown:
	gc5035_shutdown(sensor, enabled);
	return ret;
}

int gc5035_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected)
{
	struct gc5035 *sensor = to_gc5035(sd);
	u64 id;
	int ret;

	if (reg != CCI_REG_ADDR(GC5035_REG_ID) || expected != GC5035_CHIP_ID)
		return -ENODEV;
	ret = cci_read(sensor->regmap, GC5035_REG_ID, &id, NULL);
	if (ret)
		return ret;
	return id == GC5035_CHIP_ID ? 0 : -ENODEV;
}

int gc5035_camx_acquire(struct v4l2_subdev *sd)
{
	struct gc5035 *sensor = to_gc5035(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->state != CAMX_SENSOR_IDLE || v4l2_subdev_is_streaming(sd))
		return -EBUSY;
	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret)
		return ret;
	sensor->state = CAMX_SENSOR_LEASED;
	return 0;
}

static int gc5035_standby(struct gc5035 *sensor)
{
	int ret = 0;

	cci_write(sensor->regmap, GC5035_REG_PAGE, 0, &ret);
	cci_write(sensor->regmap, GC5035_REG_MODE, GC5035_MODE_STANDBY, &ret);
	return ret;
}

void gc5035_camx_release(struct v4l2_subdev *sd)
{
	struct gc5035 *sensor = to_gc5035(sd);

	guard(mutex)(sd->state_lock);
	if (sensor->state == CAMX_SENSOR_STREAMING && gc5035_standby(sensor))
		dev_warn(sd->dev, "failed to stop camera stream\n");
	sensor->stream_commands = 0;
	sensor->state = CAMX_SENSOR_IDLE;
	pm_runtime_put_sync_suspend(sd->dev);
}

bool gc5035_camx_mode_ready(struct v4l2_subdev *sd)
{
	guard(mutex)(sd->state_lock);
	return to_gc5035(sd)->state >= CAMX_SENSOR_CONFIGURED;
}

int gc5035_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			  const struct camx_sensor_sequence *seq)
{
	struct gc5035 *sensor = to_gc5035(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->state == CAMX_SENSOR_IDLE)
		return -EACCES;
	if (sensor->state == CAMX_SENSOR_STREAMING)
		return -EBUSY;

	switch (config) {
	case CAMX_SENSOR_CONFIG_INIT:
	case CAMX_SENSOR_CONFIG_MODE:
		if (config == CAMX_SENSOR_CONFIG_MODE && sensor->state < CAMX_SENSOR_INITIALIZED)
			return -EPIPE;
		sensor->state = CAMX_SENSOR_LEASED;
		ret = camx_sensor_write_sequence(sensor->regmap, seq, gc5035_digests[config]);
		if (ret)
			return ret;
		sensor->state = config == CAMX_SENSOR_CONFIG_INIT ?
				CAMX_SENSOR_INITIALIZED : CAMX_SENSOR_CONFIGURED;
		return 0;
	case CAMX_SENSOR_CONFIG_STREAM_ON:
	case CAMX_SENSOR_CONFIG_STREAM_OFF:
		if (!camx_sensor_sequence_matches(seq, gc5035_digests[config]))
			return -EOPNOTSUPP;
		if (config == CAMX_SENSOR_CONFIG_STREAM_ON) {
			if (seq->count != ARRAY_SIZE(sensor->stream_on))
				return -EINVAL;
			for (unsigned int i = 0; i < seq->count; i++) {
				const struct camx_sensor_write *w = &seq->writes[i];

				sensor->stream_on[i].reg = CCI_REG8(be16_to_cpu(w->addr));
				sensor->stream_on[i].val = be16_to_cpu(w->value);
			}
		}
		sensor->stream_commands |= BIT(config);
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

int gc5035_camx_set_stream(struct v4l2_subdev *sd, bool enable)
{
	const u8 ready = BIT(CAMX_SENSOR_CONFIG_STREAM_ON) | BIT(CAMX_SENSOR_CONFIG_STREAM_OFF);
	struct gc5035 *sensor = to_gc5035(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (enable) {
		if (sensor->state != CAMX_SENSOR_CONFIGURED || sensor->stream_commands != ready)
			return -EINVAL;
		ret = cci_multi_reg_write(sensor->regmap, sensor->stream_on,
					  ARRAY_SIZE(sensor->stream_on), NULL);
		if (ret && gc5035_standby(sensor))
			sensor->state = CAMX_SENSOR_STREAMING;
	} else {
		if (sensor->state != CAMX_SENSOR_STREAMING)
			return -EINVAL;
		ret = gc5035_standby(sensor);
	}
	if (!ret)
		sensor->state = enable ? CAMX_SENSOR_STREAMING : CAMX_SENSOR_CONFIGURED;
	return ret;
}

/* Exposure settings are confined to page zero, between two page selects. */
static bool gc5035_exposure_valid(const struct camx_sensor_update *update)
{
	const struct camx_sensor_write *w = update->writes;
	unsigned int i;

	if (update->num_transitions || update->count < 3 ||
	    update->count > CAMX_SENSOR_MAX_UPDATE ||
	    be16_to_cpu(w[0].addr) != CCI_REG_ADDR(GC5035_REG_PAGE) ||
	    be16_to_cpu(w[update->count - 1].addr) != CCI_REG_ADDR(GC5035_REG_PAGE))
		return false;

	for (i = 0; i < update->count; i++) {
		u16 value = be16_to_cpu(w[i].value);

		if (w[i].value_size != 1 || w[i].delay_us || value > U8_MAX)
			return false;
		switch (be16_to_cpu(w[i].addr)) {
		case 0xfe:
			if (value)
				return false;
			break;
		case 0x03:
		case 0x41:
			if (value > 0x3f)
				return false;
			break;
		case 0x04:
		case 0x42:
		case 0xb1:
		case 0xb2:
		case 0xb6:
			break;
		default:
			return false;
		}
	}
	return true;
}

int gc5035_camx_apply(struct v4l2_subdev *sd, const struct camx_sensor_update *update)
{
	struct gc5035 *sensor = to_gc5035(sd);
	int ret = 0;

	guard(mutex)(sd->state_lock);
	if (sensor->state < CAMX_SENSOR_CONFIGURED)
		return -EPIPE;
	if (!gc5035_exposure_valid(update))
		return -EINVAL;

	for (unsigned int i = 0; i < update->count; i++) {
		const struct camx_sensor_write *w = &update->writes[i];

		cci_write(sensor->regmap, CCI_REG8(be16_to_cpu(w->addr)),
			  be16_to_cpu(w->value), &ret);
	}
	return ret;
}

static int gc5035_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	camx_sensor_set_pad_mode(state, &gc5035_mode, GC5035_CODE);
	return 0;
}

static int gc5035_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = GC5035_CODE;
	return 0;
}

static int gc5035_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *size)
{
	if (size->index || size->code != GC5035_CODE)
		return -EINVAL;
	size->min_width = gc5035_mode.width;
	size->max_width = gc5035_mode.width;
	size->min_height = gc5035_mode.height;
	size->max_height = gc5035_mode.height;
	return 0;
}

static int gc5035_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				  struct v4l2_mbus_config *config)
{
	if (pad)
		return -EINVAL;
	config->type = V4L2_MBUS_CSI2_DPHY;
	config->bus.mipi_csi2 = to_gc5035(sd)->bus;
	config->link_freq = gc5035_link_freq[0];
	return 0;
}

static int gc5035_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	if (pad)
		return -EINVAL;
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 1;
	fd->entry[0] = (struct v4l2_mbus_frame_desc_entry) {
		.pixelcode = GC5035_CODE,
		.bus.csi2.dt = MIPI_CSI2_DT_RAW10,
	};
	return 0;
}

static const struct v4l2_subdev_pad_ops gc5035_pad_ops = {
	.enum_mbus_code = gc5035_enum_mbus_code,
	.enum_frame_size = gc5035_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_frame_interval = v4l2_subdev_get_frame_interval,
	.get_mbus_config = gc5035_get_mbus_config,
	.get_frame_desc = gc5035_get_frame_desc,
};

static const struct v4l2_subdev_ops gc5035_ops = {
	.pad = &gc5035_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc5035_internal_ops = {
	.init_state = gc5035_init_state,
};

static int gc5035_parse_endpoint(struct gc5035 *sensor)
{
	struct v4l2_fwnode_endpoint cfg = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct device *dev = sensor->sd.dev;
	struct fwnode_handle *ep __free(fwnode_handle) =
		fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	int ret;

	if (!ep)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &cfg);
	if (ret)
		return ret;
	if (cfg.bus.mipi_csi2.num_data_lanes != 2 ||
	    cfg.nr_of_link_frequencies != 1 || cfg.link_frequencies[0] != gc5035_link_freq[0])
		ret = -EINVAL;
	else
		sensor->bus = cfg.bus.mipi_csi2;
	v4l2_fwnode_endpoint_free(&cfg);
	return ret;
}

static int gc5035_get_resources(struct gc5035 *sensor)
{
	struct device *dev = sensor->sd.dev;
	int ret;

	sensor->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return PTR_ERR(sensor->xclk);
	if (clk_get_rate(sensor->xclk) != GC5035_XCLK)
		return -EINVAL;

	sensor->supplies[GC5035_VIF].supply = "vif";
	sensor->supplies[GC5035_VDIG].supply = "vdig";
	sensor->supplies[GC5035_VDIG].init_load_uA = 1050000;
	sensor->supplies[GC5035_VANA].supply = "vana";
	sensor->supplies[GC5035_VANA].init_load_uA = 80000;
	ret = devm_regulator_bulk_get(dev, GC5035_NUM_SUPPLIES, sensor->supplies);
	if (ret)
		return ret;
	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return PTR_ERR(sensor->reset);
	sensor->gate[GC5035_VDIG] = devm_gpiod_get(dev, "vdig-enable", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->gate[GC5035_VDIG]))
		return PTR_ERR(sensor->gate[GC5035_VDIG]);
	sensor->gate[GC5035_VANA] = devm_gpiod_get(dev, "vana-enable", GPIOD_OUT_LOW);
	return PTR_ERR_OR_ZERO(sensor->gate[GC5035_VANA]);
}

static int gc5035_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_fwnode_device_properties props;
	struct gc5035 *sensor;
	struct v4l2_subdev *sd;
	struct v4l2_ctrl *freq;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sd = &sensor->sd;
	v4l2_i2c_subdev_init(sd, client, &gc5035_ops);
	sensor->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);
	ret = gc5035_parse_endpoint(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "invalid camera endpoint\n");
	ret = v4l2_fwnode_device_parse(dev, &props);
	if (ret)
		return ret;
	ret = gc5035_get_resources(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to acquire sensor resources\n");
	ret = gc5035_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power on failed\n");
	ret = gc5035_camx_identify(sd, CCI_REG_ADDR(GC5035_REG_ID), GC5035_CHIP_ID);
	if (ret) {
		dev_err_probe(dev, ret, "sensor identification failed\n");
		goto power_off;
	}

	v4l2_ctrl_handler_init(&sensor->controls, 4);
	v4l2_ctrl_new_fwnode_properties(&sensor->controls, NULL, &props);
	freq = v4l2_ctrl_new_int_menu(&sensor->controls, NULL, V4L2_CID_LINK_FREQ,
				      0, 0, gc5035_link_freq);
	v4l2_ctrl_new_std(&sensor->controls, NULL, V4L2_CID_PIXEL_RATE,
			  gc5035_mode.pixel_rate, gc5035_mode.pixel_rate, 1,
			  gc5035_mode.pixel_rate);
	if (sensor->controls.error) {
		ret = sensor->controls.error;
		goto free_controls;
	}
	freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sd->ctrl_handler = &sensor->controls;
	sd->state_lock = sensor->controls.lock;
	sd->internal_ops = &gc5035_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, 1, &sensor->pad);
	if (ret)
		goto free_controls;
	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		goto cleanup_entity;
	ret = pm_runtime_set_active(dev);
	if (ret)
		goto cleanup_subdev;
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	ret = v4l2_async_register_subdev_sensor(sd);
	if (!ret) {
		pm_runtime_put_sync_suspend(dev);
		return 0;
	}

	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
	pm_runtime_set_suspended(dev);
cleanup_subdev:
	v4l2_subdev_cleanup(sd);
cleanup_entity:
	media_entity_cleanup(&sd->entity);
free_controls:
	v4l2_ctrl_handler_free(&sensor->controls);
power_off:
	gc5035_power_off(dev);
	return ret;
}

static void gc5035_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(sd->dev);
	if (!pm_runtime_status_suspended(sd->dev)) {
		gc5035_power_off(sd->dev);
		pm_runtime_set_suspended(sd->dev);
	}
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc5035_pm_ops, gc5035_power_off, gc5035_power_on, NULL);

static const struct of_device_id gc5035_of_match[] = {
	{ .compatible = "galaxycore,gc5035" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, gc5035_of_match);

static struct i2c_driver gc5035_driver = {
	.driver = {
		.name = "gc5035",
		.of_match_table = gc5035_of_match,
		.pm = pm_ptr(&gc5035_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = gc5035_probe,
	.remove = gc5035_remove,
};
module_i2c_driver(gc5035_driver);

MODULE_DESCRIPTION("GalaxyCore GC5035 depth sensor");
MODULE_LICENSE("GPL");
