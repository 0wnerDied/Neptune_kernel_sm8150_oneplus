// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX586 sensor driver for the OnePlus 7 Pro module.
 * Sensor register definitions follow the Rockchip IMX586 driver and
 * the IMX586 driver by Robin Snyders for the OnePlus 7T Pro.
 *
 * Copyright (C) 2017 Rockchip Electronics Co., Ltd.
 * Copyright (C) 2021 Intel Corporation
 * Copyright (C) 2026 OnePlus 7T Pro Linux contributors
 */

#include <crypto/sha2.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

#include <media/i2c/imx586.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define IMX586_REG_CHIP_ID	CCI_REG16(0x0016)
#define IMX586_CHIP_ID		0x0586
#define IMX586_REG_STREAM	CCI_REG8(0x0100)
#define IMX586_REG_GROUP_HOLD	CCI_REG8(0x0104)
#define IMX586_REG_EXPOSURE	CCI_REG16(0x0202)
#define IMX586_REG_ANALOG_GAIN	CCI_REG16(0x0204)
#define IMX586_REG_FRAME_LENGTH	CCI_REG16(0x0340)

#define IMX586_RATE_XCLK	19200000
#define IMX586_RATE_VT		875520000
#define IMX586_RATE_LINK	842400000
#define IMX586_TRIOS		3
#define IMX586_RAW_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define IMX586_WIDTH		4000
#define IMX586_HEIGHT		3000
#define IMX586_HTS		7872
#define IMX586_VTS		3695
#define IMX586_VTS_MAX		65535
#define IMX586_EXPOSURE_MARGIN	48
#define IMX586_GAIN_MIN		112
#define IMX586_GAIN_MAX		1008

#define IMX586_VANA_UV		3300000
#define IMX586_VDIG_UV		1104000
#define IMX586_VDIG_LOAD_UA	1100000
#define IMX586_SETTLE_US		1000

#define IMX586_EEPROM_ADDR	0x51
#define IMX586_EEPROM_SIZE	(SZ_4K + SZ_8K)

#define IMX586_FIRMWARE		"sony/imx586-guacamole.bin"
#define IMX586_INIT_WRITES	1710
#define IMX586_MODE_WRITES	100
#define IMX586_WRITE_BYTES	3
#define IMX586_INIT_BYTES	(IMX586_INIT_WRITES * IMX586_WRITE_BYTES)
#define IMX586_MODE_BYTES	(IMX586_MODE_WRITES * IMX586_WRITE_BYTES)
#define IMX586_FIRMWARE_SIZE	(IMX586_INIT_BYTES + IMX586_MODE_BYTES)

static const u8 imx586_firmware_sha256[SHA256_DIGEST_SIZE] = {
	0x6c, 0x95, 0x97, 0x63, 0x34, 0x0f, 0x80, 0x9d,
	0x91, 0x58, 0x9d, 0x0a, 0x2d, 0x13, 0x1a, 0xff,
	0x64, 0x53, 0x13, 0x8d, 0x92, 0x71, 0xe5, 0xb1,
	0x73, 0xe5, 0x53, 0xfd, 0x64, 0x94, 0x6d, 0xdb,
};

static const s64 imx586_link_freq_menu[] = { IMX586_RATE_LINK };

struct imx586 {
	struct device *dev;
	struct regmap *regmap;
	struct regmap *eeprom;
	struct nvmem_device *otp;
	struct clk *xclk;
	struct regulator *vana;
	struct regulator *vdig;
	struct regulator *vif;
	struct gpio_desc *reset;
	struct gpio_desc *vana_enable;
	struct gpio_desc *vana2_enable;
	struct gpio_desc *power_enable;
	const struct firmware *firmware;
	struct v4l2_mbus_config_mipi_csi2 bus;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	bool streaming;
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	enum camx_sensor_state camx_state;
	u8 camx_stream_commands;
#endif
};

static inline struct imx586 *to_imx586(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx586, sd);
}

static int imx586_validate_firmware(const struct firmware *fw)
{
	u8 digest[SHA256_DIGEST_SIZE];

	if (fw->size != IMX586_FIRMWARE_SIZE)
		return -EINVAL;

	sha256(fw->data, fw->size, digest);
	return memcmp(digest, imx586_firmware_sha256, sizeof(digest)) ?
		-EKEYREJECTED : 0;
}

static void imx586_release_firmware(void *data)
{
	struct imx586 *sensor = data;

	release_firmware(sensor->firmware);
	sensor->firmware = NULL;
}

static int imx586_load_firmware(struct imx586 *sensor)
{
	const struct firmware *fw;
	int ret;

	ret = request_firmware_direct(&fw, IMX586_FIRMWARE, sensor->dev);
	if (ret)
		return ret;

	ret = imx586_validate_firmware(fw);
	if (ret) {
		release_firmware(fw);
		return ret;
	}

	sensor->firmware = fw;
	return devm_add_action_or_reset(sensor->dev, imx586_release_firmware,
					sensor);
}

static int imx586_write_firmware(struct imx586 *sensor, unsigned int offset, unsigned int bytes)
{
	const struct firmware *fw = sensor->firmware;
	unsigned int i;
	int ret;

	for (i = 0; i < bytes; i += IMX586_WRITE_BYTES) {
		const u8 *write = fw->data + offset + i;

		ret = cci_write(sensor->regmap, CCI_REG8(get_unaligned_be16(write)),
				write[2], NULL);
		if (ret)
			return ret;
	}

	return 0;
}

static int imx586_identify_module(struct imx586 *sensor)
{
	u64 id;
	int ret;

	ret = cci_read(sensor->regmap, IMX586_REG_CHIP_ID, &id, NULL);
	if (ret)
		return ret;
	if (id != IMX586_CHIP_ID)
		return dev_err_probe(sensor->dev, -ENODEV, "unexpected chip ID %#llx\n", id);
	return 0;
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX) && IS_BUILTIN(CONFIG_VIDEO_IMX586)
int imx586_camx_acquire(struct v4l2_subdev *sd)
{
	struct imx586 *sensor = to_imx586(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->camx_state != CAMX_SENSOR_IDLE || sensor->streaming)
		return -EBUSY;

	ret = pm_runtime_resume_and_get(sd->dev);
	if (!ret)
		sensor->camx_state = CAMX_SENSOR_LEASED;

	return ret;
}

void imx586_camx_release(struct v4l2_subdev *sd)
{
	struct imx586 *sensor = to_imx586(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->camx_state == CAMX_SENSOR_STREAMING) {
		ret = cci_write(sensor->regmap, IMX586_REG_STREAM, 0, NULL);
		if (ret)
			dev_warn(sd->dev, "failed to stop CamX stream: %d\n", ret);
	}
	sensor->camx_state = CAMX_SENSOR_IDLE;
	sensor->camx_stream_commands = 0;
	pm_runtime_put_sync_suspend(sd->dev);
}

int imx586_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected)
{
	if (reg != CCI_REG_ADDR(IMX586_REG_CHIP_ID) || expected != IMX586_CHIP_ID)
		return -ENODEV;

	return imx586_identify_module(to_imx586(sd));
}

static bool imx586_camx_matches_settings(const u8 *data, size_t bytes,
					 const u8 digest[SHA256_DIGEST_SIZE])
{
	u8 expected[SHA256_DIGEST_SIZE];
	struct sha256_ctx hash;
	unsigned int i;

	sha256_init(&hash);
	for (i = 0; i < bytes; i += IMX586_WRITE_BYTES) {
		const struct camx_sensor_write write = {
			.addr = cpu_to_be16(get_unaligned_be16(data + i)),
			.value = cpu_to_be16(data[i + 2]),
			.value_size = 1,
		};

		sha256_update(&hash, (const u8 *)&write, sizeof(write));
	}
	sha256_final(&hash, expected);

	return !memcmp(digest, expected, sizeof(expected));
}

int imx586_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			  const u8 digest[SHA256_DIGEST_SIZE])
{
	struct imx586 *sensor = to_imx586(sd);
	unsigned int offset, bytes;
	bool init;
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->camx_state == CAMX_SENSOR_IDLE)
		return -EACCES;
	if (sensor->camx_state == CAMX_SENSOR_STREAMING)
		return -EBUSY;

	if (config == CAMX_SENSOR_CONFIG_STREAM_ON || config == CAMX_SENSOR_CONFIG_STREAM_OFF) {
		if (!camx_sensor_stream_matches(config, digest))
			return -EOPNOTSUPP;
		sensor->camx_stream_commands |= BIT(config);
		return 0;
	}
	init = config == CAMX_SENSOR_CONFIG_INIT;
	if (!init && (config != CAMX_SENSOR_CONFIG_MODE ||
		      sensor->camx_state < CAMX_SENSOR_INITIALIZED))
		return -EINVAL;
	if (!sensor->firmware) {
		ret = imx586_load_firmware(sensor);
		if (ret)
			return ret;
	}

	offset = init ? 0 : IMX586_INIT_BYTES;
	bytes = init ? IMX586_INIT_BYTES : IMX586_MODE_BYTES;
	if (!imx586_camx_matches_settings(sensor->firmware->data + offset, bytes, digest))
		return -EOPNOTSUPP;

	sensor->camx_state = init ? CAMX_SENSOR_LEASED : CAMX_SENSOR_INITIALIZED;
	ret = imx586_write_firmware(sensor, offset, bytes);
	if (!ret)
		sensor->camx_state = init ? CAMX_SENSOR_INITIALIZED : CAMX_SENSOR_CONFIGURED;

	return ret;
}

int imx586_camx_set_stream(struct v4l2_subdev *sd, bool enable)
{
	struct imx586 *sensor = to_imx586(sd);

	guard(mutex)(sd->state_lock);
	return camx_sensor_write_stream(sensor->regmap, IMX586_REG_STREAM, enable,
					&sensor->camx_state, sensor->camx_stream_commands);
}

int imx586_camx_read_otp(struct v4l2_subdev *sd, unsigned int offset,
			 void *data, size_t len)
{
	struct imx586 *sensor = to_imx586(sd);
	int ret;

	if (!sensor->otp)
		return -ENODEV;

	ret = nvmem_device_read(sensor->otp, offset, len, data);
	return ret < 0 ? ret : 0;
}
#endif

static int imx586_read_otp(void *priv, unsigned int offset, void *val, size_t bytes)
{
	struct imx586 *sensor = priv;
	u8 *data = val;
	size_t count;
	int ret;

	if (offset >= IMX586_EEPROM_SIZE || bytes > IMX586_EEPROM_SIZE - offset)
		return -EINVAL;
	if (!bytes)
		return 0;

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;

	/* The firmware concatenates EEPROM ranges 0x0000-0x0fff and 0x2000-0x3fff. */
	if (offset < SZ_4K) {
		count = min_t(size_t, bytes, SZ_4K - offset);
		ret = regmap_bulk_read(sensor->eeprom, offset, data, count);
		if (ret)
			goto put_pm;
		data += count;
		offset += count;
		bytes -= count;
	}
	if (bytes)
		ret = regmap_bulk_read(sensor->eeprom, offset + SZ_4K, data, bytes);

put_pm:
	pm_runtime_put_sync_suspend(sensor->dev);
	return ret;
}

static int imx586_register_otp(struct imx586 *sensor, struct i2c_client *client)
{
	static const struct regmap_config eeprom_config = {
		.reg_bits = 16,
		.val_bits = 8,
		.reg_format_endian = REGMAP_ENDIAN_BIG,
		.max_register = SZ_16K - 1,
	};
	struct device *dev = sensor->dev;
	const struct nvmem_config config = {
		.dev = dev,
		.name = "guacamole-imx586-otp",
		.id = NVMEM_DEVID_NONE,
		.type = NVMEM_TYPE_EEPROM,
		.read_only = true,
		.root_only = true,
		.reg_read = imx586_read_otp,
		.size = IMX586_EEPROM_SIZE,
		.word_size = 1,
		.stride = 1,
		.priv = sensor,
	};
	struct nvmem_device *otp;
	struct i2c_client *eeprom;
	int index, ret;
	u32 addr;

	if (!IS_REACHABLE(CONFIG_NVMEM))
		return 0;

	index = of_property_match_string(dev->of_node, "reg-names", "eeprom");
	if (index < 0)
		return 0;

	ret = of_property_read_u32_index(dev->of_node, "reg", index, &addr);
	if (ret || addr != IMX586_EEPROM_ADDR)
		return -EINVAL;

	eeprom = devm_i2c_new_dummy_device(dev, client->adapter, addr);
	if (IS_ERR(eeprom))
		return PTR_ERR(eeprom);

	sensor->eeprom = devm_regmap_init_i2c(eeprom, &eeprom_config);
	if (IS_ERR(sensor->eeprom))
		return PTR_ERR(sensor->eeprom);

	otp = nvmem_register(&config);
	if (IS_ERR(otp))
		return PTR_ERR(otp);

	sensor->otp = otp;
	return 0;
}

static int imx586_update_timing(struct imx586 *sensor, unsigned int frame_length)
{
	int ret = 0, release;

	cci_write(sensor->regmap, IMX586_REG_GROUP_HOLD, 1, &ret);
	cci_write(sensor->regmap, IMX586_REG_FRAME_LENGTH, frame_length, &ret);
	cci_write(sensor->regmap, IMX586_REG_EXPOSURE, sensor->exposure->val, &ret);
	cci_write(sensor->regmap, IMX586_REG_ANALOG_GAIN, sensor->gain->val, &ret);
	release = cci_write(sensor->regmap, IMX586_REG_GROUP_HOLD, 0, NULL);
	return ret ?: release;
}

static int imx586_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx586 *sensor = container_of(ctrl->handler, struct imx586, ctrls);
	unsigned int frame_length = IMX586_HEIGHT + sensor->vblank->val;
	unsigned int exposure_max = frame_length - IMX586_EXPOSURE_MARGIN;
	int ret;

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_state != CAMX_SENSOR_IDLE)
		return -EBUSY;
#endif

	if (ctrl->id == V4L2_CID_VBLANK) {
		ret = __v4l2_ctrl_modify_range(sensor->exposure, 1, exposure_max, 1,
					       IMX586_VTS - IMX586_EXPOSURE_MARGIN);
		if (ret)
			return ret;
	}

	if (pm_runtime_get_if_in_use(sensor->dev) <= 0)
		return 0;

	ret = imx586_update_timing(sensor, frame_length);
	pm_runtime_put(sensor->dev);
	return ret;
}

static const struct v4l2_ctrl_ops imx586_ctrl_ops = {
	.s_ctrl = imx586_set_ctrl,
};

static int imx586_init_ctrls(struct imx586 *sensor)
{
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *ctrls = &sensor->ctrls;
	struct v4l2_ctrl *ctrl;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	ret = v4l2_ctrl_handler_init(ctrls, 8);
	if (ret)
		return ret;

	v4l2_ctrl_new_fwnode_properties(ctrls, NULL, &props);
	ctrl = v4l2_ctrl_new_int_menu(ctrls, NULL, V4L2_CID_LINK_FREQ, 0, 0,
				     imx586_link_freq_menu);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(ctrls, NULL, V4L2_CID_PIXEL_RATE, IMX586_RATE_VT,
			  IMX586_RATE_VT, 1, IMX586_RATE_VT);
	ctrl = v4l2_ctrl_new_std(ctrls, NULL, V4L2_CID_HBLANK,
				IMX586_HTS - IMX586_WIDTH, IMX586_HTS - IMX586_WIDTH,
				1, IMX586_HTS - IMX586_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->vblank = v4l2_ctrl_new_std(ctrls, &imx586_ctrl_ops, V4L2_CID_VBLANK,
					   IMX586_VTS - IMX586_HEIGHT,
					   IMX586_VTS_MAX - IMX586_HEIGHT, 1,
					   IMX586_VTS - IMX586_HEIGHT);
	sensor->exposure = v4l2_ctrl_new_std(ctrls, &imx586_ctrl_ops, V4L2_CID_EXPOSURE,
					     1, IMX586_VTS - IMX586_EXPOSURE_MARGIN,
					     1, IMX586_VTS - IMX586_EXPOSURE_MARGIN);
	sensor->gain = v4l2_ctrl_new_std(ctrls, &imx586_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
					 IMX586_GAIN_MIN, IMX586_GAIN_MAX, 1,
					 IMX586_GAIN_MIN);
	if (ctrls->error) {
		ret = ctrls->error;
		v4l2_ctrl_handler_free(ctrls);
		return ret;
	}

	sensor->sd.ctrl_handler = ctrls;
	sensor->sd.state_lock = ctrls->lock;
	return 0;
}

static int imx586_power_on(struct device *dev)
{
	struct imx586 *sensor = to_imx586(dev_get_drvdata(dev));
	int ret;

	/* Establish the shared analogue supply before the module-local steps. */
	ret = regulator_set_voltage(sensor->vana, IMX586_VANA_UV, IMX586_VANA_UV);
	if (ret)
		return ret;
	ret = regulator_enable(sensor->vana);
	if (ret)
		goto release_vana;
	ret = gpiod_set_value_cansleep(sensor->vana_enable, 1);
	if (ret)
		goto close_vana_gate;
	fsleep(IMX586_SETTLE_US);

	ret = gpiod_set_value_cansleep(sensor->vana2_enable, 1);
	if (ret)
		goto close_vana2_gate;
	ret = regulator_set_voltage(sensor->vdig, IMX586_VDIG_UV, IMX586_VDIG_UV);
	if (ret)
		goto close_vana2_gate;
	ret = regulator_set_load(sensor->vdig, IMX586_VDIG_LOAD_UA);
	if (ret)
		goto release_vdig;
	ret = regulator_enable(sensor->vdig);
	if (ret)
		goto release_vdig_load;
	fsleep(IMX586_SETTLE_US);

	ret = gpiod_set_value_cansleep(sensor->power_enable, 1);
	if (ret)
		goto close_power_gate;
	ret = regulator_enable(sensor->vif);
	if (ret)
		goto close_power_gate;
	fsleep(IMX586_SETTLE_US);

	ret = clk_prepare_enable(sensor->xclk);
	if (ret)
		goto disable_vif;
	fsleep(IMX586_SETTLE_US);
	ret = gpiod_set_value_cansleep(sensor->reset, 0);
	if (ret)
		goto disable_clock;
	fsleep(IMX586_SETTLE_US);
	return 0;

disable_clock:
	gpiod_set_value_cansleep(sensor->reset, 1);
	clk_disable_unprepare(sensor->xclk);
disable_vif:
	regulator_disable(sensor->vif);
close_power_gate:
	gpiod_set_value_cansleep(sensor->power_enable, 0);
	regulator_disable(sensor->vdig);
release_vdig_load:
	regulator_set_load(sensor->vdig, 0);
release_vdig:
	regulator_set_voltage(sensor->vdig, 0, INT_MAX);
close_vana2_gate:
	gpiod_set_value_cansleep(sensor->vana2_enable, 0);
close_vana_gate:
	gpiod_set_value_cansleep(sensor->vana_enable, 0);
	regulator_disable(sensor->vana);
release_vana:
	regulator_set_voltage(sensor->vana, 0, INT_MAX);
	return ret;
}

static int imx586_power_off(struct device *dev)
{
	struct imx586 *sensor = to_imx586(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(sensor->reset, 1);
	fsleep(IMX586_SETTLE_US);
	clk_disable_unprepare(sensor->xclk);
	fsleep(IMX586_SETTLE_US);
	regulator_disable(sensor->vif);
	regulator_disable(sensor->vdig);
	regulator_set_load(sensor->vdig, 0);
	regulator_set_voltage(sensor->vdig, 0, INT_MAX);
	gpiod_set_value_cansleep(sensor->power_enable, 0);
	gpiod_set_value_cansleep(sensor->vana_enable, 0);
	gpiod_set_value_cansleep(sensor->vana2_enable, 0);
	regulator_disable(sensor->vana);
	regulator_set_voltage(sensor->vana, 0, INT_MAX);
	return 0;
}

static int imx586_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct imx586 *sensor = to_imx586(sd);
	int ret;

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_state != CAMX_SENSOR_IDLE)
		return -EBUSY;
#endif

	if (!sensor->firmware) {
		ret = imx586_load_firmware(sensor);
		if (ret)
			return ret;
	}

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;

	ret = imx586_write_firmware(sensor, 0, IMX586_FIRMWARE_SIZE);
	if (!ret)
		ret = imx586_update_timing(sensor, IMX586_HEIGHT + sensor->vblank->val);
	if (!ret)
		ret = cci_write(sensor->regmap, IMX586_REG_STREAM, 1, NULL);
	if (ret) {
		pm_runtime_put_sync_suspend(sensor->dev);
		return ret;
	}

	sensor->streaming = true;
	return 0;
}

static int imx586_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct imx586 *sensor = to_imx586(sd);
	int ret;

	ret = cci_write(sensor->regmap, IMX586_REG_STREAM, 0, NULL);
	if (ret)
		dev_err(sensor->dev, "failed to stop streaming: %d\n", ret);
	pm_runtime_put_sync_suspend(sensor->dev);
	sensor->streaming = false;
	return 0;
}

static int imx586_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = IMX586_RAW_CODE;
	return 0;
}

static int imx586_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *size)
{
	if (size->index || size->code != IMX586_RAW_CODE)
		return -EINVAL;
	size->min_width = size->max_width = IMX586_WIDTH;
	size->min_height = size->max_height = IMX586_HEIGHT;
	return 0;
}

static int imx586_get_selection(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = (struct v4l2_rect) { .width = 8000, .height = 6000 };
		return 0;
	default:
		return -EINVAL;
	}
}

static int imx586_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				  struct v4l2_mbus_config *config)
{
	struct imx586 *sensor = to_imx586(sd);

	config->type = V4L2_MBUS_CSI2_CPHY;
	config->link_freq = IMX586_RATE_LINK;
	config->bus.mipi_csi2 = sensor->bus;
	return 0;
}

static int imx586_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_mbus_framefmt *format = v4l2_subdev_state_get_format(state, 0);

	*format = (struct v4l2_mbus_framefmt) {
		.width = IMX586_WIDTH,
		.height = IMX586_HEIGHT,
		.code = IMX586_RAW_CODE,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
	};
	return 0;
}

static const struct v4l2_subdev_video_ops imx586_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx586_pad_ops = {
	.enum_mbus_code = imx586_enum_mbus_code,
	.enum_frame_size = imx586_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = v4l2_subdev_get_fmt,
	.get_selection = imx586_get_selection,
	.get_mbus_config = imx586_get_mbus_config,
	.enable_streams = imx586_enable_streams,
	.disable_streams = imx586_disable_streams,
};

static const struct v4l2_subdev_ops imx586_ops = {
	.video = &imx586_video_ops,
	.pad = &imx586_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx586_internal_ops = {
	.init_state = imx586_init_state,
};

static int imx586_parse_endpoint(struct imx586 *sensor)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_CPHY };
	struct fwnode_handle *fwnode;
	static const u8 trios[] = { 0, 1, 2 };
	int ret;

	fwnode = fwnode_graph_get_next_endpoint(dev_fwnode(sensor->dev), NULL);
	if (!fwnode)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_alloc_parse(fwnode, &ep);
	fwnode_handle_put(fwnode);
	if (ret)
		return ret;

	if (ep.bus.mipi_csi2.num_data_lanes != IMX586_TRIOS ||
	    memcmp(ep.bus.mipi_csi2.data_lanes, trios, sizeof(trios)) ||
	    ep.nr_of_link_frequencies != 1 || ep.link_frequencies[0] != IMX586_RATE_LINK) {
		ret = -EINVAL;
	} else {
		sensor->bus = ep.bus.mipi_csi2;
	}
	v4l2_fwnode_endpoint_free(&ep);
	return ret;
}

static int imx586_get_resources(struct imx586 *sensor)
{
	struct device *dev = sensor->dev;

	sensor->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return PTR_ERR(sensor->xclk);
	if (clk_get_rate(sensor->xclk) != IMX586_RATE_XCLK)
		return -EINVAL;

	sensor->vana = devm_regulator_get_optional(dev, "vana");
	if (IS_ERR(sensor->vana))
		return PTR_ERR(sensor->vana);
	sensor->vdig = devm_regulator_get_optional(dev, "vdig");
	if (IS_ERR(sensor->vdig))
		return PTR_ERR(sensor->vdig);
	sensor->vif = devm_regulator_get_optional(dev, "vif");
	if (IS_ERR(sensor->vif))
		return PTR_ERR(sensor->vif);

	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return PTR_ERR(sensor->reset);
	sensor->vana_enable = devm_gpiod_get(dev, "vana-enable", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->vana_enable))
		return PTR_ERR(sensor->vana_enable);
	sensor->vana2_enable = devm_gpiod_get(dev, "vana2-enable", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->vana2_enable))
		return PTR_ERR(sensor->vana2_enable);
	sensor->power_enable = devm_gpiod_get(dev, "power-enable", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->power_enable))
		return PTR_ERR(sensor->power_enable);

	return 0;
}

static int imx586_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx586 *sensor;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->dev = dev;

	ret = imx586_parse_endpoint(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "invalid C-PHY endpoint\n");
	ret = imx586_get_resources(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get camera power resources\n");
	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap), "failed to set up CCI\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &imx586_ops);
	sensor->sd.internal_ops = &imx586_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = imx586_init_ctrls(sensor);
	if (ret)
		return ret;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto free_ctrls;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto cleanup_entity;

	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		goto disable_pm;
	ret = imx586_identify_module(sensor);
	pm_runtime_put_sync_suspend(dev);
	if (ret)
		goto disable_pm;

	ret = imx586_register_otp(sensor, client);
	if (ret)
		dev_warn(dev, "module OTP unavailable: %pe\n", ERR_PTR(ret));

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (!ret)
		return 0;

	if (IS_REACHABLE(CONFIG_NVMEM))
		nvmem_unregister(sensor->otp);
disable_pm:
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&sensor->sd);
cleanup_entity:
	media_entity_cleanup(&sensor->sd.entity);
free_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
	return ret;
}

static void imx586_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx586 *sensor = to_imx586(sd);

	v4l2_async_unregister_subdev(sd);
	if (IS_REACHABLE(CONFIG_NVMEM))
		nvmem_unregister(sensor->otp);
	if (sensor->streaming)
		imx586_disable_streams(sd, NULL, 0, BIT_ULL(0));
	pm_runtime_disable(sensor->dev);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);
}

static const struct dev_pm_ops imx586_pm_ops = {
	SET_RUNTIME_PM_OPS(imx586_power_off, imx586_power_on, NULL)
};

static const struct of_device_id imx586_of_match[] = {
	{ .compatible = "oneplus,guacamole-imx586" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, imx586_of_match);

static struct i2c_driver imx586_driver = {
	.driver = {
		.name = "imx586",
		.of_match_table = imx586_of_match,
		.pm = pm_ptr(&imx586_pm_ops),
	},
	.probe = imx586_probe,
	.remove = imx586_remove,
};
module_i2c_driver(imx586_driver);

MODULE_DESCRIPTION("Sony IMX586 camera sensor on the OnePlus 7 Pro");
MODULE_FIRMWARE(IMX586_FIRMWARE);
MODULE_LICENSE("GPL");
