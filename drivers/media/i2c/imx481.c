// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony IMX481 camera sensor driver
 *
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
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#include <media/i2c/imx481.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define IMX481_REG_CHIP_ID	CCI_REG16(0x0016)
#define IMX481_CHIP_ID		0x0481
#define IMX481_REG_STREAM	CCI_REG8(0x0100)
#define IMX481_REG_GROUP_HOLD	CCI_REG8(0x0104)
#define IMX481_REG_EXPOSURE	CCI_REG16(0x0202)
#define IMX481_REG_ANALOG_GAIN	CCI_REG16(0x0204)
#define IMX481_REG_FRAME_LENGTH	CCI_REG16(0x0340)

#define IMX481_XCLK		19200000
#define IMX481_DATA_LANES	4
#define IMX481_WIDTH		4656
#define IMX481_HEIGHT		3496
#define IMX481_HTS		5120
#define IMX481_VTS_MAX		65535
#define IMX481_EXPOSURE_MARGIN	18
#define IMX481_GAIN_MAX		960
#define IMX481_VANA_UV		3300000
#define IMX481_VDIG_UV		1056000
#define IMX481_VDIG_LOAD_UA	1050000
#define IMX481_CODE		MEDIA_BUS_FMT_SBGGR10_1X10

#define IMX481_GUACAMOLE_FW	"sony/imx481-guacamole.bin"
#define IMX481_GUACAMOLE_MODES	"sony/imx481-guacamole-modes.bin"
#define IMX481_INIT_BYTES	(205 * CAMX_SENSOR_FW_BYTE_WRITE_SIZE)
#define IMX481_MODE_BYTES	(147 * CAMX_SENSOR_FW_BYTE_WRITE_SIZE)
#define IMX481_GUACAMOLE_FW_SIZE	(IMX481_INIT_BYTES + IMX481_MODE_BYTES)

static const u8 imx481_firmware_sha256[SHA256_DIGEST_SIZE] = {
	0x26, 0xa3, 0xb5, 0xb3, 0x87, 0x3e, 0x06, 0xc5,
	0xa2, 0xc9, 0x01, 0x6b, 0x0e, 0x70, 0x40, 0x03,
	0x87, 0x51, 0xf7, 0x77, 0xd4, 0x04, 0x8c, 0x26,
	0xa2, 0x8d, 0x78, 0x73, 0x94, 0x05, 0x9d, 0xbd,
};

static const s64 imx481_link_freqs[] = { 659200000, 360960000 };

static const struct camx_sensor_mode imx481_modes[] = {
	{
		.width = IMX481_WIDTH,
		.height = IMX481_HEIGHT,
		.hts = IMX481_HTS,
		.vts = 3566,
		.vts_min = 3566,
		.pixel_rate = 550400000,
		.crop = { 0, 0, IMX481_WIDTH, IMX481_HEIGHT },
		.digest = {
			0x9a, 0xe1, 0x29, 0xae, 0xeb, 0xe5, 0x48, 0xfb,
			0x35, 0x59, 0xf6, 0x29, 0xf2, 0x16, 0x5a, 0xe9,
			0x58, 0x72, 0xb7, 0x62, 0x2f, 0x39, 0x31, 0x36,
			0xca, 0xfc, 0x0d, 0x5d, 0x67, 0x72, 0x02, 0x0c,
		},
	},
	{
		.width = 3456,
		.height = 2592,
		.hts = IMX481_HTS,
		.vts = 2654,
		.vts_min = 2654,
		.pixel_rate = 409600000,
		.crop = { 600, 452, 3456, 2592 },
		.link_freq_index = 1,
		.size = IMX481_MODE_BYTES,
		.digest = {
			0x07, 0x08, 0x9d, 0xdb, 0x79, 0xdf, 0xd7, 0x5d,
			0xc7, 0x89, 0x4d, 0x66, 0x4f, 0xa6, 0x11, 0x11,
			0xcb, 0x96, 0x58, 0x6f, 0xa7, 0xe3, 0x33, 0xd8,
			0x2a, 0x55, 0xcd, 0x2c, 0x11, 0x9e, 0x0f, 0x2a,
		},
	},
};

struct imx481 {
	struct device *dev;
	struct regmap *regmap;
	const struct camx_sensor_mode *mode;
	struct clk *xclk;
	struct regulator *vana;
	struct regulator *vdig;
	struct regulator *vio;
	struct gpio_desc *reset;
	struct gpio_desc *vana_enable;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_mbus_config_mipi_csi2 bus;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	const struct camx_sensor_mode *camx_mode;
	enum camx_sensor_state camx_state;
	u8 camx_stream_commands;
#endif
};

static inline struct imx481 *to_imx481(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx481, sd);
}

static int imx481_update_timing(struct imx481 *sensor)
{
	unsigned int frame_length = sensor->mode->height + sensor->vblank->val;
	int ret = 0, release;

	cci_write(sensor->regmap, IMX481_REG_GROUP_HOLD, 1, &ret);
	cci_write(sensor->regmap, IMX481_REG_FRAME_LENGTH, frame_length, &ret);
	cci_write(sensor->regmap, IMX481_REG_EXPOSURE, sensor->exposure->val, &ret);
	cci_write(sensor->regmap, IMX481_REG_ANALOG_GAIN, sensor->gain->val, &ret);
	release = cci_write(sensor->regmap, IMX481_REG_GROUP_HOLD, 0, NULL);

	return ret ?: release;
}

static int imx481_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx481 *sensor = container_of(ctrl->handler, struct imx481, ctrls);
	unsigned int exposure_max = sensor->mode->height + sensor->vblank->val -
				    IMX481_EXPOSURE_MARGIN;
	unsigned int exposure_default = sensor->mode->vts - IMX481_EXPOSURE_MARGIN;
	int ret;

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_state != CAMX_SENSOR_IDLE)
		return -EBUSY;
#endif

	if (ctrl->id == V4L2_CID_VBLANK) {
		ret = __v4l2_ctrl_modify_range(sensor->exposure, 1, exposure_max, 1,
					       min(exposure_max, exposure_default));
		if (ret)
			return ret;
	}

	if (pm_runtime_get_if_in_use(sensor->dev) <= 0)
		return 0;

	ret = imx481_update_timing(sensor);
	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx481_ctrl_ops = {
	.s_ctrl = imx481_set_ctrl,
};

static int imx481_init_ctrls(struct imx481 *sensor)
{
	struct v4l2_ctrl_handler *ctrls = &sensor->ctrls;
	struct v4l2_fwnode_device_properties props;
	const struct camx_sensor_mode *mode = sensor->mode;
	unsigned int exposure_default = mode->vts - IMX481_EXPOSURE_MARGIN;
	s64 hblank = mode->hts - mode->width;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	ret = v4l2_ctrl_handler_init(ctrls, 8);
	if (ret)
		return ret;

	v4l2_ctrl_new_fwnode_properties(ctrls, NULL, &props);
	sensor->link_freq = v4l2_ctrl_new_int_menu(ctrls, NULL, V4L2_CID_LINK_FREQ,
						 ARRAY_SIZE(imx481_link_freqs) - 1,
						 mode->link_freq_index, imx481_link_freqs);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->pixel_rate = v4l2_ctrl_new_std(ctrls, NULL, V4L2_CID_PIXEL_RATE,
					      mode->pixel_rate, mode->pixel_rate, 1,
					      mode->pixel_rate);
	sensor->hblank = v4l2_ctrl_new_std(ctrls, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->vblank = v4l2_ctrl_new_std(ctrls, &imx481_ctrl_ops, V4L2_CID_VBLANK,
					   mode->vts_min - mode->height,
					   IMX481_VTS_MAX - mode->height, 1,
					   mode->vts - mode->height);
	sensor->exposure = v4l2_ctrl_new_std(ctrls, &imx481_ctrl_ops, V4L2_CID_EXPOSURE,
					     1, exposure_default, 1, exposure_default);
	sensor->gain = v4l2_ctrl_new_std(ctrls, &imx481_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
					 0, IMX481_GAIN_MAX, 1, 0);
	if (ctrls->error) {
		ret = ctrls->error;
		v4l2_ctrl_handler_free(ctrls);
		return ret;
	}

	sensor->sd.ctrl_handler = ctrls;
	sensor->sd.state_lock = ctrls->lock;

	return 0;
}

static void imx481_disable_clock(struct imx481 *sensor)
{
	gpiod_set_value_cansleep(sensor->reset, 1);
	fsleep(USEC_PER_MSEC);
	clk_disable_unprepare(sensor->xclk);
	fsleep(USEC_PER_MSEC);
}

static int imx481_power_on(struct device *dev)
{
	struct imx481 *sensor = to_imx481(dev_get_drvdata(dev));
	int ret;

	ret = regulator_set_voltage(sensor->vana, IMX481_VANA_UV, IMX481_VANA_UV);
	if (ret)
		return ret;
	ret = regulator_enable(sensor->vana);
	if (ret)
		goto release_vana;
	ret = gpiod_set_value_cansleep(sensor->vana_enable, 1);
	if (ret)
		goto disable_vana;
	fsleep(1000);

	ret = regulator_set_voltage(sensor->vdig, IMX481_VDIG_UV, IMX481_VDIG_UV);
	if (ret)
		goto disable_vana;
	ret = regulator_set_load(sensor->vdig, IMX481_VDIG_LOAD_UA);
	if (ret)
		goto release_vdig;
	ret = regulator_enable(sensor->vdig);
	if (ret)
		goto release_vdig_load;
	fsleep(1000);

	ret = regulator_enable(sensor->vio);
	if (ret)
		goto disable_vdig;
	fsleep(1000);

	ret = clk_prepare_enable(sensor->xclk);
	if (ret)
		goto disable_vio;
	fsleep(1000);

	ret = gpiod_set_value_cansleep(sensor->reset, 0);
	if (ret)
		goto disable_xclk;
	fsleep(1000);

	return 0;

disable_xclk:
	imx481_disable_clock(sensor);
disable_vio:
	regulator_disable(sensor->vio);
disable_vdig:
	regulator_disable(sensor->vdig);
release_vdig_load:
	regulator_set_load(sensor->vdig, 0);
release_vdig:
	regulator_set_voltage(sensor->vdig, 0, INT_MAX);
disable_vana:
	gpiod_set_value_cansleep(sensor->vana_enable, 0);
	regulator_disable(sensor->vana);
release_vana:
	regulator_set_voltage(sensor->vana, 0, INT_MAX);

	return ret;
}

static int imx481_power_off(struct device *dev)
{
	struct imx481 *sensor = to_imx481(dev_get_drvdata(dev));

	imx481_disable_clock(sensor);
	regulator_disable(sensor->vio);
	regulator_disable(sensor->vdig);
	regulator_set_load(sensor->vdig, 0);
	regulator_set_voltage(sensor->vdig, 0, INT_MAX);
	gpiod_set_value_cansleep(sensor->vana_enable, 0);
	regulator_disable(sensor->vana);
	regulator_set_voltage(sensor->vana, 0, INT_MAX);

	return 0;
}

static int imx481_validate_firmware(const struct firmware *fw)
{
	u8 digest[SHA256_DIGEST_SIZE];

	if (fw->size != IMX481_GUACAMOLE_FW_SIZE)
		return -EINVAL;

	sha256(fw->data, fw->size, digest);
	return memcmp(digest, imx481_firmware_sha256, sizeof(digest)) ?
		-EKEYREJECTED : 0;
}

static int imx481_get_firmware(struct imx481 *sensor, const struct firmware **fw)
{
	int ret;

	ret = request_firmware_direct(fw, IMX481_GUACAMOLE_FW, sensor->dev);
	if (ret)
		return ret;

	return imx481_validate_firmware(*fw);
}

static int imx481_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct imx481 *sensor = to_imx481(sd);
	const struct camx_sensor_mode *mode = sensor->mode;
	const struct firmware *fw __free(firmware) = NULL;
	const struct firmware *mode_fw __free(firmware) = NULL;
	int ret;

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_state != CAMX_SENSOR_IDLE)
		return -EBUSY;
#endif

	ret = imx481_get_firmware(sensor, &fw);
	if (ret)
		return ret;

	if (mode->size) {
		ret = camx_sensor_request_mode(sensor->dev, IMX481_GUACAMOLE_MODES, mode, &mode_fw);
		if (ret)
			return ret;
	}

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;

	ret = camx_sensor_write_byte_settings(sensor->regmap, fw->data,
					      mode_fw ? IMX481_INIT_BYTES : fw->size);
	if (!ret && mode_fw)
		ret = camx_sensor_write_byte_settings(sensor->regmap,
						      mode_fw->data + mode->offset, mode->size);
	if (!ret)
		ret = imx481_update_timing(sensor);
	cci_write(sensor->regmap, IMX481_REG_STREAM, 1, &ret);
	if (ret)
		pm_runtime_put_sync_suspend(sensor->dev);

	return ret;
}

static int imx481_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct imx481 *sensor = to_imx481(sd);
	int ret;

	ret = cci_write(sensor->regmap, IMX481_REG_STREAM, 0, NULL);
	if (ret)
		dev_warn(sensor->dev, "failed to stop streaming: %d\n", ret);
	pm_runtime_put_sync_suspend(sensor->dev);

	return 0;
}

static int imx481_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = IMX481_CODE;

	return 0;
}

static const struct camx_sensor_mode *imx481_active_mode(struct imx481 *sensor)
{
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	const struct camx_sensor_mode *mode = READ_ONCE(sensor->camx_mode);

	if (mode)
		return mode;
#endif

	return READ_ONCE(sensor->mode);
}

static int imx481_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *size)
{
	const struct camx_sensor_mode *mode;

	if (size->index >= ARRAY_SIZE(imx481_modes) || size->code != IMX481_CODE)
		return -EINVAL;

	mode = &imx481_modes[size->index];
	size->min_width = size->max_width = mode->width;
	size->min_height = size->max_height = mode->height;
	return 0;
}

static int imx481_enum_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval_enum *fie)
{
	if (fie->code != IMX481_CODE)
		return -EINVAL;

	return camx_sensor_enum_intervals(imx481_modes, ARRAY_SIZE(imx481_modes), fie);
}

static int imx481_get_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct imx481 *sensor = to_imx481(sd);

	if (fi->which == V4L2_SUBDEV_FORMAT_TRY)
		return v4l2_subdev_get_frame_interval(sd, state, fi);

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_mode)
		return v4l2_subdev_get_frame_interval(sd, state, fi);
#endif

	fi->interval = camx_sensor_mode_interval(sensor->mode,
						sensor->mode->height + sensor->vblank->val);
	return 0;
}

static void imx481_set_mode(struct imx481 *sensor, const struct camx_sensor_mode *mode)
{
	s64 hblank = mode->hts - mode->width;
	s64 vblank = mode->vts - mode->height;
	s64 exposure = mode->vts - IMX481_EXPOSURE_MARGIN;

	if (sensor->mode == mode)
		return;

	WRITE_ONCE(sensor->mode, mode);
	__v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq_index);
	__v4l2_ctrl_modify_range(sensor->pixel_rate, mode->pixel_rate, mode->pixel_rate, 1,
				 mode->pixel_rate);
	__v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank, 1, hblank);
	__v4l2_ctrl_modify_range(sensor->vblank, mode->vts_min - mode->height,
				 IMX481_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(sensor->vblank, vblank);
	__v4l2_ctrl_modify_range(sensor->exposure, 1, exposure, 1, exposure);
}

static int imx481_set_format(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *fmt)
{
	struct imx481 *sensor = to_imx481(sd);
	const struct camx_sensor_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
		if (sensor->camx_state != CAMX_SENSOR_IDLE)
			return -EBUSY;
#endif
		if (v4l2_subdev_is_streaming(sd))
			return -EBUSY;
	}

	mode = v4l2_find_nearest_size(imx481_modes, ARRAY_SIZE(imx481_modes), width, height,
				      fmt->format.width, fmt->format.height);
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE)
		imx481_set_mode(sensor, mode);
	camx_sensor_set_pad_mode(state, mode, IMX481_CODE);
	fmt->format = *v4l2_subdev_state_get_format(state, fmt->pad);
	return 0;
}

static int imx481_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, sel->pad);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = imx481_modes[0].crop;
		return 0;
	default:
		return -EINVAL;
	}
}

static int imx481_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	struct imx481 *sensor = to_imx481(sd);
	const struct camx_sensor_mode *mode;

	if (pad)
		return -EINVAL;

	guard(mutex)(sd->state_lock);
	mode = imx481_active_mode(sensor);
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 2;
	fd->entry[0] = (struct v4l2_mbus_frame_desc_entry) {
		.pixelcode = IMX481_CODE,
		.bus.csi2.dt = MIPI_CSI2_DT_RAW10,
	};
	fd->entry[1] = (struct v4l2_mbus_frame_desc_entry) {
		.flags = V4L2_MBUS_FRAME_DESC_FL_BLOB | V4L2_MBUS_FRAME_DESC_FL_LEN_MAX,
		.stream = 1,
		.length = mode->width * 10 / 8,
		.bus.csi2.dt = 0x36,
	};

	return 0;
}

static int imx481_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				  struct v4l2_mbus_config *config)
{
	struct imx481 *sensor = to_imx481(sd);
	const struct camx_sensor_mode *mode = imx481_active_mode(sensor);

	if (pad)
		return -EINVAL;

	config->type = V4L2_MBUS_CSI2_DPHY;
	config->link_freq = imx481_link_freqs[mode->link_freq_index];
	config->bus.mipi_csi2 = sensor->bus;

	return 0;
}

static int imx481_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	camx_sensor_set_pad_mode(state, imx481_modes, IMX481_CODE);
	return 0;
}

static const struct v4l2_subdev_video_ops imx481_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx481_pad_ops = {
	.enum_mbus_code = imx481_enum_mbus_code,
	.enum_frame_size = imx481_enum_frame_size,
	.enum_frame_interval = imx481_enum_frame_interval,
	.get_frame_interval = imx481_get_frame_interval,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx481_set_format,
	.get_frame_desc = imx481_get_frame_desc,
	.get_selection = imx481_get_selection,
	.get_mbus_config = imx481_get_mbus_config,
	.enable_streams = imx481_enable_streams,
	.disable_streams = imx481_disable_streams,
};

static const struct v4l2_subdev_ops imx481_ops = {
	.video = &imx481_video_ops,
	.pad = &imx481_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx481_internal_ops = {
	.init_state = imx481_init_state,
};

static int imx481_parse_endpoint(struct imx481 *sensor)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *fwnode;
	unsigned long link_freqs;
	int ret;

	fwnode = fwnode_graph_get_next_endpoint(dev_fwnode(sensor->dev), NULL);
	if (!fwnode)
		return -ENODEV;
	ret = v4l2_fwnode_endpoint_alloc_parse(fwnode, &ep);
	fwnode_handle_put(fwnode);
	if (ret)
		return ret;

	if (ep.bus.mipi_csi2.num_data_lanes != IMX481_DATA_LANES) {
		ret = -EINVAL;
		goto free_endpoint;
	}

	ret = v4l2_link_freq_to_bitmap(sensor->dev, ep.link_frequencies, ep.nr_of_link_frequencies,
				       imx481_link_freqs, ARRAY_SIZE(imx481_link_freqs),
				       &link_freqs);
	if (!ret)
		sensor->bus = ep.bus.mipi_csi2;

free_endpoint:
	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int imx481_get_resources(struct imx481 *sensor)
{
	struct device *dev = sensor->dev;

	sensor->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return PTR_ERR(sensor->xclk);
	if (clk_get_rate(sensor->xclk) != IMX481_XCLK)
		return -EINVAL;

	sensor->vana = devm_regulator_get_optional(dev, "vana");
	if (IS_ERR(sensor->vana))
		return PTR_ERR(sensor->vana);
	sensor->vdig = devm_regulator_get_optional(dev, "vdig");
	if (IS_ERR(sensor->vdig))
		return PTR_ERR(sensor->vdig);
	sensor->vio = devm_regulator_get_optional(dev, "vio");
	if (IS_ERR(sensor->vio))
		return PTR_ERR(sensor->vio);

	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return PTR_ERR(sensor->reset);
	sensor->vana_enable = devm_gpiod_get(dev, "vana-enable", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->vana_enable))
		return PTR_ERR(sensor->vana_enable);

	return 0;
}

static int imx481_identify_module(struct imx481 *sensor)
{
	u64 id;
	int ret;

	ret = cci_read(sensor->regmap, IMX481_REG_CHIP_ID, &id, NULL);
	if (ret)
		return ret;
	if (id != IMX481_CHIP_ID)
		return dev_err_probe(sensor->dev, -ENODEV, "unexpected chip ID %#llx\n", id);

	return 0;
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX) && IS_BUILTIN(CONFIG_VIDEO_IMX481)
int imx481_camx_acquire(struct v4l2_subdev *sd)
{
	struct imx481 *sensor = to_imx481(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->camx_state != CAMX_SENSOR_IDLE || v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret)
		return ret;

	WRITE_ONCE(sensor->camx_mode, imx481_modes);
	camx_sensor_set_pad_mode(v4l2_subdev_get_locked_active_state(sd), sensor->camx_mode,
				 IMX481_CODE);
	sensor->camx_state = CAMX_SENSOR_LEASED;

	return 0;
}

void imx481_camx_release(struct v4l2_subdev *sd)
{
	struct imx481 *sensor = to_imx481(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->camx_state == CAMX_SENSOR_STREAMING) {
		ret = cci_write(sensor->regmap, IMX481_REG_STREAM, 0, NULL);
		if (ret)
			dev_warn(sd->dev, "failed to stop CamX stream: %d\n", ret);
	}
	sensor->camx_state = CAMX_SENSOR_IDLE;
	sensor->camx_stream_commands = 0;
	WRITE_ONCE(sensor->camx_mode, NULL);
	camx_sensor_set_pad_mode(v4l2_subdev_get_locked_active_state(sd), sensor->mode,
				 IMX481_CODE);
	pm_runtime_put_sync_suspend(sd->dev);
}

int imx481_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected)
{
	if (reg != CCI_REG_ADDR(IMX481_REG_CHIP_ID) || expected != IMX481_CHIP_ID)
		return -ENODEV;

	return imx481_identify_module(to_imx481(sd));
}

bool imx481_camx_mode_ready(struct v4l2_subdev *sd)
{
	struct imx481 *sensor = to_imx481(sd);

	guard(mutex)(sd->state_lock);
	return sensor->camx_state >= CAMX_SENSOR_CONFIGURED;
}

static const u8 imx481_sync_off_settings[] = {
	0x3f, 0x3a, 0x0d,
	0x3f, 0x3b, 0xee,
	0x30, 0x41, 0x01,
};

static const u8 imx481_sync_slave_settings[] = {
	0x3f, 0x0b, 0x01,
	0x30, 0x41, 0x00,
	0x30, 0x40, 0x00,
	0x3f, 0x39, 0x00,
	0x3f, 0x3a, 0x0a,
	0x3f, 0x3b, 0x5e,
	0x3f, 0x5d, 0x00,
	0x3f, 0x62, 0x01,
	0x03, 0x50, 0x00,
};

static int imx481_write_sync(struct imx481 *sensor,
			     const u8 digest[SHA256_DIGEST_SIZE])
{
	if (camx_sensor_byte_settings_match(imx481_sync_off_settings,
					    sizeof(imx481_sync_off_settings), digest))
		return camx_sensor_write_byte_settings(sensor->regmap,
						       imx481_sync_off_settings,
						       sizeof(imx481_sync_off_settings));
	if (camx_sensor_byte_settings_match(imx481_sync_slave_settings,
					    sizeof(imx481_sync_slave_settings), digest))
		return camx_sensor_write_byte_settings(sensor->regmap,
						       imx481_sync_slave_settings,
						       sizeof(imx481_sync_slave_settings));
	return -EOPNOTSUPP;
}

#define IMX481_SPC_BANK0_OFFSET	0x0afa
#define IMX481_SPC_BANK1_OFFSET	0x0b3f
#define IMX481_SPC_BANK_SIZE	0x46
#define IMX481_SPC_BANK0_REG	0x7520
#define IMX481_SPC_BANK1_REG	0x7568

static int imx481_write_spc(struct imx481 *sensor,
			    const u8 digest[SHA256_DIGEST_SIZE])
{
	u8 *data __free(kfree) = NULL;
	const size_t count = IMX481_SPC_BANK_SIZE * 2;
	const size_t bytes = count * CAMX_SENSOR_FW_BYTE_WRITE_SIZE;
	u8 bank0[IMX481_SPC_BANK_SIZE];
	u8 bank1[IMX481_SPC_BANK_SIZE];
	struct nvmem_device *nvmem;
	unsigned int i;
	int ret;

	nvmem = nvmem_device_get(sensor->dev, "module");
	if (IS_ERR(nvmem)) {
		ret = PTR_ERR(nvmem);
		return ret == -ENOENT ? -EOPNOTSUPP : ret;
	}

	ret = nvmem_device_read(nvmem, IMX481_SPC_BANK0_OFFSET,
				sizeof(bank0), bank0);
	if (ret >= 0)
		ret = nvmem_device_read(nvmem, IMX481_SPC_BANK1_OFFSET,
					sizeof(bank1), bank1);
	nvmem_device_put(nvmem);
	if (ret < 0)
		return ret;

	data = kmalloc(bytes, GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	for (i = 0; i < IMX481_SPC_BANK_SIZE; i++) {
		u8 *entry0 = data + i * CAMX_SENSOR_FW_BYTE_WRITE_SIZE;
		u8 *entry1 = data + (i + IMX481_SPC_BANK_SIZE) *
			     CAMX_SENSOR_FW_BYTE_WRITE_SIZE;

		put_unaligned_be16(IMX481_SPC_BANK0_REG + i, entry0);
		entry0[2] = bank0[i];
		put_unaligned_be16(IMX481_SPC_BANK1_REG + i, entry1);
		entry1[2] = bank1[i];
	}

	if (camx_sensor_byte_settings_match(data, bytes, digest))
		return camx_sensor_write_byte_settings(sensor->regmap, data, bytes);

	return -EOPNOTSUPP;
}

int imx481_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			  const u8 digest[SHA256_DIGEST_SIZE])
{
	struct imx481 *sensor = to_imx481(sd);
	const struct firmware *fw __free(firmware) = NULL;
	const struct camx_sensor_mode *mode;
	const u8 *data;
	size_t size;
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
	if (config == CAMX_SENSOR_CONFIG_MODE && sensor->camx_state < CAMX_SENSOR_INITIALIZED)
		return -EINVAL;

	if (config == CAMX_SENSOR_CONFIG_INIT) {
		ret = imx481_get_firmware(sensor, &fw);
		if (ret)
			return ret;
		return camx_sensor_configure_bytes(sensor->regmap, fw, IMX481_INIT_BYTES,
						  config, digest, &sensor->camx_state);
	}

	mode = camx_sensor_match_mode(imx481_modes, ARRAY_SIZE(imx481_modes), digest);
	if (!mode && config == CAMX_SENSOR_CONFIG_MODE) {
		ret = imx481_write_sync(sensor, digest);
		if (ret != -EOPNOTSUPP)
			return ret;
		return imx481_write_spc(sensor, digest);
	}
	if (!mode)
		return -EOPNOTSUPP;

	if (mode->size) {
		ret = camx_sensor_request_mode(sensor->dev, IMX481_GUACAMOLE_MODES, mode, &fw);
		if (ret)
			return ret;
		data = fw->data + mode->offset;
		size = mode->size;
	} else {
		ret = imx481_get_firmware(sensor, &fw);
		if (ret)
			return ret;
		data = fw->data + IMX481_INIT_BYTES;
		size = IMX481_MODE_BYTES;
	}

	sensor->camx_state = CAMX_SENSOR_INITIALIZED;
	ret = camx_sensor_write_byte_settings(sensor->regmap, data, size);
	if (ret)
		return ret;

	WRITE_ONCE(sensor->camx_mode, mode);
	camx_sensor_set_pad_mode(v4l2_subdev_get_locked_active_state(sd), mode,
				 IMX481_CODE);
	sensor->camx_state = CAMX_SENSOR_CONFIGURED;
	return 0;
}

static int imx481_write_transition(struct imx481 *sensor,
				   const u8 digest[SHA256_DIGEST_SIZE])
{
	int ret;

	ret = imx481_write_sync(sensor, digest);
	if (ret != -EOPNOTSUPP)
		return ret;
	return imx481_write_spc(sensor, digest);
}

int imx481_camx_apply(struct v4l2_subdev *sd, const struct camx_sensor_update *update)
{
	struct imx481 *sensor = to_imx481(sd);
	struct camx_sensor_exposure exposure;
	unsigned int i;
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->camx_state < CAMX_SENSOR_CONFIGURED)
		return -EPIPE;
	if (update->num_transitions > CAMX_SENSOR_MAX_TRANSITIONS)
		return -EINVAL;

	if (!update->num_transitions && update->count == CAMX_IMX481_WB_BYTES) {
		if (!camx_sensor_parse_wb(update->writes, CAMX_IMX481_WB_BASE,
					  exposure.wb))
			return -EINVAL;
		return regmap_bulk_write(sensor->regmap, CAMX_IMX481_WB_BASE,
					 exposure.wb, sizeof(exposure.wb));
	}

	if (update->count) {
		ret = camx_sensor_parse_exposure(CAMX_EXPOSURE_IMX481, update,
						 &exposure);
		if (ret)
			return ret;
	} else if (!update->num_transitions) {
		return -EINVAL;
	}

	for (i = 0; i < update->num_transitions; i++) {
		ret = imx481_write_transition(sensor, update->transition_digest[i]);
		if (ret)
			return ret;
	}

	if (!update->count)
		return 0;

	return camx_sensor_write_exposure(sensor->regmap, CAMX_EXPOSURE_IMX481,
					  &exposure);
}

int imx481_camx_set_stream(struct v4l2_subdev *sd, bool enable)
{
	struct imx481 *sensor = to_imx481(sd);

	guard(mutex)(sd->state_lock);
	return camx_sensor_write_stream(sensor->regmap, IMX481_REG_STREAM, enable,
					&sensor->camx_state, sensor->camx_stream_commands);
}
#endif

static int imx481_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx481 *sensor;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->dev = dev;
	sensor->mode = imx481_modes;

	ret = imx481_parse_endpoint(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "invalid D-PHY endpoint\n");
	ret = imx481_get_resources(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get camera power resources\n");
	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap), "failed to set up CCI\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &imx481_ops);
	sensor->sd.internal_ops = &imx481_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = imx481_init_ctrls(sensor);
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
	ret = imx481_identify_module(sensor);
	pm_runtime_put_sync_suspend(dev);
	if (ret)
		goto disable_pm;

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (!ret)
		return 0;

disable_pm:
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&sensor->sd);
cleanup_entity:
	media_entity_cleanup(&sensor->sd.entity);
free_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);

	return ret;
}

static void imx481_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(sd);
	if (v4l2_subdev_is_streaming(sd))
		v4l2_subdev_disable_streams(sd, 0, BIT_ULL(0));
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		imx481_power_off(dev);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
}

static const struct dev_pm_ops imx481_pm_ops = {
	RUNTIME_PM_OPS(imx481_power_off, imx481_power_on, NULL)
};

static const struct of_device_id imx481_of_match[] = {
	{ .compatible = "oneplus,guacamole-imx481" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, imx481_of_match);

static struct i2c_driver imx481_driver = {
	.driver = {
		.name = "imx481",
		.of_match_table = imx481_of_match,
		.pm = pm_ptr(&imx481_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = imx481_probe,
	.remove = imx481_remove,
};
module_i2c_driver(imx481_driver);

MODULE_AUTHOR("Robin Snyders <robin@snyders.xyz>");
MODULE_DESCRIPTION("Sony IMX481 sensor driver");
MODULE_FIRMWARE(IMX481_GUACAMOLE_FW);
MODULE_FIRMWARE(IMX481_GUACAMOLE_MODES);
MODULE_LICENSE("GPL");
