// SPDX-License-Identifier: GPL-2.0
/*
 * imx471.c - imx471 sensor driver
 *
 * Copyright (C) 2025 Intel Corporation
 * Copyright (C) 2026 Kate Hsuan <hpa@redhat.com>
 */

#include <crypto/sha2.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include <media/i2c/imx471.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>
#include <media/v4l2-fwnode.h>

#define IMX471_REG_MODE_SELECT			CCI_REG8(0x0100)
#define IMX471_MODE_STANDBY			0x00
#define IMX471_MODE_STREAMING			0x01

/* Chip ID */
#define IMX471_REG_CHIP_ID			CCI_REG16(0x0016)
#define IMX471_CHIP_ID				0x0471
#define IMX520_CHIP_ID				0x0520

/* V_TIMING internal */
#define IMX471_REG_FLL				CCI_REG16(0x0340)
#define IMX471_FLL_MAX				0xffff

/* Exposure control */
#define IMX471_REG_EXPOSURE			CCI_REG16(0x0202)
#define IMX471_EXPOSURE_MIN			1
#define IMX471_EXPOSURE_STEP			1
#define IMX471_EXPOSURE_DEFAULT			1270

/* Default exposure margin */
#define IMX471_EXPOSURE_MARGIN			18

/* Analog gain control */
#define IMX471_REG_ANALOG_GAIN			CCI_REG16(0x0204)
#define IMX471_ANA_GAIN_MIN			0
#define IMX471_ANA_GAIN_MAX			800
#define IMX471_ANA_GAIN_STEP			1
#define IMX471_ANA_GAIN_DEFAULT			0

/* Digital gain control */
#define IMX471_REG_DPGA_USE_GLOBAL_GAIN		CCI_REG8(0x3ff9)
#define IMX471_REG_DIG_GAIN_GLOBAL		CCI_REG16(0x020e)
#define IMX471_DGTL_GAIN_MIN			256
#define IMX471_DGTL_GAIN_MAX			4095
#define IMX471_DGTL_GAIN_STEP			1
#define IMX471_DGTL_GAIN_DEFAULT		256

/* HFLIP and VFLIP control */
#define IMX471_REG_ORIENTATION			CCI_REG8(0x0101)

/* Test Pattern Control */
#define IMX471_REG_TEST_PATTERN			CCI_REG8(0x0600)

/* default link frequency and external clock */
#define IMX471_LINK_FREQ_DEFAULT		200000000LL
#define IMX471_EXT_CLK				19200000
#define IMX471_GUACAMOLE_VANA_UV		3300000
#define IMX471_GUACAMOLE_VDIG_UV		1056000
#define IMX471_GUACAMOLE_VDIG_LOAD_UA		1050000
#define IMX471_GUACAMOLE_FW		"sony/imx471-guacamole-sunny.bin"
#define IMX471_GUACAMOLE_MODES		"sony/imx471-guacamole-sunny-modes.bin"
#define IMX471_GUACAMOLE_INIT_BYTES	(153 * CAMX_SENSOR_FW_BYTE_WRITE_SIZE)
#define IMX471_GUACAMOLE_MODE_BYTES	(57 * CAMX_SENSOR_FW_BYTE_WRITE_SIZE)
#define IMX471_GUACAMOLE_FW_SIZE		(IMX471_GUACAMOLE_INIT_BYTES + \
					 IMX471_GUACAMOLE_MODE_BYTES)

/* PLL */
#define IMX471_REG_VTPXCK_DIV			CCI_REG8(0x0301)
#define IMX471_REG_VTSYCK_DIV			CCI_REG8(0x0303)
#define IMX471_REG_PREPLLCK_VT_DIV		CCI_REG8(0x0305)
#define IMX471_REG_PLL_VT_MPY			CCI_REG16(0x0306)
#define IMX471_REG_OPPXCK_DIV			CCI_REG8(0x0309)
#define IMX471_REG_OPSYCK_DIV			CCI_REG8(0x030b)
#define IMX471_REG_PLL_MULT_DRIV		CCI_REG8(0x0310)
#define IMX471_PLL_SINGLE			0
#define IMX471_PLL_DUAL				1

/* IMX471 native and active pixel array size */
#define IMX471_NATIVE_WIDTH			4672
#define IMX471_NATIVE_HEIGHT			3512
#define IMX471_PIXEL_ARRAY_LEFT			8
#define IMX471_PIXEL_ARRAY_TOP			8
#define IMX471_PIXEL_ARRAY_WIDTH		4656
#define IMX471_PIXEL_ARRAY_HEIGHT		3496

#define IMX471_REG_EXCK_FREQ			CCI_REG16(0x0136)

#define IMX471_REG_CSI_DATA_FORMAT		CCI_REG16(0x0112)
#define IMX471_CSI_DATA_FORMAT_RAW10		0x0a0a

#define IMX471_REG_CSI_LANE_MODE		CCI_REG8(0x0114)
#define IMX471_CSI_2_LANE_MODE			1
#define IMX471_CSI_4_LANE_MODE			3

#define IMX471_REG_X_ADD_STA			CCI_REG16(0x0344)
#define IMX471_REG_Y_ADD_STA			CCI_REG16(0x0346)
#define IMX471_REG_X_ADD_END			CCI_REG16(0x0348)
#define IMX471_REG_Y_ADD_END			CCI_REG16(0x034a)
#define IMX471_REG_X_OUTPUT_SIZE		CCI_REG16(0x034c)
#define IMX471_REG_Y_OUTPUT_SIZE		CCI_REG16(0x034e)
#define IMX471_REG_X_EVEN_INC			CCI_REG8(0x0381)
#define IMX471_REG_X_ODD_INC			CCI_REG8(0x0383)
#define IMX471_REG_Y_EVEN_INC			CCI_REG8(0x0385)
#define IMX471_REG_Y_ODD_INC			CCI_REG8(0x0387)

#define IMX471_REG_DIG_CROP_X_OFFSET		CCI_REG16(0x0408)
#define IMX471_REG_DIG_CROP_Y_OFFSET		CCI_REG16(0x040a)
#define IMX471_REG_DIG_CROP_WIDTH		CCI_REG16(0x040c)
#define IMX471_REG_DIG_CROP_HEIGHT		CCI_REG16(0x040e)

/* Binning mode */
#define IMX471_REG_BINNING_MODE			CCI_REG8(0x0900)
#define IMX471_BINNING_NONE			0
#define IMX471_BINNING_ENABLE			1
#define IMX471_REG_BINNING_TYPE			CCI_REG8(0x0901)
#define IMX471_REG_BINNING_WEIGHTING		CCI_REG8(0x0902)

#define to_imx471(_sd) container_of_const(_sd, struct imx471, sd)

enum imx471_supply {
	IMX471_SUPPLY_VANA,
	IMX471_SUPPLY_VDIG,
	IMX471_SUPPLY_VIF,
};

static const char * const imx471_supply_name[] = {
	[IMX471_SUPPLY_VANA] = "vana",
	[IMX471_SUPPLY_VDIG] = "vdig",
	[IMX471_SUPPLY_VIF] = "vif",
};

struct imx471 {
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *exposure;

	struct gpio_desc *reset_gpio;
	struct gpio_desc *vana_enable_gpio;
	struct gpio_desc *vdig_enable_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx471_supply_name)];
	unsigned int num_supplies;
	struct clk *img_clk;

	struct device *dev;
	struct regmap *regmap;
	struct regmap *eeprom;
	bool dual_module;
	struct v4l2_mbus_config_mipi_csi2 bus;
	const struct camx_sensor_mode *modes;
	const struct camx_sensor_mode *mode;
	const s64 *link_freqs;
	unsigned int num_modes;
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	const struct camx_sensor_mode *camx_mode;
	enum camx_sensor_state camx_state;
	u8 camx_stream_commands;
#endif
};

static const struct cci_reg_sequence imx471_global_regs[] = {
	{ IMX471_REG_EXCK_FREQ, 0x1333 },
	{ CCI_REG8(0x3c7e), 0x08 },
	{ CCI_REG8(0x3c7f), 0x05 },
	{ CCI_REG8(0x3e35), 0x00 },
	{ CCI_REG8(0x3e36), 0x00 },
	{ CCI_REG8(0x3e37), 0x00 },
	{ CCI_REG8(0x3f7f), 0x01 },
	{ CCI_REG8(0x4431), 0x04 },
	{ CCI_REG8(0x531c), 0x01 },
	{ CCI_REG8(0x531d), 0x02 },
	{ CCI_REG8(0x531e), 0x04 },
	{ CCI_REG8(0x5928), 0x00 },
	{ CCI_REG8(0x5929), 0x2f },
	{ CCI_REG8(0x592a), 0x00 },
	{ CCI_REG8(0x592b), 0x85 },
	{ CCI_REG8(0x592c), 0x00 },
	{ CCI_REG8(0x592d), 0x32 },
	{ CCI_REG8(0x592e), 0x00 },
	{ CCI_REG8(0x592f), 0x88 },
	{ CCI_REG8(0x5930), 0x00 },
	{ CCI_REG8(0x5931), 0x3d },
	{ CCI_REG8(0x5932), 0x00 },
	{ CCI_REG8(0x5933), 0x93 },
	{ CCI_REG8(0x5938), 0x00 },
	{ CCI_REG8(0x5939), 0x24 },
	{ CCI_REG8(0x593a), 0x00 },
	{ CCI_REG8(0x593b), 0x7a },
	{ CCI_REG8(0x593c), 0x00 },
	{ CCI_REG8(0x593d), 0x24 },
	{ CCI_REG8(0x593e), 0x00 },
	{ CCI_REG8(0x593f), 0x7a },
	{ CCI_REG8(0x5940), 0x00 },
	{ CCI_REG8(0x5941), 0x2f },
	{ CCI_REG8(0x5942), 0x00 },
	{ CCI_REG8(0x5943), 0x85 },
	{ CCI_REG8(0x5f0e), 0x6e },
	{ CCI_REG8(0x5f11), 0xc6 },
	{ CCI_REG8(0x5f17), 0x5e },
	{ CCI_REG8(0x7990), 0x01 },
	{ CCI_REG8(0x7993), 0x5d },
	{ CCI_REG8(0x7994), 0x5d },
	{ CCI_REG8(0x7995), 0xa1 },
	{ CCI_REG8(0x799a), 0x01 },
	{ CCI_REG8(0x799d), 0x00 },
	{ CCI_REG8(0x8169), 0x01 },
	{ CCI_REG8(0x8359), 0x01 },
	{ CCI_REG8(0x9302), 0x1e },
	{ CCI_REG8(0x9306), 0x1f },
	{ CCI_REG8(0x930a), 0x26 },
	{ CCI_REG8(0x930e), 0x23 },
	{ CCI_REG8(0x9312), 0x23 },
	{ CCI_REG8(0x9316), 0x2c },
	{ CCI_REG8(0x9317), 0x19 },
	{ CCI_REG8(0xb046), 0x01 },
	{ CCI_REG8(0xb048), 0x01 },
};

static const struct cci_reg_sequence mode_1928x1088_regs[] = {
	{ IMX471_REG_CSI_DATA_FORMAT, IMX471_CSI_DATA_FORMAT_RAW10 },
	{ IMX471_REG_CSI_LANE_MODE, IMX471_CSI_4_LANE_MODE },
	{ IMX471_REG_X_ADD_STA, 8 },
	{ IMX471_REG_Y_ADD_STA, 408 },
	{ IMX471_REG_X_ADD_END, 4647 },
	{ IMX471_REG_Y_ADD_END, 3051 },
	{ IMX471_REG_X_EVEN_INC, 1 },
	{ IMX471_REG_X_ODD_INC, 1 },
	{ IMX471_REG_Y_EVEN_INC, 1 },
	{ IMX471_REG_Y_ODD_INC, 1 },
	{ IMX471_REG_BINNING_MODE, IMX471_BINNING_ENABLE },
	{ IMX471_REG_BINNING_TYPE, 0x22 },
	{ IMX471_REG_BINNING_WEIGHTING, 0x08 },
	{ IMX471_REG_DIG_CROP_X_OFFSET, 208 },
	{ IMX471_REG_DIG_CROP_Y_OFFSET, 108 },
	{ IMX471_REG_DIG_CROP_WIDTH, 1928 },
	{ IMX471_REG_DIG_CROP_HEIGHT, 1088 },
	{ IMX471_REG_X_OUTPUT_SIZE, 1928 },
	{ IMX471_REG_Y_OUTPUT_SIZE, 1088 },
	{ IMX471_REG_VTPXCK_DIV, 0x06 },
	{ IMX471_REG_VTSYCK_DIV, 0x02 },
	{ IMX471_REG_PREPLLCK_VT_DIV, 0x02 },
	{ IMX471_REG_PLL_VT_MPY, 0x0079 },
	{ IMX471_REG_OPSYCK_DIV, 0x01 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0x53 },
	{ IMX471_REG_PLL_MULT_DRIV, IMX471_PLL_DUAL },
	{ CCI_REG8(0x3f4c), 0x81 },
	{ CCI_REG8(0x3f4d), 0x81 },
	{ CCI_REG8(0x3f78), 0x01 },
	{ CCI_REG8(0x3f79), 0x31 },
	{ CCI_REG8(0x3ffe), 0x00 },
	{ CCI_REG8(0x3fff), 0x8a },
	{ CCI_REG8(0x5f0a), 0xb6 },
};

static const char * const imx471_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"Eight Vertical Colour Bars",
	"Colour Bars With Fade to Grey",
	"Pseudorandom Sequence (PN9)",
};

/*
 * The Bayer formats for the flipping.
 * - no flip
 * - h flip
 * - v flip
 * - h and v flips
 */
static const u32 imx471_hv_flips_bayer_order[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
};

static const struct camx_sensor_mode imx471_default_mode = {
	.width = 1928,
	.height = 1088,
	.crop = { 424, 624, 3856, 2176 },
	.pixel_rate = IMX471_LINK_FREQ_DEFAULT * 2 * 4 / 10,
	.vts = 1308,
	.vts_min = 1308,
	.hts = 2328,
};

static const s64 imx471_default_link_freq[] = { IMX471_LINK_FREQ_DEFAULT };
static const s64 imx471_guacamole_link_freqs[] = { 250000000, 748800000, 400000000 };

static const struct camx_sensor_mode imx471_guacamole_modes[] = {
	{
		.width = 2328,
		.height = 1748,
		.hts = 2560,
		.vts = 2685,
		.vts_min = 2685,
		.pixel_rate = 206933333,
		.crop = { IMX471_PIXEL_ARRAY_LEFT, IMX471_PIXEL_ARRAY_TOP,
			  IMX471_PIXEL_ARRAY_WIDTH, IMX471_PIXEL_ARRAY_HEIGHT },
		.digest = {
			0x16, 0x80, 0x70, 0x52, 0x51, 0x10, 0x14, 0x73,
			0xc3, 0xe6, 0x12, 0x85, 0xe9, 0x5e, 0x9b, 0x0b,
			0xfc, 0xe9, 0x2e, 0xee, 0x28, 0xbf, 0x5b, 0x7c,
			0x2e, 0xe4, 0x4c, 0x2c, 0xce, 0x19, 0xaa, 0xb2,
		},
	},
	{
		.width = 4656,
		.height = 3496,
		.hts = 5120,
		.vts = 3762,
		.vts_min = 3762,
		.pixel_rate = 578133333,
		.crop = { IMX471_PIXEL_ARRAY_LEFT, IMX471_PIXEL_ARRAY_TOP,
			  IMX471_PIXEL_ARRAY_WIDTH, IMX471_PIXEL_ARRAY_HEIGHT },
		.link_freq_index = 1,
		.size = IMX471_GUACAMOLE_MODE_BYTES,
		.digest = {
			0xce, 0x2f, 0x5e, 0x8f, 0x4c, 0xf4, 0x8c, 0xd8,
			0x25, 0xa7, 0x89, 0xed, 0x38, 0x66, 0xf3, 0x0d,
			0x10, 0xaf, 0xfd, 0x00, 0xf0, 0xe3, 0x08, 0x1d,
			0x5a, 0xdd, 0xc1, 0xf8, 0xe0, 0x16, 0xc9, 0xe1,
		},
	},
	{
		.width = 2328,
		.height = 1748,
		.hts = 2560,
		.vts = 2124,
		.vts_min = 2124,
		.pixel_rate = 326400000,
		.crop = { IMX471_PIXEL_ARRAY_LEFT, IMX471_PIXEL_ARRAY_TOP,
			  IMX471_PIXEL_ARRAY_WIDTH, IMX471_PIXEL_ARRAY_HEIGHT },
		.link_freq_index = 2,
		.offset = IMX471_GUACAMOLE_MODE_BYTES,
		.size = IMX471_GUACAMOLE_MODE_BYTES,
		.digest = {
			0x1c, 0x9f, 0xaa, 0x42, 0xd4, 0xe7, 0x0a, 0xfc,
			0xa7, 0x90, 0x4c, 0x95, 0x02, 0x79, 0xdd, 0xde,
			0x5d, 0x18, 0x02, 0x88, 0xd0, 0x54, 0xe0, 0xbc,
			0xf9, 0x37, 0x42, 0xdb, 0xe9, 0x48, 0x43, 0x11,
		},
	},
};

static const s64 imx520_link_freq[] = { 676800000 };

static const struct camx_sensor_mode imx520_mode = {
	.width = 3280,
	.height = 2464,
	.crop = { 0, 0, 3280, 2464 },
	.hts = 3872,
	.vts = 2588,
	.vts_min = 2588,
	.pixel_rate = 300800000,
	.digest = {
		0x9b, 0xff, 0x3f, 0xa9, 0xf6, 0xdb, 0x70, 0x1a,
		0xd2, 0x8e, 0xb6, 0xf6, 0x3c, 0xed, 0x16, 0x74,
		0x03, 0x54, 0x73, 0x9c, 0x35, 0x40, 0x00, 0x74,
		0xd1, 0xe7, 0x37, 0x5a, 0xae, 0x6a, 0x23, 0x59,
	},
};

static const u8 imx471_guacamole_fw_sha256[SHA256_DIGEST_SIZE] = {
	0xca, 0x94, 0x33, 0x11, 0xa2, 0xa0, 0x4a, 0xe2,
	0x9d, 0x20, 0x66, 0x6d, 0x2e, 0x78, 0x31, 0x4f,
	0xee, 0x45, 0x2b, 0x77, 0x38, 0x2b, 0xaa, 0xdd,
	0x29, 0x0c, 0x44, 0x97, 0x92, 0xe0, 0xb8, 0x65,
};

static int imx471_get_guacamole_firmware(struct imx471 *sensor, const struct firmware **fw)
{
	u8 digest[SHA256_DIGEST_SIZE];
	int ret;

	ret = request_firmware_direct(fw, IMX471_GUACAMOLE_FW, sensor->dev);
	if (ret)
		return ret;

	if ((*fw)->size != IMX471_GUACAMOLE_FW_SIZE)
		return -EINVAL;

	sha256((*fw)->data, (*fw)->size, digest);
	return memcmp(digest, imx471_guacamole_fw_sha256, sizeof(digest)) ? -EBADMSG : 0;
}

static int imx471_write_guacamole_firmware(struct imx471 *sensor)
{
	const struct camx_sensor_mode *mode = sensor->mode;
	const struct firmware *fw __free(firmware) = NULL;
	const struct firmware *mode_fw __free(firmware) = NULL;
	int ret;

	ret = imx471_get_guacamole_firmware(sensor, &fw);
	if (ret)
		return ret;
	if (mode->size) {
		ret = camx_sensor_request_mode(sensor->dev, IMX471_GUACAMOLE_MODES, mode, &mode_fw);
		if (ret)
			return ret;
	}

	ret = camx_sensor_write_byte_settings(sensor->regmap, fw->data,
					     mode_fw ? IMX471_GUACAMOLE_INIT_BYTES : fw->size);
	if (!ret && mode_fw)
		ret = camx_sensor_write_byte_settings(sensor->regmap, mode_fw->data + mode->offset,
						     mode->size);

	return ret;
}

static int imx471_get_regulators(struct device *dev, struct imx471 *sensor)
{
	/* ACPI platforms control their digital and interface rails together. */
	sensor->num_supplies = dev_of_node(dev) ? ARRAY_SIZE(imx471_supply_name) : 1;
	for (unsigned int i = 0; i < sensor->num_supplies; i++)
		sensor->supplies[i].supply = imx471_supply_name[i];

	return devm_regulator_bulk_get(dev, sensor->num_supplies, sensor->supplies);
}

static int imx471_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx471 *sensor = container_of_const(ctrl->handler,
						   struct imx471,
						   ctrl_handler);
	const struct camx_sensor_mode *mode = sensor->mode;
	int ret;

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_state != CAMX_SENSOR_IDLE)
		return -EBUSY;
#endif

	if (mode == &imx520_mode)
		return -EOPNOTSUPP;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exposure_max = mode->height + ctrl->val -
				   IMX471_EXPOSURE_MARGIN;
		ret = __v4l2_ctrl_modify_range(sensor->exposure,
					       sensor->exposure->minimum,
					       exposure_max,
					       sensor->exposure->step,
					       exposure_max);
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(sensor->regmap, IMX471_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = cci_write(sensor->regmap, IMX471_REG_DIG_GAIN_GLOBAL,
				ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(sensor->regmap, IMX471_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		/* Update FLL that meets expected vertical blanking */
		ret = cci_write(sensor->regmap, IMX471_REG_FLL,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(sensor->regmap, IMX471_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = cci_write(sensor->regmap, IMX471_REG_ORIENTATION,
				sensor->hflip->val | sensor->vflip->val << 1,
				NULL);
		break;
	default:
		ret = -EINVAL;
		dev_err(sensor->dev, "ctrl(id:0x%x,val:0x%x) is not handled\n",
			ctrl->id, ctrl->val);
		break;
	}

	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx471_ctrl_ops = {
	.s_ctrl = imx471_set_ctrl,
};

static u32 imx471_get_format_code(struct imx471 *sensor)
{
	unsigned int i;

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_state != CAMX_SENSOR_IDLE)
		return imx471_hv_flips_bayer_order[0];
#endif

	if (sensor->modes == &imx520_mode)
		return imx471_hv_flips_bayer_order[0];

	i = (sensor->vflip->val ? 2 : 0) | (sensor->hflip->val ? 1 : 0);

	return imx471_hv_flips_bayer_order[i];
}

static int imx471_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct imx471 *sensor = to_imx471(sd);

	if (code->index >= (ARRAY_SIZE(imx471_hv_flips_bayer_order) / 4))
		return -EINVAL;

	code->code = imx471_get_format_code(sensor);

	return 0;
}

static int imx471_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx471 *sensor = to_imx471(sd);
	const struct camx_sensor_mode *mode;
	unsigned int count = min(sensor->num_modes, 2U);

	if (fse->index >= count || fse->code != imx471_get_format_code(sensor))
		return -EINVAL;

	mode = &sensor->modes[fse->index];
	fse->min_width = fse->max_width = mode->width;
	fse->min_height = fse->max_height = mode->height;
	return 0;
}

static int imx471_enum_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval_enum *fie)
{
	struct imx471 *sensor = to_imx471(sd);

	if (fie->code != imx471_get_format_code(sensor))
		return -EINVAL;

	return camx_sensor_enum_intervals(sensor->modes, sensor->num_modes, fie);
}

static bool imx471_mode_busy(struct imx471 *sensor)
{
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_state != CAMX_SENSOR_IDLE)
		return true;
#endif

	return v4l2_subdev_is_streaming(&sensor->sd) || media_entity_is_streaming(&sensor->sd.entity);
}

static void imx471_set_mode(struct imx471 *sensor, const struct camx_sensor_mode *mode)
{
	s64 hblank = mode->hts - mode->width;
	s64 vblank = mode->vts - mode->height;
	s64 exposure = mode->vts - IMX471_EXPOSURE_MARGIN;

	if (sensor->mode == mode)
		return;

	WRITE_ONCE(sensor->mode, mode);
	__v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq_index);
	__v4l2_ctrl_modify_range(sensor->pixel_rate, mode->pixel_rate, mode->pixel_rate, 1,
				 mode->pixel_rate);
	__v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank, 1, hblank);
	__v4l2_ctrl_modify_range(sensor->vblank, mode->vts_min - mode->height,
				 IMX471_FLL_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(sensor->vblank, vblank);
	__v4l2_ctrl_modify_range(sensor->exposure, IMX471_EXPOSURE_MIN, exposure,
				 IMX471_EXPOSURE_STEP, IMX471_EXPOSURE_DEFAULT);
}

static int imx471_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx471 *sensor = to_imx471(sd);
	const struct camx_sensor_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && imx471_mode_busy(sensor))
		return -EBUSY;

	mode = v4l2_find_nearest_size(sensor->modes, sensor->num_modes, width, height,
				     fmt->format.width, fmt->format.height);
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		if (mode->width == sensor->mode->width && mode->height == sensor->mode->height)
			mode = sensor->mode;
		imx471_set_mode(sensor, mode);
	}

	camx_sensor_set_pad_mode(state, mode, imx471_get_format_code(sensor));
	fmt->format = *v4l2_subdev_state_get_format(state, fmt->pad);
	return 0;
}

static int imx471_get_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct imx471 *sensor = to_imx471(sd);

	if (fi->which == V4L2_SUBDEV_FORMAT_TRY || sensor->modes == &imx520_mode)
		return v4l2_subdev_get_frame_interval(sd, state, fi);

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_mode)
		return v4l2_subdev_get_frame_interval(sd, state, fi);
#endif

	fi->interval = camx_sensor_mode_interval(sensor->mode,
						sensor->mode->height + sensor->vblank->val);
	return 0;
}

static int imx471_set_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct imx471 *sensor = to_imx471(sd);
	const struct camx_sensor_mode *mode;

	if (fi->which == V4L2_SUBDEV_FORMAT_ACTIVE && imx471_mode_busy(sensor))
		return -EBUSY;

	mode = camx_sensor_interval_mode(sensor->modes, sensor->num_modes,
					v4l2_subdev_state_get_format(state, fi->pad),
					&fi->interval);
	if (!mode)
		return -EINVAL;

	if (fi->which == V4L2_SUBDEV_FORMAT_ACTIVE)
		imx471_set_mode(sensor, mode);
	camx_sensor_set_pad_mode(state, mode, imx471_get_format_code(sensor));
	return imx471_get_frame_interval(sd, state, fi);
}

static int imx471_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	struct imx471 *sensor = to_imx471(sd);

	if (pad)
		return -EINVAL;

	guard(mutex)(sd->state_lock);
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 1;
	fd->entry[0] = (struct v4l2_mbus_frame_desc_entry) {
		.pixelcode = imx471_get_format_code(sensor),
		.bus.csi2.dt = MIPI_CSI2_DT_RAW10,
	};

	return 0;
}

static const struct camx_sensor_mode *imx471_active_mode(struct imx471 *sensor)
{
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	const struct camx_sensor_mode *mode = READ_ONCE(sensor->camx_mode);

	if (mode)
		return mode;
#endif

	return READ_ONCE(sensor->mode);
}

static int imx471_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				  struct v4l2_mbus_config *config)
{
	struct imx471 *sensor = to_imx471(sd);
	const struct camx_sensor_mode *mode = imx471_active_mode(sensor);

	if (pad)
		return -EINVAL;

	config->type = V4L2_MBUS_CSI2_DPHY;
	config->link_freq = sensor->link_freqs[mode->link_freq_index];
	config->bus.mipi_csi2 = sensor->bus;
	return 0;
}

static int imx471_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	if (to_imx471(sd)->modes == &imx520_mode) {
		switch (sel->target) {
		case V4L2_SEL_TGT_CROP:
		case V4L2_SEL_TGT_CROP_DEFAULT:
		case V4L2_SEL_TGT_CROP_BOUNDS:
		case V4L2_SEL_TGT_NATIVE_SIZE:
			sel->r = imx520_mode.crop;
			return 0;
		default:
			return -EINVAL;
		}
	}

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(sd_state, sel->pad);
		return 0;

	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = IMX471_NATIVE_WIDTH;
		sel->r.height = IMX471_NATIVE_HEIGHT;
		return 0;

	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.top = IMX471_PIXEL_ARRAY_TOP;
		sel->r.left = IMX471_PIXEL_ARRAY_LEFT;
		sel->r.width = IMX471_PIXEL_ARRAY_WIDTH;
		sel->r.height = IMX471_PIXEL_ARRAY_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int imx471_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct imx471 *sensor = to_imx471(sd);

	camx_sensor_set_pad_mode(state, sensor->modes, imx471_get_format_code(sensor));
	return 0;
}

static u16 imx471_module_id(const struct imx471 *sensor)
{
	return sensor->modes == &imx520_mode ? IMX520_CHIP_ID : IMX471_CHIP_ID;
}

static int imx471_identify_module(struct imx471 *sensor, bool probe)
{
	u64 id;
	int ret;

	ret = cci_read(sensor->regmap, IMX471_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sensor->dev, ret, "failed to read chip id\n");

	/* The fixed front modules share the reset, supplies and I2C address. */
	if (probe && sensor->dual_module && sensor->vdig_enable_gpio && id == IMX520_CHIP_ID) {
		sensor->modes = &imx520_mode;
		sensor->mode = sensor->modes;
		sensor->num_modes = 1;
		sensor->link_freqs = imx520_link_freq;
		sensor->bus.num_data_lanes = 2;
		v4l2_i2c_subdev_set_name(&sensor->sd, to_i2c_client(sensor->dev), "imx520", NULL);
	}

	if (id != imx471_module_id(sensor))
		return dev_err_probe(sensor->dev, -ENODEV, "unexpected chip ID %#llx\n", id);

	return 0;
}

static int imx471_attach_eeprom(struct imx471 *sensor)
{
	static const struct regmap_config config = {
		.reg_bits = 16,
		.val_bits = 8,
		.reg_format_endian = REGMAP_ENDIAN_BIG,
		.max_register = SZ_8K - 1,
	};
	struct device *dev = sensor->dev;
	bool imx520 = sensor->modes == &imx520_mode;
	struct i2c_client *client;
	int index;
	u32 addr;

	if (!sensor->dual_module)
		return 0;

	index = of_property_match_string(dev->of_node, "reg-names",
					 imx520 ? "imx520-eeprom" : "imx471-eeprom");
	if (index < 0 || of_property_read_u32_index(dev->of_node, "reg", index, &addr))
		return -EINVAL;
	if (addr != (imx520 ? IMX520_GUACAMOLEB_EEPROM_ADDR : IMX471_GUACAMOLEB_EEPROM_ADDR))
		return -EINVAL;

	client = devm_i2c_new_dummy_device(dev, to_i2c_client(dev)->adapter, addr);
	if (IS_ERR(client))
		return PTR_ERR(client);
	sensor->eeprom = devm_regmap_init_i2c(client, &config);
	return PTR_ERR_OR_ZERO(sensor->eeprom);
}

static void imx471_guacamole_disable_supplies(struct imx471 *sensor,
					      unsigned int enabled)
{
	struct regulator *vana = sensor->supplies[IMX471_SUPPLY_VANA].consumer;
	int ret;

	while (enabled) {
		struct regulator *supply;

		enabled--;
		supply = sensor->supplies[enabled].consumer;
		if (enabled == IMX471_SUPPLY_VDIG) {
			ret = gpiod_set_value_cansleep(sensor->vdig_enable_gpio, 0);
			if (ret)
				dev_err(sensor->dev, "failed to close digital gate: %d\n", ret);
		}
		ret = regulator_disable(supply);
		if (ret)
			dev_err(sensor->dev, "failed to disable %s: %d\n",
				imx471_supply_name[enabled], ret);
		if (enabled == IMX471_SUPPLY_VDIG) {
			ret = regulator_set_load(supply, 0);
			if (ret)
				dev_err(sensor->dev, "failed to clear digital load: %d\n",
					ret);
			ret = regulator_set_voltage(supply, 0, INT_MAX);
			if (ret)
				dev_err(sensor->dev, "failed to release digital voltage: %d\n",
					ret);
		} else if (enabled == IMX471_SUPPLY_VANA) {
			ret = gpiod_set_value_cansleep(sensor->vana_enable_gpio, 0);
			if (ret)
				dev_err(sensor->dev, "failed to close analogue gate: %d\n",
					ret);
		}
		fsleep(USEC_PER_MSEC);
	}

	ret = regulator_set_voltage(vana, 0, INT_MAX);
	if (ret)
		dev_err(sensor->dev, "failed to release analogue voltage: %d\n", ret);
}

static void imx471_guacamole_power_off(struct imx471 *sensor)
{
	int ret;

	ret = gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	if (ret)
		dev_err(sensor->dev, "failed to assert reset: %d\n", ret);
	fsleep(USEC_PER_MSEC);
	clk_disable_unprepare(sensor->img_clk);
	fsleep(USEC_PER_MSEC);
	imx471_guacamole_disable_supplies(sensor, sensor->num_supplies);
}

static int imx471_guacamole_power_on(struct imx471 *sensor)
{
	struct regulator *vana = sensor->supplies[IMX471_SUPPLY_VANA].consumer;
	int vdig_uv = sensor->vdig_enable_gpio ? GUACAMOLEB_VDIG_INPUT_UV :
						IMX471_GUACAMOLE_VDIG_UV;
	unsigned int enabled;
	int ret;

	ret = regulator_set_voltage(vana, IMX471_GUACAMOLE_VANA_UV,
				    IMX471_GUACAMOLE_VANA_UV);
	if (ret)
		return ret;

	/* The analogue gate and rail must be on before VDIG and VIF. */
	for (enabled = 0; enabled < sensor->num_supplies; enabled++) {
		struct regulator *supply = sensor->supplies[enabled].consumer;

		if (enabled == IMX471_SUPPLY_VDIG) {
			ret = regulator_set_voltage(supply, vdig_uv, vdig_uv);
			if (ret)
				goto disable_supplies;
			ret = regulator_set_load(supply, IMX471_GUACAMOLE_VDIG_LOAD_UA);
			if (ret) {
				regulator_set_voltage(supply, 0, INT_MAX);
				goto disable_supplies;
			}
		}
		ret = regulator_enable(supply);
		if (ret) {
			if (enabled == IMX471_SUPPLY_VDIG) {
				regulator_set_load(supply, 0);
				regulator_set_voltage(supply, 0, INT_MAX);
			}
			goto disable_supplies;
		}
		if (enabled == IMX471_SUPPLY_VANA)
			ret = gpiod_set_value_cansleep(sensor->vana_enable_gpio, 1);
		else if (enabled == IMX471_SUPPLY_VDIG)
			ret = gpiod_set_value_cansleep(sensor->vdig_enable_gpio, 1);
		if (ret) {
			enabled++;
			goto disable_supplies;
		}
		fsleep(USEC_PER_MSEC);
	}

	ret = clk_prepare_enable(sensor->img_clk);
	if (ret)
		goto disable_supplies;
	fsleep(USEC_PER_MSEC);

	ret = gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	if (ret) {
		imx471_guacamole_power_off(sensor);
		return ret;
	}
	usleep_range(10000, 15000);
	return 0;

disable_supplies:
	imx471_guacamole_disable_supplies(sensor, enabled);
	return ret;
}

static int imx471_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx471 *sensor = to_imx471(sd);

	if (sensor->vana_enable_gpio) {
		imx471_guacamole_power_off(sensor);
		return 0;
	}

	clk_disable_unprepare(sensor->img_clk);
	gpiod_set_value_cansleep(sensor->reset_gpio, 1);

	regulator_bulk_disable(sensor->num_supplies, sensor->supplies);

	return 0;
}

static int imx471_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx471 *sensor = to_imx471(sd);
	int ret;

	if (sensor->vana_enable_gpio)
		return imx471_guacamole_power_on(sensor);

	ret = regulator_bulk_enable(sensor->num_supplies, sensor->supplies);
	if (ret < 0) {
		dev_err(dev, "failed to enable regulators: %d\n", ret);
		return ret;
	}

	ret = clk_prepare_enable(sensor->img_clk);
	if (ret < 0) {
		regulator_bulk_disable(sensor->num_supplies, sensor->supplies);
		dev_err(dev, "failed to enable imaging clock: %d\n", ret);
		return ret;
	}

	gpiod_set_value_cansleep(sensor->reset_gpio, 0);

	usleep_range(10000, 15000);

	return 0;
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX) && IS_BUILTIN(CONFIG_VIDEO_IMX471)
bool imx471_camx_is_imx520(struct v4l2_subdev *sd)
{
	return to_imx471(sd)->modes == &imx520_mode;
}

int imx471_camx_read_otp(struct v4l2_subdev *sd, void *data, size_t len)
{
	struct imx471 *sensor = to_imx471(sd);
	struct regulator *vif = sensor->supplies[IMX471_SUPPLY_VIF].consumer;
	int ret, disable_ret;

	if (!sensor->eeprom)
		return -ENODEV;
	if (!len || len > SZ_8K)
		return -EINVAL;

	ret = regulator_enable(vif);
	if (ret)
		return ret;
	ret = regmap_bulk_read(sensor->eeprom, 0, data, len);
	disable_ret = regulator_disable(vif);
	return ret ?: disable_ret;
}

int imx471_camx_acquire(struct v4l2_subdev *sd)
{
	struct imx471 *sensor = to_imx471(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->modes != imx471_guacamole_modes && sensor->modes != &imx520_mode)
		return -EOPNOTSUPP;
	if (sensor->camx_state != CAMX_SENSOR_IDLE || v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret)
		return ret;

	sensor->camx_state = CAMX_SENSOR_LEASED;
	WRITE_ONCE(sensor->camx_mode, sensor->modes);
	camx_sensor_set_pad_mode(v4l2_subdev_get_locked_active_state(sd), sensor->camx_mode,
				 imx471_get_format_code(sensor));

	return 0;
}

void imx471_camx_release(struct v4l2_subdev *sd)
{
	struct imx471 *sensor = to_imx471(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->camx_state == CAMX_SENSOR_STREAMING) {
		ret = cci_write(sensor->regmap, IMX471_REG_MODE_SELECT, IMX471_MODE_STANDBY, NULL);
		if (ret)
			dev_warn(sd->dev, "failed to stop CamX stream: %d\n", ret);
	}
	sensor->camx_state = CAMX_SENSOR_IDLE;
	sensor->camx_stream_commands = 0;
	WRITE_ONCE(sensor->camx_mode, NULL);
	camx_sensor_set_pad_mode(v4l2_subdev_get_locked_active_state(sd), sensor->mode,
				 imx471_get_format_code(sensor));
	pm_runtime_put_sync_suspend(sd->dev);
}

int imx471_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected)
{
	if (reg != CCI_REG_ADDR(IMX471_REG_CHIP_ID) || expected != imx471_module_id(to_imx471(sd)))
		return -ENODEV;

	return imx471_identify_module(to_imx471(sd), false);
}

bool imx471_camx_mode_ready(struct v4l2_subdev *sd)
{
	struct imx471 *sensor = to_imx471(sd);

	guard(mutex)(sd->state_lock);
	return sensor->camx_state >= CAMX_SENSOR_CONFIGURED;
}

int imx520_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			  const struct camx_sensor_sequence *seq)
{
	static const u8 init_digest[SHA256_DIGEST_SIZE] = {
		0x32, 0xb7, 0x1b, 0x79, 0x10, 0x10, 0x05, 0x4d,
		0x08, 0x29, 0x77, 0xca, 0x46, 0x4a, 0x19, 0x30,
		0xa4, 0x8a, 0xbb, 0x3b, 0x0d, 0x5a, 0x36, 0xc9,
		0x04, 0x33, 0x3a, 0xfd, 0x57, 0x4a, 0x79, 0xc1,
	};
	struct imx471 *sensor = to_imx471(sd);
	const u8 *digest;
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->modes != &imx520_mode)
		return -ENODEV;
	if (sensor->camx_state == CAMX_SENSOR_IDLE)
		return -EACCES;
	if (sensor->camx_state == CAMX_SENSOR_STREAMING)
		return -EBUSY;

	switch (config) {
	case CAMX_SENSOR_CONFIG_STREAM_ON:
	case CAMX_SENSOR_CONFIG_STREAM_OFF: {
		u8 actual[SHA256_DIGEST_SIZE];

		if (seq->count != 1)
			return -EINVAL;
		sha256((const u8 *)seq->writes, sizeof(seq->writes[0]), actual);
		if (!camx_sensor_stream_matches(config, actual))
			return -EOPNOTSUPP;
		sensor->camx_stream_commands |= BIT(config);
		return 0;
	}
	case CAMX_SENSOR_CONFIG_INIT:
		digest = init_digest;
		break;
	case CAMX_SENSOR_CONFIG_MODE:
		if (sensor->camx_state < CAMX_SENSOR_INITIALIZED)
			return -EPIPE;
		digest = imx520_mode.digest;
		break;
	default:
		return -EOPNOTSUPP;
	}

	sensor->camx_state = CAMX_SENSOR_LEASED;
	ret = camx_sensor_write_sequence(sensor->regmap, seq, digest);
	if (ret)
		return ret;
	sensor->camx_state = config == CAMX_SENSOR_CONFIG_INIT ?
			     CAMX_SENSOR_INITIALIZED : CAMX_SENSOR_CONFIGURED;
	return 0;
}

int imx471_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			  const u8 digest[SHA256_DIGEST_SIZE])
{
	struct imx471 *sensor = to_imx471(sd);
	const struct firmware *fw __free(firmware) = NULL;
	const struct camx_sensor_mode *mode;
	const u8 *data;
	size_t size;
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->modes != imx471_guacamole_modes)
		return -ENODEV;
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
		ret = imx471_get_guacamole_firmware(sensor, &fw);
		if (ret)
			return ret;
		return camx_sensor_configure_bytes(sensor->regmap, fw, IMX471_GUACAMOLE_INIT_BYTES,
						  config, digest, &sensor->camx_state);
	}

	mode = camx_sensor_match_mode(sensor->modes, sensor->num_modes, digest);
	if (!mode)
		return -EOPNOTSUPP;

	if (mode->size) {
		ret = camx_sensor_request_mode(sensor->dev, IMX471_GUACAMOLE_MODES, mode, &fw);
		if (ret)
			return ret;
		data = fw->data + mode->offset;
		size = mode->size;
	} else {
		ret = imx471_get_guacamole_firmware(sensor, &fw);
		if (ret)
			return ret;
		data = fw->data + IMX471_GUACAMOLE_INIT_BYTES;
		size = IMX471_GUACAMOLE_MODE_BYTES;
	}

	sensor->camx_state = CAMX_SENSOR_INITIALIZED;
	ret = camx_sensor_write_byte_settings(sensor->regmap, data, size);
	if (ret)
		return ret;

	WRITE_ONCE(sensor->camx_mode, mode);
	camx_sensor_set_pad_mode(v4l2_subdev_get_locked_active_state(sd), mode,
				 imx471_get_format_code(sensor));
	sensor->camx_state = CAMX_SENSOR_CONFIGURED;
	return 0;
}

int imx471_camx_apply(struct v4l2_subdev *sd, const struct camx_sensor_update *update)
{
	struct imx471 *sensor = to_imx471(sd);

	guard(mutex)(sd->state_lock);
	return camx_sensor_write_update(sensor->regmap, sensor->camx_state, CAMX_EXPOSURE_SONY, update);
}

int imx471_camx_set_stream(struct v4l2_subdev *sd, bool enable)
{
	struct imx471 *sensor = to_imx471(sd);

	guard(mutex)(sd->state_lock);
	return camx_sensor_write_stream(sensor->regmap, IMX471_REG_MODE_SELECT, enable,
					&sensor->camx_state, sensor->camx_stream_commands);
}
#endif

static int imx471_enable_stream(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				u32 pad, u64 streams_mask)
{
	struct imx471 *sensor = to_imx471(sd);
	int ret;

	/* IMX520 requires the validated settings supplied by CamX. */
	if (sensor->modes == &imx520_mode)
		return -EOPNOTSUPP;

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_state != CAMX_SENSOR_IDLE)
		return -EBUSY;
#endif

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;

	ret = imx471_identify_module(sensor, false);
	if (ret)
		goto error_powerdown;

	if (sensor->modes == &imx471_default_mode) {
		ret = cci_multi_reg_write(sensor->regmap, imx471_global_regs,
					  ARRAY_SIZE(imx471_global_regs), NULL);
		if (ret)
			goto error_powerdown;

		ret = cci_multi_reg_write(sensor->regmap, mode_1928x1088_regs,
					  ARRAY_SIZE(mode_1928x1088_regs), NULL);
	} else {
		ret = imx471_write_guacamole_firmware(sensor);
	}

	if (ret) {
		dev_err(sensor->dev, "failed to set mode: %d\n", ret);
		goto error_powerdown;
	}

	ret = cci_write(sensor->regmap, IMX471_REG_DPGA_USE_GLOBAL_GAIN, 1,
			NULL);
	if (ret)
		goto error_powerdown;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrl_handler);
	if (ret)
		goto error_powerdown;

	ret = cci_write(sensor->regmap, IMX471_REG_MODE_SELECT,
			IMX471_MODE_STREAMING, NULL);
	if (ret)
		goto error_powerdown;

	__v4l2_ctrl_grab(sensor->vflip, true);
	__v4l2_ctrl_grab(sensor->hflip, true);

	return ret;

error_powerdown:
	pm_runtime_put_sync_suspend(sensor->dev);

	return ret;
}

static int imx471_disable_stream(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct imx471 *sensor = to_imx471(sd);
	int ret;

	/* IMX520 requires the validated settings supplied by CamX. */
	if (sensor->modes == &imx520_mode)
		return -EOPNOTSUPP;

	ret = cci_write(sensor->regmap, IMX471_REG_MODE_SELECT,
			IMX471_MODE_STANDBY, NULL);

	if (ret) {
		dev_err(sensor->dev,
			"failed to disable stream with return value: %d\n",
			ret);
		pm_runtime_put_sync_suspend(sensor->dev);
	} else {
		pm_runtime_put(sensor->dev);
	}

	__v4l2_ctrl_grab(sensor->vflip, false);
	__v4l2_ctrl_grab(sensor->hflip, false);

	return 0;
}

static const struct v4l2_subdev_video_ops imx471_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx471_pad_ops = {
	.enum_mbus_code = imx471_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx471_set_pad_format,
	.get_selection = imx471_get_selection,
	.enum_frame_size = imx471_enum_frame_size,
	.enum_frame_interval = imx471_enum_frame_interval,
	.get_frame_interval = imx471_get_frame_interval,
	.set_frame_interval = imx471_set_frame_interval,
	.get_frame_desc = imx471_get_frame_desc,
	.get_mbus_config = imx471_get_mbus_config,
	.enable_streams = imx471_enable_stream,
	.disable_streams = imx471_disable_stream,
};

static const struct v4l2_subdev_ops imx471_subdev_ops = {
	.video = &imx471_video_ops,
	.pad = &imx471_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx471_internal_ops = {
	.init_state = imx471_init_state,
};

static int imx471_init_controls(struct imx471 *sensor)
{
	const struct camx_sensor_mode *mode = sensor->mode;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *ctrl_hdlr;
	s64 exposure_max, hblank;
	u64 pixel_rate = mode->pixel_rate;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret) {
		dev_err(sensor->dev, "failed to parse fwnode: %d\n", ret);
		return ret;
	}

	ctrl_hdlr = &sensor->ctrl_handler;
	v4l2_ctrl_handler_init(ctrl_hdlr, 12);

	v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &imx471_ctrl_ops, &props);

	sensor->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, NULL, V4L2_CID_LINK_FREQ,
						 sensor->num_modes - 1, mode->link_freq_index,
						 sensor->link_freqs);
	sensor->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, NULL, V4L2_CID_PIXEL_RATE,
					      pixel_rate, pixel_rate, 1, pixel_rate);

	if (mode == &imx520_mode) {
		if (ctrl_hdlr->error)
			goto error;
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
		sensor->sd.ctrl_handler = ctrl_hdlr;
		return 0;
	}

	sensor->vblank = v4l2_ctrl_new_std(ctrl_hdlr,
					   &imx471_ctrl_ops,
					   V4L2_CID_VBLANK,
					   mode->vts_min - mode->height,
					   IMX471_FLL_MAX - mode->height,
					   1,
					   mode->vts - mode->height);

	hblank = mode->hts - mode->width;
	sensor->hblank = v4l2_ctrl_new_std(ctrl_hdlr, NULL,
					   V4L2_CID_HBLANK, hblank, hblank,
					   1, hblank);

	/* fll >= exposure time + adjust parameter (default value is 18) */
	exposure_max = mode->vts - IMX471_EXPOSURE_MARGIN;
	sensor->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &imx471_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX471_EXPOSURE_MIN, exposure_max,
					     IMX471_EXPOSURE_STEP,
					     IMX471_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(ctrl_hdlr, &imx471_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX471_ANA_GAIN_MIN, IMX471_ANA_GAIN_MAX,
			  IMX471_ANA_GAIN_STEP, IMX471_ANA_GAIN_DEFAULT);

	v4l2_ctrl_new_std(ctrl_hdlr, &imx471_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX471_DGTL_GAIN_MIN, IMX471_DGTL_GAIN_MAX,
			  IMX471_DGTL_GAIN_STEP, IMX471_DGTL_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &imx471_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx471_test_pattern_menu) - 1,
				     0, 0, imx471_test_pattern_menu);

	sensor->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx471_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);

	sensor->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx471_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);

	if (ctrl_hdlr->error) {
		dev_err(sensor->dev, "%s control init failed: %d\n",
			__func__, ctrl_hdlr->error);
		goto error;
	}

	sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;
	sensor->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	sensor->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ctrl_hdlr->error;
}

static int imx471_check_hwcfg(struct imx471 *sensor)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *ep, *fwnode = dev_fwnode(sensor->dev);
	unsigned long link_freq_bitmap;
	struct clk *clk;
	int ret;

	clk = devm_v4l2_sensor_clk_get(sensor->dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(sensor->dev, PTR_ERR(clk),
				     "can't get clock frequency\n");

	if (clk_get_rate(clk) != IMX471_EXT_CLK)
		return dev_err_probe(sensor->dev, -EINVAL,
				     "external clock %lu is not supported\n",
				     clk_get_rate(clk));

	ep = fwnode_graph_get_endpoint_by_id(fwnode, 0, 0, 0);
	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(sensor->dev, ret,
				     "parsing endpoint failed\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 4) {
		ret = dev_err_probe(sensor->dev, -EINVAL,
				    "number of CSI2 data lanes %u is not supported\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes);
		goto done_endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(sensor->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       sensor->link_freqs, sensor->num_modes,
				       &link_freq_bitmap);
	if (ret)
		goto done_endpoint_free;
	sensor->bus = bus_cfg.bus.mipi_csi2;
	sensor->dual_module = sensor->modes == imx471_guacamole_modes &&
			      of_property_match_string(sensor->dev->of_node, "reg-names",
						       "imx520-eeprom") >= 0;
	if (sensor->dual_module)
		ret = v4l2_link_freq_to_bitmap(sensor->dev, bus_cfg.link_frequencies,
					       bus_cfg.nr_of_link_frequencies, imx520_link_freq,
					       ARRAY_SIZE(imx520_link_freq), &link_freq_bitmap);

done_endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int imx471_detect(struct imx471 *sensor, bool guacamole)
{
	unsigned int attempts = guacamole ? 5 : 1;
	int ret;

	for (;;) {
		ret = guacamole ? pm_runtime_resume_and_get(sensor->dev) :
				  imx471_power_on(sensor->dev);
		if (ret)
			return dev_err_probe(sensor->dev, ret, "failed to power on\n");

		ret = imx471_identify_module(sensor, true);
		if (guacamole)
			pm_runtime_put_sync_suspend(sensor->dev);
		if (!ret)
			return 0;

		if (!guacamole)
			imx471_power_off(sensor->dev);
		if (!--attempts || (ret != -ENODEV && ret != -ENXIO &&
				    ret != -EIO && ret != -ETIMEDOUT && ret != -EREMOTEIO))
			return ret;

		/* Allow the front module to discharge as in the vendor probe. */
		dev_warn(sensor->dev, "retrying front sensor identification: %d\n", ret);
		msleep(25);
	}
}

static int imx471_probe(struct i2c_client *client)
{
	struct imx471 *sensor;
	bool guacamole;
	int ret;

	sensor = devm_kzalloc(&client->dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return dev_err_probe(&client->dev, -ENOMEM,
				     "failed to allocate memory\n");

	sensor->dev = &client->dev;
	sensor->modes = device_get_match_data(sensor->dev);
	guacamole = sensor->modes == imx471_guacamole_modes;
	if (guacamole) {
		sensor->link_freqs = imx471_guacamole_link_freqs;
		sensor->num_modes = ARRAY_SIZE(imx471_guacamole_modes);
	} else {
		sensor->modes = &imx471_default_mode;
		sensor->link_freqs = imx471_default_link_freq;
		sensor->num_modes = 1;
	}
	sensor->mode = sensor->modes;

	ret = imx471_check_hwcfg(sensor);
	if (ret)
		return dev_err_probe(sensor->dev, ret,
				     "failed to check hwcfg: %d\n", ret);

	ret = imx471_get_regulators(sensor->dev, sensor);
	if (ret)
		return dev_err_probe(sensor->dev, ret,
				     "failed to get regulators\n");

	sensor->reset_gpio = devm_gpiod_get_optional(sensor->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(sensor->dev, PTR_ERR(sensor->reset_gpio),
				     "failed to get reset gpio\n");

	if (sensor->modes == imx471_guacamole_modes) {
		if (!sensor->reset_gpio)
			return dev_err_probe(sensor->dev, -EINVAL,
					     "reset GPIO is required\n");

		sensor->vana_enable_gpio = devm_gpiod_get(sensor->dev,
							 "vana-enable", GPIOD_OUT_LOW);
		if (IS_ERR(sensor->vana_enable_gpio))
			return dev_err_probe(sensor->dev,
					     PTR_ERR(sensor->vana_enable_gpio),
					     "failed to get analogue enable GPIO\n");
		sensor->vdig_enable_gpio = devm_gpiod_get_optional(sensor->dev, "vdig-enable",
								   GPIOD_OUT_LOW);
		if (IS_ERR(sensor->vdig_enable_gpio))
			return dev_err_probe(sensor->dev, PTR_ERR(sensor->vdig_enable_gpio),
					     "failed to get digital enable GPIO\n");
	}

	sensor->img_clk = devm_v4l2_sensor_clk_get(sensor->dev, NULL);
	if (IS_ERR(sensor->img_clk))
		return dev_err_probe(sensor->dev, PTR_ERR(sensor->img_clk),
				     "failed to get imaging clock\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &imx471_subdev_ops);

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(sensor->dev, PTR_ERR(sensor->regmap),
				     "failed to initialize CCI\n");

	if (guacamole)
		pm_runtime_enable(sensor->dev);

	ret = imx471_detect(sensor, guacamole);
	if (ret) {
		if (guacamole)
			pm_runtime_disable(sensor->dev);
		return ret;
	}

	ret = imx471_attach_eeprom(sensor);
	if (ret) {
		dev_err_probe(sensor->dev, ret, "failed to attach module EEPROM\n");
		goto error_power_off;
	}

	ret = imx471_init_controls(sensor);
	if (ret) {
		dev_err_probe(sensor->dev, ret, "failed to init controls: %d\n",
			      ret);
		goto error_power_off;
	}

	sensor->sd.internal_ops = &imx471_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret) {
		dev_err_probe(sensor->dev, ret,
			      "failed to init entity pads: %d\n", ret);
		goto error_v4l2_ctrl_handler_free;
	}

	sensor->sd.state_lock = sensor->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret < 0) {
		dev_err_probe(sensor->dev, ret, "failed to init subdev: %d\n",
			      ret);
		goto error_media_entity_pm;
	}

	if (!guacamole) {
		pm_runtime_set_active(sensor->dev);
		pm_runtime_enable(sensor->dev);
	}

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret < 0)
		goto error_v4l2_subdev_cleanup;

	if (!guacamole)
		pm_runtime_idle(sensor->dev);

	return 0;

error_v4l2_subdev_cleanup:
	if (!guacamole) {
		pm_runtime_disable(sensor->dev);
		pm_runtime_set_suspended(sensor->dev);
	}
	v4l2_subdev_cleanup(&sensor->sd);

error_media_entity_pm:
	media_entity_cleanup(&sensor->sd.entity);

error_v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(sensor->sd.ctrl_handler);

error_power_off:
	if (guacamole)
		pm_runtime_disable(sensor->dev);
	else
		imx471_power_off(sensor->dev);

	return ret;
}

static void imx471_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_disable(&client->dev);

	if (!pm_runtime_status_suspended(&client->dev)) {
		imx471_power_off(&client->dev);
		pm_runtime_set_suspended(&client->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx471_pm_ops, imx471_power_off,
				 imx471_power_on, NULL);

static const struct acpi_device_id imx471_acpi_ids[] __maybe_unused = {
	{ "SONY471A" },
	{ "TBE20A0" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(acpi, imx471_acpi_ids);

static const struct of_device_id imx471_of_match[] = {
	{ .compatible = "oneplus,guacamole-imx471", .data = imx471_guacamole_modes },
	{ .compatible = "sony,imx471" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, imx471_of_match);
MODULE_FIRMWARE(IMX471_GUACAMOLE_FW);
MODULE_FIRMWARE(IMX471_GUACAMOLE_MODES);

static struct i2c_driver imx471_i2c_driver = {
	.driver = {
		.name = "imx471",
		.acpi_match_table = ACPI_PTR(imx471_acpi_ids),
		.of_match_table = imx471_of_match,
		.pm = pm_sleep_ptr(&imx471_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = imx471_probe,
	.remove = imx471_remove,
};
module_i2c_driver(imx471_i2c_driver);

MODULE_AUTHOR("Jimmy Su <jimmy.su@intel.com>");
MODULE_AUTHOR("Serin Yeh <serin.yeh@intel.com>");
MODULE_AUTHOR("Kate Hsuan <hpa@redhat.com>");
MODULE_DESCRIPTION("Sony imx471 sensor driver");
MODULE_LICENSE("GPL");
