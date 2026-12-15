// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX586 sensor driver for the OnePlus 7 and 7 Pro modules.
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
#include <linux/slab.h>
#include <linux/unaligned.h>

#include <media/i2c/imx586.h>
#include <media/mipi-csi2.h>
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
#define IMX586_TRIOS		3
#define IMX586_RAW_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define IMX586_VTS_MAX		65535
#define IMX586_EXPOSURE_MARGIN	48
#define IMX586_GAIN_MIN		112
#define IMX586_GAIN_MAX		1008

#define IMX586_VANA_UV		3300000
#define IMX586_VDIG_UV		1104000
#define IMX586_VDIG_LOAD_UA	1100000
#define IMX586_SETTLE_US		1000

#define IMX586_EEPROM_SIZE	(SZ_4K + SZ_8K)

#define IMX586_FIRMWARE		"sony/imx586-guacamole.bin"
#define IMX586_MODE_FIRMWARE	"sony/imx586-guacamole-modes.bin"
#define IMX586_SEAMLESS_FIRMWARE	"sony/imx586-guacamole-seamless.bin"
#define IMX586_SEAMLESS_VT	725760000
#define IMX586_SEAMLESS_LINK	698400000
#define IMX586_INIT_WRITES	1710
#define IMX586_MODE_WRITES	100
#define IMX586_INIT_BYTES	(IMX586_INIT_WRITES * CAMX_SENSOR_FW_BYTE_WRITE_SIZE)
#define IMX586_MODE_BYTES	(IMX586_MODE_WRITES * CAMX_SENSOR_FW_BYTE_WRITE_SIZE)
#define IMX586_FIRMWARE_SIZE	(IMX586_INIT_BYTES + IMX586_MODE_BYTES)

static const u8 imx586_firmware_sha256[SHA256_DIGEST_SIZE] = {
	0x6c, 0x95, 0x97, 0x63, 0x34, 0x0f, 0x80, 0x9d,
	0x91, 0x58, 0x9d, 0x0a, 0x2d, 0x13, 0x1a, 0xff,
	0x64, 0x53, 0x13, 0x8d, 0x92, 0x71, 0xe5, 0xb1,
	0x73, 0xe5, 0x53, 0xfd, 0x64, 0x94, 0x6d, 0xdb,
};

enum imx586_mode_id {
	IMX586_MODE_BINNED,
	IMX586_MODE_BINNED_HFR,
	IMX586_MODE_2000X1128,
	IMX586_MODE_1296X736,
	IMX586_MODE_2000X1500,
	IMX586_MODE_QHDR,
	IMX586_MODE_CROP,
	IMX586_MODE_QUAD,
	IMX586_MODE_BINNED_840MHZ,
};

static const s64 imx586_link_freq_menu[] = {
	842400000,
	1422400000,
	1056000000,
	1024000000,
	680000000,
	1312000000,
	2332800000,
	840000000,
	IMX586_SEAMLESS_LINK,
};

static const struct camx_sensor_mode imx586_modes[] = {
	[IMX586_MODE_BINNED] = {
		.width = 4000,
		.height = 3000,
		.hts = 7872,
		.vts = 3695,
		.vts_min = 3695,
		.pixel_rate = 875520000,
		.crop = { 0, 0, 8000, 6000 },
		.link_freq_index = 0,
		.digest = {
			0x20, 0x35, 0x95, 0xdc, 0xfb, 0x73, 0x2f, 0x8e,
			0x6a, 0x96, 0x1e, 0x72, 0x61, 0x9b, 0xef, 0x98,
			0x08, 0xdd, 0x79, 0x61, 0x4e, 0x26, 0x08, 0x34,
			0xd6, 0xf3, 0xd0, 0xa7, 0xce, 0xda, 0xd9, 0x09,
		},
	},
	[IMX586_MODE_BINNED_HFR] = {
		.width = 4000,
		.height = 3000,
		.hts = 7872,
		.vts = 3072,
		.vts_min = 3072,
		.pixel_rate = 1451520000,
		.crop = { 0, 0, 8000, 6000 },
		.link_freq_index = 1,
		.offset = 0,
		.size = 294,
		.digest = {
			0xc4, 0x3b, 0x82, 0xce, 0x17, 0x53, 0xcd, 0xdc,
			0x2a, 0xf5, 0xb3, 0x8b, 0x27, 0x8a, 0x0f, 0xc1,
			0x20, 0x97, 0x8b, 0x70, 0x38, 0x25, 0x52, 0x6e,
			0xdc, 0x5b, 0xf6, 0x9f, 0xc6, 0x0b, 0x2b, 0x47,
		},
	},
	[IMX586_MODE_2000X1128] = {
		.width = 2000,
		.height = 1128,
		.hts = 5376,
		.vts = 1190,
		.vts_min = 1190,
		.pixel_rate = 1536000000,
		.crop = { 0, 744, 8000, 4512 },
		.link_freq_index = 2,
		.offset = 294,
		.size = 297,
		.digest = {
			0xa9, 0x40, 0x9b, 0x40, 0xfa, 0xe0, 0x58, 0xdc,
			0xff, 0x76, 0x4b, 0xcc, 0x18, 0xe8, 0x43, 0x2b,
			0x6c, 0x8b, 0x15, 0x14, 0xe4, 0xb2, 0xa6, 0x96,
			0x68, 0x36, 0x14, 0xa7, 0x06, 0x11, 0xaf, 0xf2,
		},
	},
	[IMX586_MODE_1296X736] = {
		.width = 1296,
		.height = 736,
		.hts = 4496,
		.vts = 796,
		.vts_min = 796,
		.pixel_rate = 1720320000,
		.crop = { 1408, 1528, 5184, 2944 },
		.link_freq_index = 3,
		.offset = 591,
		.size = 297,
		.digest = {
			0xeb, 0x98, 0xc3, 0x39, 0x35, 0xa5, 0x48, 0x1c,
			0x23, 0x1e, 0xff, 0xc1, 0xe3, 0x27, 0x26, 0x12,
			0x7c, 0xaa, 0xf1, 0x9c, 0xe1, 0xde, 0xed, 0xc7,
			0x4a, 0xfe, 0x5d, 0x8b, 0x54, 0xee, 0x93, 0x55,
		},
	},
	[IMX586_MODE_2000X1500] = {
		.width = 2000,
		.height = 1500,
		.hts = 5376,
		.vts = 1570,
		.vts_min = 1570,
		.pixel_rate = 1013760000,
		.crop = { 0, 0, 8000, 6000 },
		.link_freq_index = 4,
		.offset = 888,
		.size = 297,
		.digest = {
			0x7b, 0x32, 0x52, 0x02, 0x38, 0xcb, 0x37, 0x6f,
			0x14, 0x26, 0x60, 0x9a, 0x96, 0x2f, 0x0f, 0x33,
			0xb1, 0xff, 0x64, 0xa5, 0x39, 0xcd, 0xbd, 0x78,
			0xdc, 0x56, 0x64, 0x1a, 0x21, 0x0b, 0x2d, 0x89,
		},
	},
	[IMX586_MODE_QHDR] = {
		.width = 4000,
		.height = 3000,
		.hts = 9440,
		.vts = 6062,
		.vts_min = 6062,
		.pixel_rate = 1336320000,
		.crop = { 0, 0, 8000, 6000 },
		.link_freq_index = 5,
		.offset = 1185,
		.size = 663,
		.digest = {
			0xbb, 0x38, 0xb6, 0x2e, 0x7b, 0xd7, 0xb9, 0x11,
			0x76, 0x2f, 0x56, 0x78, 0x4e, 0x0c, 0xd5, 0x55,
			0xd9, 0x75, 0xd2, 0x1c, 0x9e, 0xb2, 0x0a, 0x43,
			0x2e, 0x29, 0xfa, 0x9e, 0x71, 0x8b, 0x99, 0x72,
		},
	},
	[IMX586_MODE_CROP] = {
		.width = 4000,
		.height = 3000,
		.hts = 9440,
		.vts = 3081,
		.vts_min = 3081,
		.pixel_rate = 875520000,
		.crop = { 2000, 1500, 4000, 3000 },
		.link_freq_index = 0,
		.offset = 1848,
		.size = 282,
		.digest = {
			0x25, 0x98, 0xcf, 0x92, 0x55, 0x1d, 0x1b, 0xbe,
			0x08, 0x14, 0x8a, 0x7e, 0xdc, 0xe0, 0xb6, 0xe1,
			0xe6, 0xd7, 0x1d, 0x40, 0xa3, 0xfd, 0x6a, 0x23,
			0xcf, 0xbd, 0x2e, 0x0a, 0xbc, 0x25, 0x96, 0xaf,
		},
	},
	[IMX586_MODE_QUAD] = {
		.width = 8000,
		.height = 6000,
		.hts = 9440,
		.vts = 6060,
		.vts_min = 6060,
		.pixel_rate = 1620480000,
		.crop = { 0, 0, 8000, 6000 },
		.link_freq_index = 6,
		.offset = 2130,
		.size = 282,
		.digest = {
			0x62, 0x90, 0xb2, 0xb4, 0x8f, 0xe0, 0xd0, 0x06,
			0x43, 0x96, 0x16, 0xea, 0xa8, 0xa3, 0x9c, 0xca,
			0xa3, 0x18, 0xa8, 0x08, 0x11, 0xed, 0x29, 0xfa,
			0x67, 0xe5, 0x59, 0x5b, 0x6c, 0x19, 0x46, 0x25,
		},
	},
	[IMX586_MODE_BINNED_840MHZ] = {
		.width = 4000,
		.height = 3000,
		.hts = 7872,
		.vts = 3576,
		.vts_min = 3576,
		.pixel_rate = 844800000,
		.crop = { 0, 0, 8000, 6000 },
		.link_freq_index = 7,
		.offset = 2412,
		.size = 300,
		.digest = {
			0xc1, 0x96, 0xe0, 0xda, 0xf1, 0xc3, 0xbe, 0xbe,
			0x6c, 0x30, 0xf2, 0x8d, 0x81, 0xc7, 0x3a, 0x40,
			0x60, 0xa5, 0x96, 0x17, 0xe0, 0xe4, 0x95, 0x99,
			0x84, 0x20, 0x38, 0x0e, 0x08, 0xc8, 0xff, 0x00,
		},
	},
};

struct imx586 {
	struct device *dev;
	struct regmap *regmap;
	struct regmap *eeprom;
	struct nvmem_device *otp;
	bool standalone;
	struct clk *xclk;
	struct regulator *vana;
	struct regulator *vdig;
	struct regulator *vif;
	struct gpio_desc *reset;
	struct gpio_desc *vdig_enable;
	struct gpio_desc *vana_enable;
	struct gpio_desc *vana2_enable;
	struct gpio_desc *power_enable;
	const struct camx_sensor_mode *mode;
	struct v4l2_mbus_config_mipi_csi2 bus;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	bool streaming;
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	const struct camx_sensor_mode *camx_mode;
	const struct firmware *seamless_firmware;
	enum camx_sensor_state camx_state;
	int seamless_error;
	u16 camx_hts;
	u8 camx_stream_commands;
	bool camx_retimed;
	bool camx_hdr_stats;
	bool camx_needs_mode;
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

static int imx586_get_firmware(struct imx586 *sensor, const struct firmware **fw)
{
	int ret;

	ret = request_firmware_direct(fw, IMX586_FIRMWARE, sensor->dev);
	if (ret)
		return ret;

	return imx586_validate_firmware(*fw);
}

static int imx586_write_init(struct imx586 *sensor, const struct firmware *fw,
			     bool include_mode, const u8 *digest)
{
	struct firmware table = {
		.size = include_mode ? fw->size : IMX586_INIT_BYTES,
		.data = fw->data,
	};
	u8 *settings __free(kfree) = NULL;

	/* The standalone module omits the Pro mirror and flip command. */
	if (sensor->standalone) {
		const size_t stride = CAMX_SENSOR_FW_BYTE_WRITE_SIZE;
		size_t offset;

		for (offset = 0; offset < IMX586_INIT_BYTES; offset += stride)
			if (get_unaligned_be16(fw->data + offset) == 0x0101)
				break;
		if (offset == IMX586_INIT_BYTES || fw->data[offset + 2] != 3)
			return -EBADMSG;

		table.size -= stride;
		settings = kmalloc(table.size, GFP_KERNEL);
		if (!settings)
			return -ENOMEM;
		memcpy(settings, fw->data, offset);
		memcpy(settings + offset, fw->data + offset + stride, table.size - offset);
		table.data = settings;
	}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (digest)
		return camx_sensor_configure_bytes(sensor->regmap, &table, table.size,
						   CAMX_SENSOR_CONFIG_INIT, digest,
						   &sensor->camx_state);
#endif

	return camx_sensor_write_byte_settings(sensor->regmap, table.data, table.size);
}

static const struct camx_sensor_mode *imx586_active_mode(struct imx586 *sensor)
{
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	const struct camx_sensor_mode *mode = READ_ONCE(sensor->camx_mode);

	if (mode)
		return mode;
#endif

	return READ_ONCE(sensor->mode);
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
enum imx586_transition_id {
	IMX586_IHDR_ON,
	IMX586_IHDR_OFF,
	IMX586_IZOOM_ON,
	IMX586_IZOOM_OFF,
};

static const struct imx586_transition {
	u16 hts;
	u16 offset;
	u16 size;
	u8 digest[SHA256_DIGEST_SIZE];
} imx586_transitions[] = {
	[IMX586_IHDR_ON] = {
		.hts = 9440,
		.offset = 0,
		.size = 1161,
		.digest = {
			0x0a, 0x94, 0x78, 0x7f, 0x1d, 0xce, 0x0a, 0x82,
			0x20, 0xc2, 0x64, 0x23, 0xa5, 0x0b, 0x50, 0xf9,
			0xc3, 0xd0, 0x28, 0xbc, 0xd1, 0x30, 0x35, 0x9a,
			0x85, 0x5a, 0xc0, 0xc8, 0x9f, 0x6a, 0x7c, 0x11,
		},
	},
	[IMX586_IHDR_OFF] = {
		.hts = 7872,
		.offset = 1161,
		.size = 123,
		.digest = {
			0x88, 0xaf, 0x18, 0x23, 0x2c, 0xd8, 0x64, 0x16,
			0x6d, 0xfb, 0x26, 0x38, 0xb3, 0x47, 0x82, 0xfe,
			0xee, 0xb3, 0x87, 0x64, 0x36, 0xfd, 0x78, 0x08,
			0x6a, 0xb8, 0xe7, 0x26, 0x54, 0xbe, 0x53, 0xd1,
		},
	},
	[IMX586_IZOOM_ON] = {
		.hts = 9440,
		.offset = 1284,
		.size = 141,
		.digest = {
			0x31, 0x9d, 0xc4, 0x5b, 0x7e, 0x61, 0xaa, 0xf6,
			0xbd, 0xe3, 0xbc, 0xad, 0xcc, 0xa9, 0xdb, 0x0e,
			0x42, 0x58, 0x7a, 0x0d, 0x6f, 0x9d, 0xb8, 0xc1,
			0x02, 0xea, 0xab, 0x43, 0x50, 0x1c, 0x64, 0x55,
		},
	},
	[IMX586_IZOOM_OFF] = {
		.hts = 7872,
		.offset = 1425,
		.size = 141,
		.digest = {
			0x0d, 0x40, 0x4c, 0x16, 0x23, 0x7a, 0x33, 0x80,
			0xcd, 0xdf, 0x15, 0x55, 0xec, 0x8e, 0xd1, 0x96,
			0x5b, 0xf4, 0x3d, 0xeb, 0x97, 0xbb, 0xfa, 0xd6,
			0x7d, 0xf6, 0xee, 0x7a, 0xe4, 0x8c, 0xed, 0x65,
		},
	},
};

#define IMX586_SEAMLESS_FW_SIZE	1566

static bool imx586_can_switch(const struct camx_sensor_mode *mode)
{
	return mode == &imx586_modes[IMX586_MODE_BINNED] ||
	       mode == &imx586_modes[IMX586_MODE_BINNED_840MHZ];
}

static int imx586_load_seamless_firmware(struct imx586 *sensor)
{
	const struct firmware *fw;
	unsigned int i;
	int ret;

	if (sensor->seamless_firmware)
		return 0;

	ret = request_firmware_direct(&fw, IMX586_SEAMLESS_FIRMWARE, sensor->dev);
	if (ret)
		return ret;
	if (fw->size != IMX586_SEAMLESS_FW_SIZE)
		goto invalid;

	for (i = 0; i < ARRAY_SIZE(imx586_transitions); i++) {
		const struct imx586_transition *transition = &imx586_transitions[i];

		if (!camx_sensor_byte_settings_match(fw->data + transition->offset, transition->size,
						     transition->digest))
			goto invalid;
	}

	sensor->seamless_firmware = fw;
	return 0;

invalid:
	release_firmware(fw);
	return -EKEYREJECTED;
}

static const struct imx586_transition *imx586_match_transition(const u8 *digest)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(imx586_transitions); i++) {
		if (!memcmp(imx586_transitions[i].digest, digest, SHA256_DIGEST_SIZE))
			return &imx586_transitions[i];
	}
	return NULL;
}

int imx586_camx_acquire(struct v4l2_subdev *sd)
{
	struct imx586 *sensor = to_imx586(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->camx_state != CAMX_SENSOR_IDLE || sensor->streaming)
		return -EBUSY;

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret)
		return ret;

	WRITE_ONCE(sensor->camx_mode, &imx586_modes[0]);
	camx_sensor_set_pad_mode(v4l2_subdev_get_locked_active_state(sd), sensor->camx_mode,
				 IMX586_RAW_CODE);
	sensor->camx_state = CAMX_SENSOR_LEASED;

	return 0;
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
	WRITE_ONCE(sensor->camx_mode, NULL);
	WRITE_ONCE(sensor->camx_retimed, false);
	sensor->camx_hdr_stats = false;
	sensor->camx_needs_mode = false;
	release_firmware(sensor->seamless_firmware);
	sensor->seamless_firmware = NULL;
	sensor->seamless_error = 0;
	camx_sensor_set_pad_mode(v4l2_subdev_get_locked_active_state(sd), sensor->mode,
				 IMX586_RAW_CODE);
	pm_runtime_put_sync_suspend(sd->dev);
}

int imx586_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected)
{
	if (reg != CCI_REG_ADDR(IMX586_REG_CHIP_ID) || expected != IMX586_CHIP_ID)
		return -ENODEV;

	return imx586_identify_module(to_imx586(sd));
}

bool imx586_camx_mode_ready(struct v4l2_subdev *sd)
{
	struct imx586 *sensor = to_imx586(sd);

	guard(mutex)(sd->state_lock);
	return sensor->camx_state >= CAMX_SENSOR_CONFIGURED && !sensor->camx_needs_mode;
}

struct imx586_correction {
	u16 offset;
	u16 bank_size;
	u16 base[2];
};

/* Offsets use the module NVMEM layout, which skips the telephoto data. */
static const struct imx586_correction imx586_corrections[] = {
	{ .offset = 0x0afa, .bank_size = 192, .base = { 0x7510, 0x7600 } }, /* LRC */
	{ .offset = 0x2068, .bank_size = 2304, .base = { 0x7f00 } }, /* QSC */
};

static int imx586_write_correction(struct imx586 *sensor, const u8 *digest)
{
	unsigned int i;

	if (sensor->standalone || sensor->camx_state != CAMX_SENSOR_CONFIGURED ||
	    !sensor->otp)
		return -EOPNOTSUPP;

	for (i = 0; i < ARRAY_SIZE(imx586_corrections); i++) {
		u8 *data __free(kfree) = NULL;
		u8 *values __free(kfree) = NULL;
		const struct imx586_correction *table = &imx586_corrections[i];
		size_t count = table->bank_size * (table->base[1] ? 2 : 1);
		size_t bytes = count * CAMX_SENSOR_FW_BYTE_WRITE_SIZE;
		unsigned int j;
		int ret;

		data = kmalloc(bytes, GFP_KERNEL);
		values = kmalloc(count, GFP_KERNEL);
		if (!data || !values)
			return -ENOMEM;

		ret = imx586_camx_read_otp(&sensor->sd, table->offset, values, count);
		if (ret)
			return ret;

		for (j = 0; j < count; j++) {
			u8 *entry = data + j * CAMX_SENSOR_FW_BYTE_WRITE_SIZE;
			u16 base = table->base[j / table->bank_size];

			put_unaligned_be16(base + j % table->bank_size, entry);
			entry[2] = values[j];
		}

		if (camx_sensor_byte_settings_match(data, bytes, digest))
			return camx_sensor_write_byte_settings(sensor->regmap, data, bytes);
	}

	return -EOPNOTSUPP;
}

int imx586_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			  const u8 digest[SHA256_DIGEST_SIZE])
{
	struct imx586 *sensor = to_imx586(sd);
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
		ret = imx586_get_firmware(sensor, &fw);
		if (ret)
			return ret;
		return imx586_write_init(sensor, fw, false, digest);
	}

	mode = camx_sensor_match_mode(imx586_modes, ARRAY_SIZE(imx586_modes), digest);
	if (!mode && config == CAMX_SENSOR_CONFIG_MODE)
		return imx586_write_correction(sensor, digest);
	if (!mode || (sensor->standalone && mode == &imx586_modes[IMX586_MODE_QHDR]))
		return -EOPNOTSUPP;

	if (mode->size) {
		ret = camx_sensor_request_mode(sensor->dev, IMX586_MODE_FIRMWARE, mode, &fw);
		if (ret)
			return ret;
		data = fw->data + mode->offset;
		size = mode->size;
	} else {
		ret = imx586_get_firmware(sensor, &fw);
		if (ret)
			return ret;
		data = fw->data + IMX586_INIT_BYTES;
		size = IMX586_MODE_BYTES;
	}

	sensor->camx_state = CAMX_SENSOR_INITIALIZED;
	ret = camx_sensor_write_byte_settings(sensor->regmap, data, size);
	if (ret)
		return ret;

	if (imx586_can_switch(mode))
		sensor->seamless_error = imx586_load_seamless_firmware(sensor);
	WRITE_ONCE(sensor->camx_mode, mode);
	WRITE_ONCE(sensor->camx_retimed, false);
	sensor->camx_hts = mode->hts;
	sensor->camx_hdr_stats = false;
	sensor->camx_needs_mode = false;
	camx_sensor_set_pad_mode(v4l2_subdev_get_locked_active_state(sd), mode, IMX586_RAW_CODE);
	sensor->camx_state = CAMX_SENSOR_CONFIGURED;
	return 0;
}

int imx586_camx_apply(struct v4l2_subdev *sd, const struct camx_sensor_update *update)
{
	const struct imx586_transition *transitions[CAMX_SENSOR_MAX_TRANSITIONS];
	struct imx586 *sensor = to_imx586(sd);
	struct camx_sensor_exposure exposure;
	struct v4l2_subdev_state *state;
	struct v4l2_fract *interval;
	unsigned int count = update->num_transitions;
	unsigned int i;
	u32 pixel_rate;
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->camx_state < CAMX_SENSOR_CONFIGURED || sensor->camx_needs_mode)
		return -EPIPE;
	if (count > ARRAY_SIZE(transitions))
		return -EINVAL;

	/* A gain-only request must not change the active frame interval. */
	if (!count && update->count == CAMX_IMX586_WB_BYTES) {
		if (!camx_imx586_parse_wb(update->writes, exposure.wb))
			return -EINVAL;
		return regmap_bulk_write(sensor->regmap, CAMX_IMX586_WB_BASE, exposure.wb,
					 sizeof(exposure.wb));
	}

	ret = camx_sensor_parse_exposure(CAMX_EXPOSURE_IMX586, update, &exposure);
	if (ret)
		return ret;

	if (count) {
		if (!imx586_can_switch(sensor->camx_mode))
			return -EOPNOTSUPP;
		for (i = 0; i < count; i++) {
			transitions[i] = imx586_match_transition(update->transition_digest[i]);
			if (!transitions[i])
				return -EOPNOTSUPP;
		}
		if (!sensor->seamless_firmware)
			return sensor->seamless_error ?: -ENOENT;
	}

	for (i = 0; i < count; i++) {
		const struct imx586_transition *transition = transitions[i];

		ret = camx_sensor_write_byte_settings(sensor->regmap,
						     sensor->seamless_firmware->data +
						     transition->offset, transition->size);
		if (ret)
			goto standby;
	}

	ret = camx_sensor_write_exposure(sensor->regmap, CAMX_EXPOSURE_IMX586, &exposure);
	if (ret) {
		if (count)
			goto standby;
		return ret;
	}

	state = v4l2_subdev_get_locked_active_state(sd);
	for (i = 0; i < count; i++) {
		enum imx586_transition_id id = transitions[i] - imx586_transitions;

		sensor->camx_hts = transitions[i]->hts;
		if (id == IMX586_IHDR_ON || id == IMX586_IHDR_OFF) {
			WRITE_ONCE(sensor->camx_retimed, true);
			sensor->camx_hdr_stats = id == IMX586_IHDR_ON;
		} else {
			*v4l2_subdev_state_get_crop(state, 0) =
				imx586_modes[id == IMX586_IZOOM_ON ?
					     IMX586_MODE_CROP : IMX586_MODE_BINNED].crop;
		}
	}

	interval = v4l2_subdev_state_get_interval(state, 0);
	pixel_rate = sensor->camx_retimed ? IMX586_SEAMLESS_VT : sensor->camx_mode->pixel_rate;
	interval->numerator = sensor->camx_hts * exposure.frame;
	interval->denominator = pixel_rate >> exposure.shift;
	return 0;

standby:
	/* A partial switch requires reapplying the complete mode in standby. */
	sensor->camx_needs_mode = true;
	if (!cci_write(sensor->regmap, IMX586_REG_STREAM, 0, NULL))
		sensor->camx_state = CAMX_SENSOR_INITIALIZED;

	return ret;
}

int imx586_camx_set_stream(struct v4l2_subdev *sd, bool enable)
{
	struct imx586 *sensor = to_imx586(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (enable && sensor->camx_needs_mode)
		return -EPIPE;

	ret = camx_sensor_write_stream(sensor->regmap, IMX586_REG_STREAM, enable,
				       &sensor->camx_state, sensor->camx_stream_commands);
	if (!ret && !enable && sensor->camx_needs_mode)
		sensor->camx_state = CAMX_SENSOR_INITIALIZED;

	return ret;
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

int imx586_camx_read_telephoto_otp(struct v4l2_subdev *sd, void *data, size_t len)
{
	struct imx586 *sensor = to_imx586(sd);
	int ret, disable_ret;

	if (!sensor->otp || sensor->standalone)
		return -ENODEV;
	if (!len || len > SZ_8K)
		return -EINVAL;

	/* The shared EEPROM's telephoto range only needs the I/O rail. */
	ret = regulator_enable(sensor->vif);
	if (ret)
		return ret;
	ret = regmap_bulk_read(sensor->eeprom, 0, data, len);
	disable_ret = regulator_disable(sensor->vif);

	return ret ?: disable_ret;
}
#endif

static int imx586_read_otp(void *priv, unsigned int offset, void *val, size_t bytes)
{
	struct imx586 *sensor = priv;
	u8 *data = val;
	size_t size = sensor->standalone ? SZ_8K : IMX586_EEPROM_SIZE;
	size_t count;
	int ret;

	if (offset >= size || bytes > size - offset)
		return -EINVAL;
	if (!bytes)
		return 0;

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;

	/* The standalone module has a contiguous 8 KiB EEPROM. */
	if (sensor->standalone) {
		ret = regmap_bulk_read(sensor->eeprom, offset, data, bytes);
		goto put_pm;
	}

	/* The Pro skips the telephoto data at 0x1000-0x1fff. */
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
		.size = sensor->standalone ? SZ_8K : IMX586_EEPROM_SIZE,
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
	if (ret || addr != (sensor->standalone ? IMX586_GUACAMOLEB_EEPROM_ADDR :
					 IMX586_PRO_EEPROM_ADDR))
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
	unsigned int frame_length = sensor->mode->height + sensor->vblank->val;
	unsigned int exposure_max = frame_length - IMX586_EXPOSURE_MARGIN;
	int ret;

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_state != CAMX_SENSOR_IDLE)
		return -EBUSY;
#endif

	if (ctrl->id == V4L2_CID_VBLANK) {
		ret = __v4l2_ctrl_modify_range(sensor->exposure, 1, exposure_max, 1,
					       sensor->mode->vts - IMX586_EXPOSURE_MARGIN);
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
	const struct camx_sensor_mode *mode = sensor->mode;
	s64 hblank = mode->hts - mode->width;
	s64 vblank = mode->vts - mode->height;
	s64 exposure = mode->vts - IMX586_EXPOSURE_MARGIN;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	ret = v4l2_ctrl_handler_init(ctrls, 8);
	if (ret)
		return ret;

	v4l2_ctrl_new_fwnode_properties(ctrls, NULL, &props);
	sensor->link_freq = v4l2_ctrl_new_int_menu(ctrls, NULL, V4L2_CID_LINK_FREQ,
						 ARRAY_SIZE(imx586_link_freq_menu) - 1,
						 mode->link_freq_index, imx586_link_freq_menu);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->pixel_rate = v4l2_ctrl_new_std(ctrls, NULL, V4L2_CID_PIXEL_RATE,
					      mode->pixel_rate, mode->pixel_rate, 1,
					      mode->pixel_rate);
	sensor->hblank = v4l2_ctrl_new_std(ctrls, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->vblank = v4l2_ctrl_new_std(ctrls, &imx586_ctrl_ops, V4L2_CID_VBLANK,
					   vblank, IMX586_VTS_MAX - mode->height, 1, vblank);
	sensor->exposure = v4l2_ctrl_new_std(ctrls, &imx586_ctrl_ops, V4L2_CID_EXPOSURE,
					     1, exposure, 1, exposure);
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
	int vdig_uv = sensor->standalone ? GUACAMOLEB_VDIG_INPUT_UV : IMX586_VDIG_UV;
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
	ret = regulator_set_voltage(sensor->vdig, vdig_uv, vdig_uv);
	if (ret)
		goto close_vana2_gate;
	ret = regulator_set_load(sensor->vdig, IMX586_VDIG_LOAD_UA);
	if (ret)
		goto release_vdig;
	ret = regulator_enable(sensor->vdig);
	if (ret)
		goto release_vdig_load;
	ret = gpiod_set_value_cansleep(sensor->vdig_enable, 1);
	if (ret)
		goto close_vdig_gate;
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
close_vdig_gate:
	gpiod_set_value_cansleep(sensor->vdig_enable, 0);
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
	gpiod_set_value_cansleep(sensor->vdig_enable, 0);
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
	const struct camx_sensor_mode *mode = sensor->mode;
	const struct firmware *fw __free(firmware) = NULL;
	const struct firmware *mode_fw __free(firmware) = NULL;
	int ret;

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_state != CAMX_SENSOR_IDLE)
		return -EBUSY;
#endif

	/* The standalone QHDR sequence carries a module-specific table. */
	if (sensor->standalone && mode == &imx586_modes[IMX586_MODE_QHDR])
		return -EOPNOTSUPP;

	ret = imx586_get_firmware(sensor, &fw);
	if (ret)
		return ret;

	if (mode->size) {
		ret = camx_sensor_request_mode(sensor->dev, IMX586_MODE_FIRMWARE, mode, &mode_fw);
		if (ret)
			return ret;
	}

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;

	ret = imx586_write_init(sensor, fw, !mode_fw, NULL);
	if (!ret && mode_fw)
		ret = camx_sensor_write_byte_settings(sensor->regmap, mode_fw->data + mode->offset,
						     mode->size);
	if (!ret)
		ret = imx586_update_timing(sensor, mode->height + sensor->vblank->val);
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
	static const enum imx586_mode_id sizes[] = {
		IMX586_MODE_BINNED, IMX586_MODE_2000X1128, IMX586_MODE_1296X736,
		IMX586_MODE_2000X1500, IMX586_MODE_QUAD,
	};
	const struct camx_sensor_mode *mode;

	if (size->index >= ARRAY_SIZE(sizes) || size->code != IMX586_RAW_CODE)
		return -EINVAL;

	mode = &imx586_modes[sizes[size->index]];
	size->min_width = size->max_width = mode->width;
	size->min_height = size->max_height = mode->height;
	return 0;
}

static int imx586_enum_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval_enum *fie)
{
	if (fie->code != IMX586_RAW_CODE)
		return -EINVAL;

	return camx_sensor_enum_intervals(imx586_modes, ARRAY_SIZE(imx586_modes), fie);
}

static bool imx586_mode_busy(struct imx586 *sensor)
{
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (sensor->camx_state != CAMX_SENSOR_IDLE)
		return true;
#endif

	return sensor->streaming;
}

static void imx586_set_mode(struct imx586 *sensor, const struct camx_sensor_mode *mode)
{
	s64 hblank = mode->hts - mode->width;
	s64 vblank = mode->vts - mode->height;
	s64 exposure = mode->vts - IMX586_EXPOSURE_MARGIN;

	if (sensor->mode == mode)
		return;

	WRITE_ONCE(sensor->mode, mode);
	__v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq_index);
	__v4l2_ctrl_modify_range(sensor->pixel_rate, mode->pixel_rate, mode->pixel_rate, 1,
				 mode->pixel_rate);
	__v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank, 1, hblank);
	__v4l2_ctrl_modify_range(sensor->vblank, vblank, IMX586_VTS_MAX - mode->height, 1,
				 vblank);
	__v4l2_ctrl_s_ctrl(sensor->vblank, vblank);
	__v4l2_ctrl_modify_range(sensor->exposure, 1, exposure, 1, exposure);
}

static int imx586_set_format(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *fmt)
{
	struct imx586 *sensor = to_imx586(sd);
	const struct camx_sensor_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && imx586_mode_busy(sensor))
		return -EBUSY;

	mode = v4l2_find_nearest_size(imx586_modes, ARRAY_SIZE(imx586_modes), width, height,
				     fmt->format.width, fmt->format.height);
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		if (mode->width == sensor->mode->width && mode->height == sensor->mode->height)
			mode = sensor->mode;
		imx586_set_mode(sensor, mode);
	}

	camx_sensor_set_pad_mode(state, mode, IMX586_RAW_CODE);
	fmt->format = *v4l2_subdev_state_get_format(state, fmt->pad);
	return 0;
}

static int imx586_get_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct imx586 *sensor = to_imx586(sd);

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

static int imx586_set_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct imx586 *sensor = to_imx586(sd);
	const struct camx_sensor_mode *mode;

	if (fi->which == V4L2_SUBDEV_FORMAT_ACTIVE && imx586_mode_busy(sensor))
		return -EBUSY;

	mode = camx_sensor_interval_mode(imx586_modes, ARRAY_SIZE(imx586_modes),
					v4l2_subdev_state_get_format(state, fi->pad), &fi->interval);
	if (!mode)
		return -EINVAL;

	if (fi->which == V4L2_SUBDEV_FORMAT_ACTIVE)
		imx586_set_mode(sensor, mode);
	camx_sensor_set_pad_mode(state, mode, IMX586_RAW_CODE);
	return imx586_get_frame_interval(sd, state, fi);
}

static int imx586_get_selection(struct v4l2_subdev *sd,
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
		sel->r = imx586_modes[0].crop;
		return 0;
	default:
		return -EINVAL;
	}
}

static struct camx_sensor_pdaf imx586_pdaf(enum imx586_mode_id id)
{
	switch (id) {
	case IMX586_MODE_BINNED:
	case IMX586_MODE_BINNED_HFR:
	case IMX586_MODE_QHDR:
	case IMX586_MODE_QUAD:
	case IMX586_MODE_BINNED_840MHZ:
		return (struct camx_sensor_pdaf) { .width = 992, .height = 1488, .dt = 0x34 };
	default:
		return (struct camx_sensor_pdaf) {};
	}
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
struct camx_sensor_pdaf imx586_camx_pdaf(struct v4l2_subdev *sd)
{
	guard(mutex)(sd->state_lock);
	return imx586_pdaf(imx586_active_mode(to_imx586(sd)) - imx586_modes);
}
#endif

static int imx586_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	struct imx586 *sensor = to_imx586(sd);
	const struct camx_sensor_mode *mode;
	struct camx_sensor_pdaf pdaf;
	enum imx586_mode_id id;
	bool hdr_stats;

	if (pad)
		return -EINVAL;

	guard(mutex)(sd->state_lock);
	mode = imx586_active_mode(sensor);
	id = mode - imx586_modes;
	pdaf = imx586_pdaf(id);
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 1;
	fd->entry[0] = (struct v4l2_mbus_frame_desc_entry) {
		.pixelcode = IMX586_RAW_CODE,
		.bus.csi2.dt = MIPI_CSI2_DT_RAW10,
	};

	hdr_stats = id == IMX586_MODE_QHDR;
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	hdr_stats |= sensor->camx_hdr_stats;
#endif
	if (hdr_stats) {
		fd->entry[fd->num_entries++] = (struct v4l2_mbus_frame_desc_entry) {
			.flags = V4L2_MBUS_FRAME_DESC_FL_BLOB | V4L2_MBUS_FRAME_DESC_FL_LEN_MAX,
			.stream = 1,
			.length = 4000 * 10 / 8,
			.bus.csi2.dt = 0x39,
		};
	}
	if (pdaf.width) {
		fd->entry[fd->num_entries++] = (struct v4l2_mbus_frame_desc_entry) {
			.flags = V4L2_MBUS_FRAME_DESC_FL_BLOB | V4L2_MBUS_FRAME_DESC_FL_LEN_MAX,
			.stream = 2,
			.length = pdaf.width * pdaf.height * 10 / 8,
			.bus.csi2 = { .vc = pdaf.vc, .dt = pdaf.dt },
		};
	}

	return 0;
}

static int imx586_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				  struct v4l2_mbus_config *config)
{
	struct imx586 *sensor = to_imx586(sd);
	const struct camx_sensor_mode *mode = imx586_active_mode(sensor);

	if (pad)
		return -EINVAL;

	config->type = V4L2_MBUS_CSI2_CPHY;
	config->link_freq = imx586_link_freq_menu[mode->link_freq_index];
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	if (READ_ONCE(sensor->camx_retimed))
		config->link_freq = IMX586_SEAMLESS_LINK;
#endif
	config->bus.mipi_csi2 = sensor->bus;
	return 0;
}

static int imx586_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	camx_sensor_set_pad_mode(state, &imx586_modes[0], IMX586_RAW_CODE);
	return 0;
}

static const struct v4l2_subdev_video_ops imx586_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx586_pad_ops = {
	.enum_mbus_code = imx586_enum_mbus_code,
	.enum_frame_size = imx586_enum_frame_size,
	.enum_frame_interval = imx586_enum_frame_interval,
	.get_frame_interval = imx586_get_frame_interval,
	.set_frame_interval = imx586_set_frame_interval,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx586_set_format,
	.get_frame_desc = imx586_get_frame_desc,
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
	unsigned long link_freqs;
	int ret;

	fwnode = fwnode_graph_get_next_endpoint(dev_fwnode(sensor->dev), NULL);
	if (!fwnode)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_alloc_parse(fwnode, &ep);
	fwnode_handle_put(fwnode);
	if (ret)
		return ret;

	if (ep.bus.mipi_csi2.num_data_lanes != IMX586_TRIOS ||
	    memcmp(ep.bus.mipi_csi2.data_lanes, trios, sizeof(trios))) {
		ret = -EINVAL;
		goto free_endpoint;
	}

	ret = v4l2_link_freq_to_bitmap(sensor->dev, ep.link_frequencies,
				       ep.nr_of_link_frequencies, imx586_link_freq_menu,
				       ARRAY_SIZE(imx586_link_freq_menu), &link_freqs);
	if (!ret)
		sensor->bus = ep.bus.mipi_csi2;

free_endpoint:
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
	if (sensor->standalone) {
		sensor->vdig_enable = devm_gpiod_get(dev, "vdig-enable", GPIOD_OUT_LOW);
		if (IS_ERR(sensor->vdig_enable))
			return PTR_ERR(sensor->vdig_enable);
	}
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
	sensor->standalone = of_device_is_compatible(dev_of_node(dev),
						     IMX586_GUACAMOLEB_COMPATIBLE);
	sensor->mode = &imx586_modes[0];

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
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_CAMX)
	release_firmware(sensor->seamless_firmware);
	sensor->seamless_firmware = NULL;
#endif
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
	{ .compatible = IMX586_GUACAMOLEB_COMPATIBLE },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, imx586_of_match);

static struct i2c_driver imx586_driver = {
	.driver = {
		.name = "imx586",
		.of_match_table = imx586_of_match,
		.pm = pm_ptr(&imx586_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = imx586_probe,
	.remove = imx586_remove,
};
module_i2c_driver(imx586_driver);

MODULE_DESCRIPTION("Sony IMX586 camera sensor on the OnePlus 7 Pro");
MODULE_FIRMWARE(IMX586_FIRMWARE);
MODULE_FIRMWARE(IMX586_MODE_FIRMWARE);
MODULE_FIRMWARE(IMX586_SEAMLESS_FIRMWARE);
MODULE_LICENSE("GPL");
