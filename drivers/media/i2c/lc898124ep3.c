// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 series LC898124EP3 optical image stabilization.
 * The boot ROM protocol follows onsemi's DownloadToEP3 sequence.
 */

#include <crypto/sha2.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <media/i2c/imx586.h>
#include <media/i2c/lc898124ep3.h>
#include <media/v4l2-async.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#define LC898124EP3_ROM_VERSION		CCI_REG32(0xf00f)
#define LC898124EP3_OLD_ROM		0x20161121
#define LC898124EP3_IO_ADDR		CCI_REG32(0xc000)
#define LC898124EP3_IO_DATA		CCI_REG32(0xd000)
#define LC898124EP3_ROMINFO		0xe0500c
#define LC898124EP3_ROM_RUNNING		0x0a
#define LC898124EP3_RAM_RUNNING		0x01
#define LC898124EP3_PM_CHECKSUM		CCI_REG32(0x0110)
#define LC898124EP3_DMA_CHECKSUM		CCI_REG32(0x0100)
#define LC898124EP3_DMB_CHECKSUM		CCI_REG32(0x0104)
#define LC898124EP3_VERSION		CCI_REG32(0x8004)
#define LC898124EP3_MODULE_ID		GENMASK(15, 0)
#define LC898124EP3_GYRO_LSM6DSM	0x02
#define LC898124EP3_GYRO_BMI160		0x03
#define LC898124EP3_GYRO_TRANSFER	CCI_REG32(0x8970)
#define LC898124EP3_SPI_MASTER		CCI_REG32(0xf111)
#define LC898124EP3_POLL_US		1000
#define LC898124EP3_READY_US		100000
#define LC898124EP3_PM_WORD_SIZE	5
#define LC898124EP3_DM_RECORD_SIZE	6
#define LC898124EP3_PM_BURST_SIZE	60
#define LC898124EP3_DM_BURST_SIZE	60

#define LC898124EP3_SO2821_FW "onsemi/lc898124ep3-guacamoleb-semco.bin"
#define LC898124EP3_OFILM_FW "onsemi/lc898124ep3-guacamole-ofilm.bin"
#define LC898124EP3_SEMCO_FW "onsemi/lc898124ep3-guacamole-semco.bin"
#define LC898124EP3_SEMCO_BMI160_FW "onsemi/lc898124ep3-guacamole-semco-bmi160.bin"
#define LC898124EP3_TELE_OFILM_FW "onsemi/lc898124ep3-guacamole-telephoto-ofilm.bin"
#define LC898124EP3_TELE_SEMCO_FW "onsemi/lc898124ep3-guacamole-telephoto-semco.bin"
#define LC898124EP3_TELE_SEMCO_BMI160_FW "onsemi/lc898124ep3-guacamole-telephoto-semco-bmi160.bin"
#define LC898124EP3_SO2820		0x02
#define LC898124EP3_SO3600		0x03

#define LC898124EP3_OTP_SHIFT_OFFSET	0x0170
#define LC898124EP3_SHIFT_SAMPLES	9

struct lc898124ep3_program {
	const char *name;
	const char *module;
	u16 vendor_id;
	u16 module_id;
	u8 actuator;
	u8 gyro;
	s32 gyro_yx;
	u16 pm_words;
	u16 dma_words;
	u16 dmb_words;
	u32 pm_checksum;
	u32 dma_checksum;
	u32 dmb_checksum;
	u8 digest[SHA256_DIGEST_SIZE];
};

/* Standalone SO2821 with its own LSM6DSM, OnePlus project 18857. */
static const struct lc898124ep3_program lc898124ep3_so2821 = {
	.name = LC898124EP3_SO2821_FW,
	.module = "imx586_lc898124ep3_ois",
	.vendor_id = 0x0003,
	.module_id = 0x0002,
	.gyro = LC898124EP3_GYRO_LSM6DSM,
	.gyro_yx = S32_MAX,
	.pm_words = 1974,
	.dma_words = 21,
	.dmb_words = 294,
	.pm_checksum = 0x000b88ee,
	.dma_checksum = 0x0800650d,
	.dmb_checksum = 0xe78c993e,
	.digest = {
		0xd1, 0x73, 0xea, 0xcf, 0x7b, 0xb7, 0xf5, 0xa3,
		0xfb, 0xd7, 0xd8, 0x4c, 0xb4, 0xeb, 0xcc, 0x95,
		0x4e, 0xa1, 0x8d, 0x3a, 0xc7, 0xcb, 0x14, 0x95,
		0x11, 0xc7, 0x88, 0x1c, 0x65, 0x7c, 0x2d, 0xa3,
	},
};

static const struct lc898124ep3_program lc898124ep3_programs[] = {
	{
		.name = LC898124EP3_OFILM_FW,
		.module = "ofilm_imx586_lc898124ep3_ois",
		.vendor_id = 0x0006,
		.module_id = 0x0602,
		.actuator = 0x06,
		.gyro = LC898124EP3_GYRO_LSM6DSM,
		.gyro_yx = -S32_MAX,
		.pm_words = 1987,
		.dma_words = 21,
		.dmb_words = 290,
		.pm_checksum = 0x000bade6,
		.dma_checksum = 0x0800650d,
		.dmb_checksum = 0x973f4f30,
		.digest = {
			0xbf, 0xc9, 0xb1, 0x12, 0x37, 0xd3, 0x3f, 0x48,
			0xbb, 0x42, 0x1c, 0x6e, 0xb0, 0xf2, 0x12, 0xa1,
			0x14, 0xf3, 0x1f, 0xb2, 0x70, 0x31, 0x34, 0xc2,
			0x6f, 0xf2, 0x04, 0x89, 0x21, 0xba, 0x45, 0x95,
		},
	}, {
		.name = LC898124EP3_SEMCO_FW,
		.module = "imx586_lc898124ep3_ois",
		.vendor_id = 0x0003,
		.module_id = 0x0202,
		.actuator = LC898124EP3_SO2820,
		.gyro = LC898124EP3_GYRO_LSM6DSM,
		.gyro_yx = S32_MAX,
		.pm_words = 2004,
		.dma_words = 21,
		.dmb_words = 295,
		.pm_checksum = 0x000bbafb,
		.dma_checksum = 0x0800650d,
		.dmb_checksum = 0x2bca3b6b,
		.digest = {
			0x9f, 0x38, 0x37, 0x77, 0x25, 0x16, 0x88, 0x46,
			0x9b, 0x00, 0x0c, 0x67, 0xac, 0x7b, 0x84, 0x54,
			0x90, 0xc0, 0x42, 0x83, 0xa2, 0x34, 0x8c, 0x92,
			0x3b, 0xcb, 0xdd, 0x66, 0xe5, 0x44, 0x72, 0x75,
		},
	}, {
		.name = LC898124EP3_SEMCO_BMI160_FW,
		.module = "imx586_lc898124ep3_ois",
		.vendor_id = 0x0003,
		.module_id = 0x0203,
		.actuator = LC898124EP3_SO2820,
		.gyro = LC898124EP3_GYRO_BMI160,
		.gyro_yx = S32_MAX,
		.pm_words = 1940,
		.dma_words = 21,
		.dmb_words = 294,
		.pm_checksum = 0x000b6351,
		.dma_checksum = 0x0800650d,
		.dmb_checksum = 0x11f00952,
		.digest = {
			0xa0, 0x12, 0x7d, 0x74, 0x22, 0xfb, 0xe6, 0x9d,
			0x1f, 0xe8, 0x83, 0xc9, 0x8a, 0x8a, 0xd2, 0x11,
			0xcb, 0x91, 0x0f, 0x2c, 0xd0, 0xdd, 0x26, 0x57,
			0x44, 0x30, 0x37, 0xc3, 0x90, 0x61, 0xc7, 0x98,
		},
	}
};

static const struct lc898124ep3_program lc898124ep3_tele_ofilm = {
	.name = LC898124EP3_TELE_OFILM_FW,
	.module = "ofilm_s5k3m5_lc898124ep3_ois",
	.module_id = 0x0702,
	.actuator = 0x07,
	.gyro = LC898124EP3_GYRO_LSM6DSM,
	.gyro_yx = -S32_MAX,
	.pm_words = 1901,
	.dma_words = 21,
	.dmb_words = 290,
	.pm_checksum = 0x000b24b4,
	.dma_checksum = 0x0800650d,
	.dmb_checksum = 0xdd64b009,
	.digest = {
		0xa1, 0x71, 0x6b, 0x7e, 0x41, 0xde, 0x88, 0xab,
		0xe6, 0x86, 0xc0, 0xb4, 0x75, 0x67, 0xc6, 0xc3,
		0x26, 0xe7, 0xe7, 0x6b, 0x54, 0x7a, 0x14, 0xa6,
		0xfa, 0xa2, 0xcb, 0xb4, 0x37, 0xad, 0x58, 0x03,
	},
};

static const struct lc898124ep3_program lc898124ep3_tele_semco = {
	.name = LC898124EP3_TELE_SEMCO_FW,
	.module = "s5k3m5_lc898124ep3_ois",
	.module_id = 0x0302,
	.actuator = LC898124EP3_SO3600,
	.gyro = LC898124EP3_GYRO_LSM6DSM,
	.pm_words = 1944,
	.dma_words = 21,
	.dmb_words = 295,
	.pm_checksum = 0x000b4f4e,
	.dma_checksum = 0x0800650d,
	.dmb_checksum = 0xf73f8ae4,
	.digest = {
		0xf4, 0x87, 0x8e, 0x29, 0x59, 0xe7, 0xe9, 0xb6,
		0xc6, 0x72, 0x83, 0x5b, 0x5a, 0x05, 0x54, 0x21,
		0x60, 0x52, 0x77, 0x03, 0x20, 0xed, 0xda, 0xd9,
		0xc1, 0xdb, 0xe1, 0x82, 0xe4, 0xb2, 0xba, 0xa4,
	},
};

static const struct lc898124ep3_program lc898124ep3_tele_semco_bmi160 = {
	.name = LC898124EP3_TELE_SEMCO_BMI160_FW,
	.module = "s5k3m5_lc898124ep3_ois",
	.module_id = 0x0303,
	.actuator = LC898124EP3_SO3600,
	.gyro = LC898124EP3_GYRO_BMI160,
	.pm_words = 1918,
	.dma_words = 21,
	.dmb_words = 294,
	.pm_checksum = 0x000b39b9,
	.dma_checksum = 0x0800650d,
	.dmb_checksum = 0xc9e22315,
	.digest = {
		0x09, 0x55, 0xa7, 0x17, 0x16, 0x4e, 0xbb, 0x46,
		0xf8, 0xc2, 0xb8, 0xa3, 0x35, 0xc9, 0x84, 0x5f,
		0x0d, 0x48, 0xc2, 0x4c, 0x02, 0xd7, 0xb1, 0xe2,
		0x9d, 0xa1, 0x66, 0x85, 0x5e, 0x05, 0x29, 0x8f,
	},
};

static const char * const lc898124ep3_supply_names[] = {
	"vddio", "vdda", "vddd",
};

struct lc898124ep3 {
	struct v4l2_subdev sd;
	struct i2c_client *client;
	struct regmap *regmap;
	struct mutex lock;
	const struct lc898124ep3_program *program;
	struct regulator_bulk_data supplies[ARRAY_SIZE(lc898124ep3_supply_names)];
	unsigned int supplies_on;
	struct {
		s32 min;
		s32 max;
	} shift[2];
	u8 gyro;
	bool gyro_explicit;
	bool shift_valid;
	bool telephoto;
};

static struct lc898124ep3 *to_lc898124ep3(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lc898124ep3, sd);
}

static int lc898124ep3_send(struct lc898124ep3 *ois, const u8 *buf, size_t size)
{
	int ret;

	ret = i2c_master_send(ois->client, buf, size);
	if (ret < 0)
		return ret;

	return ret == size ? 0 : -EIO;
}

static int lc898124ep3_enter_boot_rom(struct lc898124ep3 *ois)
{
	static const u8 restart_rom[] = {
		0xc0, 0x00, 0x00, 0xd0, 0x00, 0xac, 0x00, 0x00, 0x10, 0x00,
	};
	u64 val;
	int attempt, ret;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = cci_read(ois->regmap, LC898124EP3_ROM_VERSION, &val, NULL);
		if (!ret || (ret != -ETIMEDOUT && ret != -EIO))
			break;
		fsleep(10000);
	}
	if (ret)
		return ret;
	if (val == LC898124EP3_OLD_ROM)
		return -EOPNOTSUPP;

	cci_write(ois->regmap, LC898124EP3_IO_ADDR, LC898124EP3_ROMINFO, &ret);
	cci_read(ois->regmap, LC898124EP3_IO_DATA, &val, &ret);
	if (ret)
		return ret;

	switch ((u8)val) {
	case LC898124EP3_ROM_RUNNING:
		return 0;
	case LC898124EP3_RAM_RUNNING:
		ret = lc898124ep3_send(ois, restart_rom, sizeof(restart_rom));
		if (ret)
			return ret;
		fsleep(6000);
		return 0;
	default:
		return -EIO;
	}
}

static int lc898124ep3_write_program(struct lc898124ep3 *ois,
				   const u8 *data, u16 words)
{
	static const u8 start_program[] = { 0x30, 0x00, 0x10, 0x00, 0x00 };
	u8 frame[1 + LC898124EP3_PM_BURST_SIZE] = { 0x40 };
	u8 checksum[] = { 0xf0, 0x0a, 0, 0 };
	size_t bytes = words * LC898124EP3_PM_WORD_SIZE;
	int ret;

	ret = lc898124ep3_send(ois, start_program, sizeof(start_program));
	if (ret)
		return ret;

	while (bytes) {
		size_t count = min_t(size_t, bytes, LC898124EP3_PM_BURST_SIZE);

		memcpy(frame + 1, data, count);
		ret = lc898124ep3_send(ois, frame, count + 1);
		if (ret)
			return ret;

		bytes -= count;
		data += count;
	}

	put_unaligned_be16(words, checksum + 2);
	return lc898124ep3_send(ois, checksum, sizeof(checksum));
}

static int lc898124ep3_write_data(struct lc898124ep3 *ois,
				const u8 *data, size_t bytes)
{
	while (bytes) {
		size_t count = min_t(size_t, bytes, LC898124EP3_DM_BURST_SIZE);
		int ret;

		ret = lc898124ep3_send(ois, data, count);
		if (ret)
			return ret;

		bytes -= count;
		data += count;
	}

	return 0;
}

static int lc898124ep3_verify_checksum(struct lc898124ep3 *ois, u32 reg,
				      u32 checksum)
{
	u64 value;
	int ret;

	ret = cci_read(ois->regmap, reg, &value, NULL);
	if (ret)
		return ret;

	return value == checksum ? 0 : -EBADMSG;
}

static int lc898124ep3_download(struct lc898124ep3 *ois,
				const struct lc898124ep3_program *program,
				const struct firmware *fw)
{
	const u8 *data = fw->data;
	size_t dma_size = program->dma_words * LC898124EP3_DM_RECORD_SIZE;
	size_t dmb_size = program->dmb_words * LC898124EP3_DM_RECORD_SIZE;
	int ret;

	ret = lc898124ep3_enter_boot_rom(ois);
	if (ret)
		return ret;

	ret = lc898124ep3_write_program(ois, data, program->pm_words);
	if (ret)
		return ret;

	cci_write(ois->regmap, LC898124EP3_DMA_CHECKSUM, 0, &ret);
	cci_write(ois->regmap, LC898124EP3_DMB_CHECKSUM, 0, &ret);
	if (ret)
		return ret;

	data += program->pm_words * LC898124EP3_PM_WORD_SIZE;
	ret = lc898124ep3_write_data(ois, data, dma_size);
	if (ret)
		return ret;

	ret = lc898124ep3_write_data(ois, data + dma_size, dmb_size);
	if (ret)
		return ret;

	ret = lc898124ep3_verify_checksum(ois, LC898124EP3_PM_CHECKSUM,
					program->pm_checksum);
	if (ret)
		return ret;

	ret = lc898124ep3_verify_checksum(ois, LC898124EP3_DMA_CHECKSUM,
					program->dma_checksum);
	if (ret)
		return ret;

	return lc898124ep3_verify_checksum(ois, LC898124EP3_DMB_CHECKSUM,
					 program->dmb_checksum);
}

static void lc898124ep3_read_shift(struct lc898124ep3 *ois,
				  struct nvmem_device *eeprom)
{
	u8 data[2 * LC898124EP3_SHIFT_SAMPLES * sizeof(s32) + 2];
	unsigned int axis, i, sum = 0;
	int ret;

	ret = nvmem_device_read(eeprom, LC898124EP3_OTP_SHIFT_OFFSET,
				sizeof(data), data);
	if (ret != sizeof(data) || !data[sizeof(data) - 2])
		return;

	for (i = 0; i < sizeof(data) - 2; i++)
		sum += data[i];
	if (sum % 255 != data[sizeof(data) - 1])
		return;

	for (axis = 0; axis < ARRAY_SIZE(ois->shift); axis++) {
		const u8 *samples = data + axis * LC898124EP3_SHIFT_SAMPLES * sizeof(s32);

		ois->shift[axis].min = S32_MAX;
		ois->shift[axis].max = S32_MIN;
		for (i = 0; i < LC898124EP3_SHIFT_SAMPLES; i++) {
			s32 value = get_unaligned_be32(samples + i * sizeof(value));

			ois->shift[axis].min = min(ois->shift[axis].min, value);
			ois->shift[axis].max = max(ois->shift[axis].max, value);
		}
	}
	ois->shift_valid = true;
}

static const struct lc898124ep3_program *
lc898124ep3_find_program(u16 vendor_id, u8 gyro)
{
	const struct lc898124ep3_program *fallback = NULL;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(lc898124ep3_programs); i++) {
		const struct lc898124ep3_program *prog = &lc898124ep3_programs[i];

		if (prog->vendor_id != vendor_id)
			continue;
		if (prog->gyro == gyro)
			return prog;
		if (!fallback)
			fallback = prog;
	}

	return fallback;
}

static int lc898124ep3_select_program(struct lc898124ep3 *ois)
{
	struct device *dev = &ois->client->dev;
	struct nvmem_device *eeprom;
	u8 header[IMX586_OTP_LENS_ID + sizeof(u16)];
	const struct lc898124ep3_program *program;
	u16 vendor_id;
	int ret;

	eeprom = nvmem_device_get(dev, "module");
	if (IS_ERR(eeprom))
		return PTR_ERR(eeprom);

	ret = nvmem_device_read(eeprom, 0, sizeof(header), header);
	if (ret < 0)
		goto put_eeprom;
	if (ret != sizeof(header) || get_unaligned_le16(header + 6) != 0x0056) {
		ret = -ENODEV;
		goto put_eeprom;
	}

	vendor_id = get_unaligned_le16(header);
	program = device_get_match_data(dev);
	if (program) {
		if (program->vendor_id != vendor_id || program->gyro != ois->gyro) {
			ret = -ENODEV;
			goto put_eeprom;
		}
	} else {
		program = lc898124ep3_find_program(vendor_id, ois->gyro);
	}
	if (!program) {
		ret = -ENODEV;
		goto put_eeprom;
	}
	ois->program = program;
	if (get_unaligned_le16(header + IMX586_OTP_LENS_ID) != IMX586_OTP_SEMCO_SECOND_LENS)
		lc898124ep3_read_shift(ois, eeprom);
	ret = 0;

put_eeprom:
	nvmem_device_put(eeprom);
	return ret;
}

static int lc898124ep3_load_firmware(struct device *dev,
				     const struct lc898124ep3_program *program,
				     const struct firmware **out_fw)
{
	const struct firmware *fw __free(firmware) = NULL;
	u8 digest[SHA256_DIGEST_SIZE];
	size_t size;
	int ret;

	ret = request_firmware_direct(&fw, program->name, dev);
	if (ret)
		return ret;

	size = program->pm_words * LC898124EP3_PM_WORD_SIZE +
	       (program->dma_words + program->dmb_words) * LC898124EP3_DM_RECORD_SIZE;
	if (fw->size != size)
		return -EINVAL;

	sha256(fw->data, fw->size, digest);
	if (memcmp(digest, program->digest, sizeof(digest)))
		return -EKEYREJECTED;

	*out_fw = no_free_ptr(fw);
	return 0;
}

static int lc898124ep3_select_module_program(struct lc898124ep3 *ois,
					     const struct lc898124ep3_program *program)
{
	guard(mutex)(&ois->lock);
	if (!program)
		program = ois->program;
	if (!program)
		return -ENODEV;
	if (ois->program && ois->program != program)
		return -ENODEV;

	ois->program = program;
	return 0;
}

static int lc898124ep3_power_off(struct lc898124ep3 *ois)
{
	while (ois->supplies_on) {
		int ret = regulator_disable(ois->supplies[ois->supplies_on - 1].consumer);

		if (ret) {
			dev_err(&ois->client->dev, "failed to disable supplies: %pe\n",
				ERR_PTR(ret));
			return ret;
		}
		ois->supplies_on--;
	}

	return 0;
}

static int lc898124ep3_wait_ready(struct lc898124ep3 *ois)
{
	u64 status;
	int ret, read;

	ret = read_poll_timeout(cci_read, read, read || !status,
				LC898124EP3_POLL_US, LC898124EP3_READY_US, false,
				ois->regmap, CCI_REG32(LC898124EP3_STATUS), &status, NULL);
	return read ? read : ret;
}

static int lc898124ep3_command(struct lc898124ep3 *ois,
			      enum lc898124ep3_register reg, u32 value)
{
	int ret;

	ret = cci_write(ois->regmap, CCI_REG32(reg), value, NULL);
	if (ret)
		return ret;

	if (reg == LC898124EP3_CENTER && value == LC898124EP3_CENTER_ON)
		fsleep(LC898124EP3_CENTER_DELAY_MS * USEC_PER_MSEC);

	return lc898124ep3_wait_ready(ois);
}

static int lc898124ep3_boot(struct lc898124ep3 *ois,
			    const struct lc898124ep3_program *program,
			    u16 *module_id)
{
	bool so3600 = program->actuator == LC898124EP3_SO3600;
	const struct cci_reg_sequence gyro[] = {
		{ CCI_REG32(0x86a4), so3600 ? (u32)-S32_MAX : 0 },
		{ CCI_REG32(0x86a8), so3600 ? 0 : S32_MAX },
		{ CCI_REG32(0x86ac), so3600 ? (u32)-S32_MAX : 0 },
		{ CCI_REG32(0x86b0), (u32)program->gyro_yx },
		{ CCI_REG32(0x86c8), S32_MAX },
		{ CCI_REG32(0x86b4), so3600 ? S32_MAX : 0 },
		{ CCI_REG32(0x86b8), so3600 ? 0 : S32_MAX },
		{ CCI_REG32(0x867c), so3600 ? (u32)-S32_MAX : 0 },
		{ CCI_REG32(0x8680), so3600 ? 0 : S32_MAX },
		{ CCI_REG32(0x8684), S32_MAX },
	};
	u64 version;
	u16 id;
	int ret;

	ret = cci_read(ois->regmap, LC898124EP3_VERSION, &version, NULL);
	if (ret)
		return ret;
	id = FIELD_GET(LC898124EP3_MODULE_ID, version);
	if (module_id)
		*module_id = id;
	if (id != program->module_id)
		return -ENODEV;

	/* Apply the module's gyro and accelerometer axis coefficients before remap. */
	ret = cci_multi_reg_write(ois->regmap, gyro, ARRAY_SIZE(gyro), NULL);
	if (ret)
		return ret;

	ret = lc898124ep3_command(ois, LC898124EP3_INIT, 0);
	if (ret || ois->telephoto)
		return ret;

	cci_write(ois->regmap, LC898124EP3_GYRO_TRANSFER, 1, &ret);
	cci_write(ois->regmap, LC898124EP3_SPI_MASTER, 1, &ret);
	return ret;
}

static const struct lc898124ep3_program *
lc898124ep3_module_program(const struct lc898124ep3 *ois, bool ofilm)
{
	if (ois->telephoto) {
		if (ofilm)
			return &lc898124ep3_tele_ofilm;
		if (READ_ONCE(ois->gyro) == LC898124EP3_GYRO_BMI160)
			return &lc898124ep3_tele_semco_bmi160;
		return &lc898124ep3_tele_semco;
	}
	return READ_ONCE(ois->program);
}

const char *lc898124ep3_module_name(struct v4l2_subdev *sd, bool ofilm)
{
	return lc898124ep3_module_program(to_lc898124ep3(sd), ofilm)->module;
}

int lc898124ep3_resume(struct v4l2_subdev *sd, bool ofilm)
{
	struct lc898124ep3 *ois = to_lc898124ep3(sd);
	const struct lc898124ep3_program *program = lc898124ep3_module_program(ois, ofilm);
	int ret;

	ret = lc898124ep3_select_module_program(ois, program);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret && !lc898124ep3_power_off(ois))
		pm_runtime_set_suspended(sd->dev);

	return ret;
}

int lc898124ep3_suspend(struct v4l2_subdev *sd)
{
	struct lc898124ep3 *ois = to_lc898124ep3(sd);
	int ret, center, suspend;

	ret = lc898124ep3_command(ois, LC898124EP3_ENABLE, 0);
	center = lc898124ep3_command(ois, LC898124EP3_CENTER, 0);
	suspend = pm_runtime_put_sync_suspend(sd->dev);
	if (suspend < 0)
		return suspend;

	return ret ? ret : center;
}

int lc898124ep3_set_mode(struct v4l2_subdev *sd,
			 enum lc898124ep3_register reg, u32 value)
{
	switch (reg) {
	case LC898124EP3_CENTER:
		if (value != 0 && value != LC898124EP3_CENTER_ON)
			return -EINVAL;
		break;
	case LC898124EP3_ENABLE:
	case LC898124EP3_MODE:
		if (value > 1)
			return -EINVAL;
		break;
	default:
		return -EINVAL;
	}

	return lc898124ep3_command(to_lc898124ep3(sd), reg, value);
}

int lc898124ep3_set_shift(struct v4l2_subdev *sd, s32 x, s32 y)
{
	struct lc898124ep3 *ois = to_lc898124ep3(sd);
	int ret = 0;

	if (!ois->shift_valid)
		return -ENODATA;
	/* CamX interpolates its requested shifts within the factory samples. */
	if (x < ois->shift[0].min || x > ois->shift[0].max ||
	    y < ois->shift[1].min || y > ois->shift[1].max)
		return -ERANGE;

	cci_write(ois->regmap, CCI_REG32(LC898124EP3_SHIFT_X), (u32)x, &ret);
	cci_write(ois->regmap, CCI_REG32(LC898124EP3_SHIFT_Y), (u32)y, &ret);
	return ret;
}

static const struct lc898124ep3_program *
lc898124ep3_bmi160_fallback(const struct lc898124ep3 *ois,
			    const struct lc898124ep3_program *program,
			    u16 module_id)
{
	const struct lc898124ep3_program *fallback;

	if (program == &lc898124ep3_so2821 || ois->gyro_explicit ||
	    READ_ONCE(ois->gyro) != LC898124EP3_GYRO_LSM6DSM ||
	    program->gyro != LC898124EP3_GYRO_LSM6DSM)
		return NULL;

	if (ois->telephoto)
		fallback = program == &lc898124ep3_tele_semco ?
			   &lc898124ep3_tele_semco_bmi160 : NULL;
	else
		fallback = lc898124ep3_find_program(program->vendor_id,
						    LC898124EP3_GYRO_BMI160);

	if (!fallback || fallback == program || fallback->module_id != module_id)
		return NULL;

	return fallback;
}

static int lc898124ep3_run_program(struct device *dev, struct lc898124ep3 *ois,
				   const struct lc898124ep3_program *program,
				   u16 *module_id)
{
	const struct firmware *fw __free(firmware) = NULL;
	int ret;

	ret = lc898124ep3_load_firmware(dev, program, &fw);
	if (ret)
		return ret;

	/* The module requires VIO, VAF and then VDIG. */
	for (; ois->supplies_on < ARRAY_SIZE(ois->supplies); ois->supplies_on++) {
		ret = regulator_enable(ois->supplies[ois->supplies_on].consumer);
		if (ret)
			goto power_off;
	}

	fsleep(10000);
	ret = lc898124ep3_download(ois, program, fw);
	if (!ret)
		ret = lc898124ep3_boot(ois, program, module_id);
	if (!ret)
		return 0;

power_off:
	lc898124ep3_power_off(ois);
	return ret;
}

static int lc898124ep3_runtime_resume(struct device *dev)
{
	struct lc898124ep3 *ois = to_lc898124ep3(dev_get_drvdata(dev));
	const struct lc898124ep3_program *program, *fallback;
	u16 module_id = 0;
	int ret;

	scoped_guard(mutex, &ois->lock)
		program = ois->program;
	if (!program)
		return -ENODEV;

	ret = lc898124ep3_run_program(dev, ois, program, &module_id);
	if (ret == -ENODEV) {
		fallback = lc898124ep3_bmi160_fallback(ois, program, module_id);
		if (fallback) {
			dev_info(dev, "detected BMI160 OIS module 0x%04x, retrying with %s\n",
				 module_id, fallback->name);
			fsleep(10000);
			ret = lc898124ep3_run_program(dev, ois, fallback, NULL);
			if (!ret) {
				scoped_guard(mutex, &ois->lock) {
					WRITE_ONCE(ois->gyro, LC898124EP3_GYRO_BMI160);
					WRITE_ONCE(ois->program, fallback);
				}
				return 0;
			}
		}
	}

	return ret ? dev_err_probe(dev, ret, "failed to start OIS firmware\n") : 0;
}

static int lc898124ep3_runtime_suspend(struct device *dev)
{
	return lc898124ep3_power_off(to_lc898124ep3(dev_get_drvdata(dev)));
}

static const struct v4l2_subdev_ops lc898124ep3_subdev_ops = { };

static int lc898124ep3_parse_gyro(struct device *dev, struct lc898124ep3 *ois)
{
	const char *gyro_name;
	u32 gyro_id;

	if (!of_property_read_string(dev_of_node(dev), "oneplus,gyro-type", &gyro_name)) {
		if (!strcmp(gyro_name, "bmi160")) {
			ois->gyro = LC898124EP3_GYRO_BMI160;
			ois->gyro_explicit = true;
			return 0;
		}
		if (!strcmp(gyro_name, "lsm6dsm")) {
			ois->gyro = LC898124EP3_GYRO_LSM6DSM;
			ois->gyro_explicit = true;
			return 0;
		}
		return -EINVAL;
	}

	if (!of_property_read_u32(dev_of_node(dev), "oneplus,ois-gyro-type", &gyro_id)) {
		if (gyro_id != LC898124EP3_GYRO_LSM6DSM &&
		    gyro_id != LC898124EP3_GYRO_BMI160)
			return -EINVAL;
		ois->gyro = gyro_id;
		ois->gyro_explicit = true;
	}

	return 0;
}

static int lc898124ep3_link_gyro(struct device *dev, struct lc898124ep3 *ois)
{
	struct device_node *node;
	struct i2c_client *master;
	struct device_link *link;
	int ret;

	node = of_parse_phandle(dev_of_node(dev), "oneplus,gyro-master", 0);
	if (!of_device_is_compatible(node, LC898124EP3_COMPATIBLE)) {
		of_node_put(node);
		return -EINVAL;
	}
	master = of_find_i2c_device_by_node(node);
	of_node_put(node);
	if (!master)
		return -EPROBE_DEFER;

	link = device_link_add(dev, &master->dev, DL_FLAG_PM_RUNTIME | DL_FLAG_AUTOREMOVE_CONSUMER);
	ret = -EPROBE_DEFER;
	if (!link) {
		ret = -EINVAL;
	} else if (device_trylock(&master->dev)) {
		if (device_is_bound(&master->dev)) {
			struct v4l2_subdev *master_sd = i2c_get_clientdata(master);

			if (master_sd) {
				struct lc898124ep3 *master_ois = to_lc898124ep3(master_sd);

				ois->gyro = READ_ONCE(master_ois->gyro);
				ois->gyro_explicit = master_ois->gyro_explicit;
			}
			ret = 0;
		}
		device_unlock(&master->dev);
	}
	put_device(&master->dev);
	return ret;
}

static int lc898124ep3_registered(struct v4l2_subdev *sd)
{
	v4l2_subdev_notify(sd, LC898124EP3_REGISTERED, NULL);
	return 0;
}

static void lc898124ep3_unregistered(struct v4l2_subdev *sd)
{
	v4l2_subdev_notify(sd, LC898124EP3_UNREGISTERED, NULL);
}

static const struct v4l2_subdev_internal_ops lc898124ep3_internal_ops = {
	.registered = lc898124ep3_registered,
	.unregistered = lc898124ep3_unregistered,
};

static int lc898124ep3_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	const struct i2c_adapter_quirks *quirks = client->adapter->quirks;
	struct lc898124ep3 *ois;
	unsigned int i;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C) ||
	    (quirks && quirks->max_write_len &&
	     quirks->max_write_len < 1 + LC898124EP3_PM_BURST_SIZE))
		return -EOPNOTSUPP;

	ois = devm_kzalloc(dev, sizeof(*ois), GFP_KERNEL);
	if (!ois)
		return -ENOMEM;

	mutex_init(&ois->lock);
	ois->client = client;
	ois->gyro = LC898124EP3_GYRO_LSM6DSM;
	ois->telephoto = of_device_is_compatible(dev_of_node(dev), LC898124EP3_TELEPHOTO_COMPATIBLE);
	if (ois->telephoto) {
		ret = lc898124ep3_link_gyro(dev, ois);
		if (ret)
			return dev_err_probe(dev, ret, "failed to link gyro supplier\n");
	}

	ret = lc898124ep3_parse_gyro(dev, ois);
	if (ret)
		return dev_err_probe(dev, ret, "invalid OIS gyro configuration\n");

	if (!ois->telephoto) {
		ret = lc898124ep3_select_program(ois);
		if (ret)
			return dev_err_probe(dev, ret, "failed to identify camera module\n");
	}

	ois->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ois->regmap))
		return PTR_ERR(ois->regmap);

	for (i = 0; i < ARRAY_SIZE(ois->supplies); i++)
		ois->supplies[i].supply = lc898124ep3_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ois->supplies), ois->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	v4l2_i2c_subdev_init(&ois->sd, client, &lc898124ep3_subdev_ops);
	ois->sd.internal_ops = &lc898124ep3_internal_ops;
	ois->sd.entity.function = MEDIA_ENT_F_LENS;
	pm_runtime_enable(dev);
	ret = v4l2_async_register_subdev(&ois->sd);
	if (ret)
		pm_runtime_disable(dev);

	return ret;
}

static void lc898124ep3_remove(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898124ep3 *ois = to_lc898124ep3(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(dev);
	if (!lc898124ep3_power_off(ois))
		pm_runtime_set_suspended(dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(lc898124ep3_pm_ops, lc898124ep3_runtime_suspend,
				 lc898124ep3_runtime_resume, NULL);

static const struct of_device_id lc898124ep3_of_match[] = {
	{ .compatible = LC898124EP3_COMPATIBLE },
	{ .compatible = LC898124EP3_STANDALONE_COMPATIBLE, .data = &lc898124ep3_so2821 },
	{ .compatible = LC898124EP3_TELEPHOTO_COMPATIBLE },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, lc898124ep3_of_match);

static struct i2c_driver lc898124ep3_driver = {
	.driver = {
		.name = "lc898124ep3",
		.of_match_table = lc898124ep3_of_match,
		.pm = pm_ptr(&lc898124ep3_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = lc898124ep3_probe,
	.remove = lc898124ep3_remove,
};
module_i2c_driver(lc898124ep3_driver);

MODULE_DESCRIPTION("OnePlus 7 series LC898124EP3 OIS driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(LC898124EP3_SO2821_FW);
MODULE_FIRMWARE(LC898124EP3_OFILM_FW);
MODULE_FIRMWARE(LC898124EP3_SEMCO_FW);
MODULE_FIRMWARE(LC898124EP3_SEMCO_BMI160_FW);
MODULE_FIRMWARE(LC898124EP3_TELE_OFILM_FW);
MODULE_FIRMWARE(LC898124EP3_TELE_SEMCO_FW);
MODULE_FIRMWARE(LC898124EP3_TELE_SEMCO_BMI160_FW);
