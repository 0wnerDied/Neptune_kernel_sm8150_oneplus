// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 Pro LC898124EP3 OIS firmware download.
 * The boot ROM protocol follows onsemi's DownloadToEP3 sequence.
 */

#include <crypto/sha2.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <media/v4l2-cci.h>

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
#define LC898124EP3_PM_WORD_SIZE	5
#define LC898124EP3_DM_RECORD_SIZE	6
#define LC898124EP3_PM_BURST_SIZE	60
#define LC898124EP3_DM_BURST_SIZE	60

#define LC898124EP3_OFILM_FW "onsemi/lc898124ep3-guacamole-ofilm.bin"
#define LC898124EP3_SEMCO_FW "onsemi/lc898124ep3-guacamole-semco.bin"

struct lc898124ep3_program {
	const char *name;
	u16 vendor_id;
	u16 pm_words;
	u16 dma_words;
	u16 dmb_words;
	u32 pm_checksum;
	u32 dma_checksum;
	u32 dmb_checksum;
	u8 digest[SHA256_DIGEST_SIZE];
};

static const struct lc898124ep3_program lc898124ep3_programs[] = {
	{
		.name = LC898124EP3_OFILM_FW,
		.vendor_id = 0x0006,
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
		.vendor_id = 0x0003,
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
	}
};

static const char * const lc898124ep3_supply_names[] = {
	"vddio", "vdda", "vddd",
};

struct lc898124ep3 {
	struct i2c_client *client;
	struct regmap *regmap;
	const struct lc898124ep3_program *program;
	const struct firmware *fw;
	struct regulator_bulk_data supplies[ARRAY_SIZE(lc898124ep3_supply_names)];
	unsigned int supplies_on;
};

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
	int ret;

	ret = cci_read(ois->regmap, LC898124EP3_ROM_VERSION, &val, NULL);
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

static int lc898124ep3_download(struct lc898124ep3 *ois)
{
	const struct lc898124ep3_program *program = ois->program;
	const u8 *data = ois->fw->data;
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

static const struct lc898124ep3_program *lc898124ep3_select_program(struct device *dev)
{
	struct nvmem_device *eeprom;
	u8 header[8];
	u16 vendor_id;
	unsigned int i;
	int ret;

	eeprom = nvmem_device_get(dev, "module");
	if (IS_ERR(eeprom))
		return ERR_CAST(eeprom);

	ret = nvmem_device_read(eeprom, 0, sizeof(header), header);
	nvmem_device_put(eeprom);
	if (ret < 0)
		return ERR_PTR(ret);
	if (ret != sizeof(header) || get_unaligned_le16(header + 6) != 0x0056)
		return ERR_PTR(-ENODEV);

	vendor_id = get_unaligned_le16(header);
	for (i = 0; i < ARRAY_SIZE(lc898124ep3_programs); i++) {
		if (lc898124ep3_programs[i].vendor_id == vendor_id)
			return &lc898124ep3_programs[i];
	}

	return ERR_PTR(-ENODEV);
}

static void lc898124ep3_release_firmware(void *data)
{
	struct lc898124ep3 *ois = data;

	release_firmware(ois->fw);
}

static int lc898124ep3_load_firmware(struct lc898124ep3 *ois)
{
	struct device *dev = &ois->client->dev;
	const struct lc898124ep3_program *program = ois->program;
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

	ois->fw = no_free_ptr(fw);
	return devm_add_action_or_reset(dev, lc898124ep3_release_firmware, ois);
}

static int lc898124ep3_power_off(struct lc898124ep3 *ois)
{
	int ret;

	ret = regulator_bulk_disable(ois->supplies_on, ois->supplies);
	if (ret) {
		dev_err(&ois->client->dev, "failed to disable supplies: %pe\n",
			ERR_PTR(ret));
		return ret;
	}

	ois->supplies_on = 0;
	return 0;
}

static int lc898124ep3_runtime_resume(struct device *dev)
{
	struct lc898124ep3 *ois = dev_get_drvdata(dev);
	int ret;

	/* The module requires VIO, VAF and then VDIG. */
	for (; ois->supplies_on < ARRAY_SIZE(ois->supplies); ois->supplies_on++) {
		ret = regulator_enable(ois->supplies[ois->supplies_on].consumer);
		if (ret)
			goto power_off;
	}

	fsleep(10000);
	ret = lc898124ep3_download(ois);
	if (!ret)
		return 0;

power_off:
	lc898124ep3_power_off(ois);
	return dev_err_probe(dev, ret, "failed to prepare OIS firmware\n");
}

static int lc898124ep3_runtime_suspend(struct device *dev)
{
	return lc898124ep3_power_off(dev_get_drvdata(dev));
}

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

	ois->client = client;
	ois->program = lc898124ep3_select_program(dev);
	if (IS_ERR(ois->program))
		return dev_err_probe(dev, PTR_ERR(ois->program),
				     "failed to identify camera module\n");

	ret = lc898124ep3_load_firmware(ois);
	if (ret)
		return dev_err_probe(dev, ret, "failed to load OIS firmware\n");

	ois->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ois->regmap))
		return PTR_ERR(ois->regmap);

	for (i = 0; i < ARRAY_SIZE(ois->supplies); i++)
		ois->supplies[i].supply = lc898124ep3_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ois->supplies), ois->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	i2c_set_clientdata(client, ois);
	pm_runtime_enable(dev);

	return 0;
}

static void lc898124ep3_remove(struct i2c_client *client)
{
	struct device *dev = &client->dev;

	pm_runtime_disable(dev);
	if (!lc898124ep3_power_off(i2c_get_clientdata(client)))
		pm_runtime_set_suspended(dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(lc898124ep3_pm_ops, lc898124ep3_runtime_suspend,
				 lc898124ep3_runtime_resume, NULL);

static const struct of_device_id lc898124ep3_of_match[] = {
	{ .compatible = "oneplus,guacamole-lc898124ep3" },
	{ }
};
MODULE_DEVICE_TABLE(of, lc898124ep3_of_match);

static struct i2c_driver lc898124ep3_driver = {
	.driver = {
		.name = "lc898124ep3",
		.of_match_table = lc898124ep3_of_match,
		.pm = pm_ptr(&lc898124ep3_pm_ops),
	},
	.probe = lc898124ep3_probe,
	.remove = lc898124ep3_remove,
};
module_i2c_driver(lc898124ep3_driver);

MODULE_DESCRIPTION("OnePlus 7 Pro LC898124EP3 OIS firmware driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(LC898124EP3_OFILM_FW);
MODULE_FIRMWARE(LC898124EP3_SEMCO_FW);
