// SPDX-License-Identifier: GPL-2.0-only

#include <linux/cleanup.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/unaligned.h>

#define TFA9874_REVISION_REG	0x03
#define TFA9874_PART_MASK	0x00ff
#define TFA9874_PART_ID		0x74
#define TFA9874_STATUS1_REG	0x11
#define TFA9874_MTP_BUSY	BIT(12)
#define TFA9874_MTP_FLAGS_REG	0xf0
#define TFA9874_MTP_CALIBRATED	BIT(1)
#define TFA9874_MTP_RE25_REG	0xf5

static struct i2c_driver tfa9874_driver;

static int tfa9874_read_re25(void *priv, unsigned int offset, void *value, size_t count)
{
	struct i2c_client *client = priv;
	struct device *dev = &client->dev;
	int ret;

	if (offset || count != sizeof(__le16))
		return -EINVAL;

	/* Unbinding can wait for active NVMEM reads. */
	ACQUIRE(device_try, lock)(dev);
	ret = ACQUIRE_ERR(device_try, &lock);
	if (ret)
		return ret;
	if (dev->driver != &tfa9874_driver.driver || !device_is_bound(dev))
		return -ENODEV;

	ret = i2c_smbus_read_word_swapped(client, TFA9874_STATUS1_REG);
	if (ret < 0)
		return ret;
	if (ret & TFA9874_MTP_BUSY)
		return -EBUSY;

	ret = i2c_smbus_read_word_swapped(client, TFA9874_MTP_FLAGS_REG);
	if (ret < 0)
		return ret;
	if (!(ret & TFA9874_MTP_CALIBRATED))
		return -ENODATA;

	ret = i2c_smbus_read_word_swapped(client, TFA9874_MTP_RE25_REG);
	if (ret < 0)
		return ret;
	if (!ret)
		return -ENODATA;

	put_unaligned_le16(ret, value);
	return 0;
}

static int tfa9874_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	const struct nvmem_config config = {
		.dev = dev,
		.name = dev_name(dev),
		.id = NVMEM_DEVID_NONE,
		.read_only = true,
		.root_only = true,
		.size = sizeof(__le16),
		.word_size = sizeof(__le16),
		.stride = sizeof(__le16),
		.reg_read = tfa9874_read_re25,
		.priv = client,
	};
	int revision;

	revision = i2c_smbus_read_word_swapped(client, TFA9874_REVISION_REG);
	if (revision < 0)
		return dev_err_probe(dev, revision, "Failed to read silicon revision\n");
	if ((revision & TFA9874_PART_MASK) != TFA9874_PART_ID)
		return dev_err_probe(dev, -ENODEV, "Unexpected part revision 0x%04x\n",
				     revision);

	dev_info(dev, "TFA9874 revision 0x%04x\n", revision);
	if (IS_ENABLED(CONFIG_NVMEM))
		return PTR_ERR_OR_ZERO(devm_nvmem_register(dev, &config));

	return 0;
}

static const struct of_device_id tfa9874_of_match[2] = {
	{ .compatible = "nxp,tfa9874" },
};
MODULE_DEVICE_TABLE(of, tfa9874_of_match);

static struct i2c_driver tfa9874_driver = {
	.driver = {
		.name = "tfa9874",
		.of_match_table = tfa9874_of_match,
	},
	.probe = tfa9874_probe,
};
module_i2c_driver(tfa9874_driver);

MODULE_DESCRIPTION("NXP TFA9874 amplifier identification and calibration");
MODULE_LICENSE("GPL");
