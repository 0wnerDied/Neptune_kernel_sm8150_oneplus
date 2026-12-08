// SPDX-License-Identifier: GPL-2.0-only

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>

#define TFA9874_REVISION_REG	0x03
#define TFA9874_PART_MASK	0x00ff
#define TFA9874_PART_ID		0x74

static int tfa9874_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	int revision;

	revision = i2c_smbus_read_word_swapped(client, TFA9874_REVISION_REG);
	if (revision < 0)
		return dev_err_probe(dev, revision, "Failed to read silicon revision\n");
	if ((revision & TFA9874_PART_MASK) != TFA9874_PART_ID)
		return dev_err_probe(dev, -ENODEV, "Unexpected part revision 0x%04x\n",
				     revision);

	dev_info(dev, "TFA9874 revision 0x%04x\n", revision);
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

MODULE_DESCRIPTION("NXP TFA9874 amplifier identification");
MODULE_LICENSE("GPL");
