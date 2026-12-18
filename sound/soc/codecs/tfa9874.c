// SPDX-License-Identifier: GPL-2.0-only

#include <crypto/sha2.h>
#include <linux/bitmap.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/unaligned.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include "../qcom/common.h"
#include "../qcom/qdsp6/q6afe.h"
#include "../qcom/qdsp6/q6elliptic.h"

#define TFA9874_SYS_CTRL0_REG	0x00
#define TFA9874_PWDN		BIT(0)
#define TFA9874_I2CR		BIT(1)
#define TFA9874_AMPE		BIT(3)
#define TFA9874_DCA		BIT(4)
#define TFA9874_POWER_MASK	(TFA9874_PWDN | TFA9874_AMPE | TFA9874_DCA)
#define TFA9874_SYS_CTRL1_REG	0x01
#define TFA9874_MANSCONF	BIT(2)
#define TFA9874_REVISION_REG	0x03
#define TFA9874_PART_MASK	0x00ff
#define TFA9874_PART_ID		0x74
#define TFA9874_STATUS1_REG	0x11
#define TFA9874_CLKS		BIT(7)
#define TFA9874_MTP_BUSY	BIT(12)
#define TFA9874_MTP_FLAGS_REG	0xf0
#define TFA9874_MTP_CALIBRATED	BIT(1)
#define TFA9874_MTP_RE25_REG	0xf5
#define TFA9874_TEST_KEY_REG	0x0f
#define TFA9874_TEST_KEY		0x5a6b
#define TFA9874_MTP_KEY1_REG	0xa0
#define TFA9874_MTP_KEY2_REG	0xa1
#define TFA9874_MTP_KEY		0x005a
#define TFA9874_KEY_CHALLENGE_REG	0xfb

#define TFA9874_ONEPLUS_FIRMWARE		"tfa98xx.cnt"
#define TFA9874_ONEPLUS_FW_SIZE		3575
#define TFA9874_ONEPLUS_RECEIVER_ADDR	0x34
#define TFA9874_ONEPLUS_SPEAKER_ADDR	0x35
#define TFA9874_PM3_INDEX_OFFSET	46
#define TFA9874_PM3_PROFILE_ID		0x1234

enum tfa9874_pm3_type {
	TFA9874_PM3_DEVICE = 0,
	TFA9874_PM3_PROFILE = 1,
	TFA9874_PM3_REGISTER = 2,
	TFA9874_PM3_STRING = 3,
	TFA9874_PM3_PATCH = 5,
	TFA9874_PM3_BITFIELD = 16,
	TFA9874_PM3_DEFAULT = 17,
};

struct tfa9874_pm3_ref {
	u8 offset[3];
	u8 type;
};

struct tfa9874_pm3_device {
	u8 count;
	u8 bus;
	u8 address;
	u8 function;
	u8 id[4];
	struct tfa9874_pm3_ref name;
	struct tfa9874_pm3_ref items[];
};

struct tfa9874_pm3_profile {
	u8 count;
	u8 group;
	u8 id[2];
	struct tfa9874_pm3_ref name;
	struct tfa9874_pm3_ref items[];
};

enum tfa9874_profile {
	TFA9874_PROFILE_RECEIVER,
	TFA9874_PROFILE_SPEAKER,
};

enum tfa9874_selection {
	TFA9874_STEREO,
	TFA9874_UPPER_ONLY,
	TFA9874_LOWER_ONLY,
	TFA9874_RECEIVER_ONLY,
};

enum tfa9874_playback_state {
	TFA9874_IDLE,
	TFA9874_CONFIGURED,
	TFA9874_CLOCK_REQUESTED,
	TFA9874_OUTPUT_ENABLED,
};

static const u8 tfa9874_chip_masks[] = {
	[TFA9874_STEREO] = BIT(0) | BIT(1),
	[TFA9874_UPPER_ONLY] = BIT(0),
	[TFA9874_LOWER_ONLY] = BIT(1),
	[TFA9874_RECEIVER_ONLY] = BIT(0),
};

struct tfa9874 {
	struct mutex fw_lock; /* Serializes one-shot firmware container loading. */
	const struct firmware *firmware;
	const struct tfa9874_pm3_device *part;
	struct gpio_desc *reset;
	u16 revision;
	enum tfa9874_profile profile;
	enum tfa9874_selection selection;
	enum tfa9874_playback_state playback_state;
	bool playback_enabled;
	bool base_boost_requested;
	bool boost_requested;
	bool reset_held;
	int configured_slot;
	int probe_error;
};

struct tfa9874_regval {
	u8 reg;
	u16 value;
};

struct tfa9874_reg_shadow {
	DECLARE_BITMAP(known, 256);
	DECLARE_BITMAP(dirty, 256);
	u16 values[256];
};

/* NXP revision settings from Neptune U-Ice tfa9874_specific(). */
static const struct tfa9874_regval tfa9874_rev_a[] = {
	{ 0x02, 0x22a8 }, { 0x51, 0x0020 }, { 0x52, 0x57dc }, { 0x58, 0x16a4 },
	{ 0x61, 0x0110 }, { 0x66, 0x0701 }, { 0x6f, 0x00a3 }, { 0x70, 0x07f8 },
	{ 0x73, 0x0007 }, { 0x74, 0x5068 }, { 0x75, 0x0d28 }, { 0x83, 0x0594 },
	{ 0x84, 0x0001 }, { 0x85, 0x0001 }, { 0x88, 0x0000 }, { 0xc4, 0x2001 },
};

static const struct tfa9874_regval tfa9874_rev_b[] = {
	{ 0x02, 0x22a8 }, { 0x51, 0x0020 }, { 0x52, 0x57dc }, { 0x58, 0x16a4 },
	{ 0x61, 0x0110 }, { 0x66, 0x0701 }, { 0x6f, 0x00a3 }, { 0x70, 0x07f8 },
	{ 0x73, 0x0047 }, { 0x74, 0x5068 }, { 0x75, 0x0d28 }, { 0x83, 0x0595 },
	{ 0x84, 0x0001 }, { 0x85, 0x0001 }, { 0x88, 0x0000 }, { 0xc4, 0x2001 },
};

static const struct tfa9874_regval tfa9874_rev_c[] = {
	{ 0x02, 0x22c8 }, { 0x52, 0x57dc }, { 0x53, 0x003e }, { 0x56, 0x0400 },
	{ 0x61, 0x0110 }, { 0x6f, 0x00a5 }, { 0x70, 0x07f8 }, { 0x73, 0x0047 },
	{ 0x74, 0x5098 }, { 0x75, 0x8d28 }, { 0x80, 0x0000 }, { 0x83, 0x0799 },
	{ 0x84, 0x0081 },
};

/* Project ICE Umaru's OnePlus SM8150 PM3_01 container. */
static const u8 tfa9874_oneplus_fw_digest[SHA256_DIGEST_SIZE] = {
	0x4e, 0x2a, 0x59, 0xf7, 0xeb, 0x23, 0x01, 0x4d,
	0x81, 0x71, 0x4d, 0xd7, 0x01, 0xc1, 0x4f, 0x8d,
	0x4f, 0x80, 0x88, 0xd2, 0xf2, 0x9b, 0xad, 0x93,
	0x8d, 0xf6, 0x67, 0x1d, 0xa3, 0x04, 0xa1, 0x5e,
};

static struct i2c_driver tfa9874_driver;
static const struct snd_soc_component_driver tfa9874_component;
static int tfa9874_powerdown(struct i2c_client *client);

static const void *tfa9874_pm3_item(const struct firmware *fw,
				  const struct tfa9874_pm3_ref *ref,
				  enum tfa9874_pm3_type type, size_t size)
{
	u32 offset = get_unaligned_le24(ref->offset);

	if (ref->type != type || offset > fw->size || size > fw->size - offset)
		return NULL;

	return fw->data + offset;
}

static const struct tfa9874_pm3_device *
tfa9874_oneplus_match_device(const struct firmware *fw, unsigned int address)
{
	const struct tfa9874_pm3_ref *index;
	const struct tfa9874_pm3_device *part;
	u8 digest[SHA256_DIGEST_SIZE];
	const char *name;

	if (address != TFA9874_ONEPLUS_RECEIVER_ADDR &&
	    address != TFA9874_ONEPLUS_SPEAKER_ADDR)
		return ERR_PTR(-ENODEV);

	if (fw->size != TFA9874_ONEPLUS_FW_SIZE)
		return ERR_PTR(-EINVAL);

	sha256(fw->data, fw->size, digest);
	if (memcmp(digest, tfa9874_oneplus_fw_digest, sizeof(digest)))
		return ERR_PTR(-EBADMSG);

	index = (const void *)(fw->data + TFA9874_PM3_INDEX_OFFSET);
	index += address - TFA9874_ONEPLUS_RECEIVER_ADDR;
	part = tfa9874_pm3_item(fw, index, TFA9874_PM3_DEVICE, sizeof(*part));
	if (!part || part->address != address ||
	    !tfa9874_pm3_item(fw, index, TFA9874_PM3_DEVICE,
			      struct_size(part, items, part->count)))
		return ERR_PTR(-EINVAL);

	name = tfa9874_pm3_item(fw, &part->name, TFA9874_PM3_STRING, 2);
	if (!name || memcmp(name, address == TFA9874_ONEPLUS_RECEIVER_ADDR ? "P" : "Q", 2))
		return ERR_PTR(-EINVAL);

	return part;
}

static int tfa9874_set_clocked(struct snd_soc_dai *dai, bool clocked)
{
	struct tfa9874 *tfa = snd_soc_dai_get_drvdata(dai);
	struct i2c_client *client = to_i2c_client(dai->dev);
	struct device *dev = &client->dev;
	int control0, control1, ret, status;

	if (tfa->playback_state == TFA9874_IDLE ||
	    (!clocked && tfa->playback_state == TFA9874_CONFIGURED))
		return 0;

	ACQUIRE(device_try, lock)(dev);
	ret = ACQUIRE_ERR(device_try, &lock);
	if (ret)
		return ret;
	if (dev->driver != &tfa9874_driver.driver || !device_is_bound(dev))
		return -ENODEV;

	if (!clocked) {
		ret = tfa9874_powerdown(client);
		if (!ret) {
			tfa->playback_state = TFA9874_CONFIGURED;
		} else {
			tfa->configured_slot = -1;
			if (tfa->reset) {
				int reset = gpiod_set_value_cansleep(tfa->reset, 1);

				if (reset) {
					dev_err(dev, "Failed to hold amplifier reset: %pe\n",
						ERR_PTR(reset));
				} else {
					tfa->reset_held = true;
					tfa->playback_state = TFA9874_IDLE;
				}
			}
		}
		return ret;
	}

	control0 = i2c_smbus_read_word_swapped(client, TFA9874_SYS_CTRL0_REG);
	if (control0 < 0)
		return control0;
	if (control0 & TFA9874_I2CR)
		return -EBUSY;
	if (control0 & (TFA9874_AMPE | TFA9874_DCA)) {
		tfa->playback_state = TFA9874_CLOCK_REQUESTED;
		return -EIO;
	}

	control1 = i2c_smbus_read_word_swapped(client, TFA9874_SYS_CTRL1_REG);
	if (control1 < 0)
		return control1;
	if (!(control1 & TFA9874_MANSCONF)) {
		ret = i2c_smbus_write_word_swapped(client, TFA9874_SYS_CTRL1_REG,
						   control1 | TFA9874_MANSCONF);
		if (ret)
			return ret;
	}

	tfa->playback_state = TFA9874_CLOCK_REQUESTED;
	if (control0 & TFA9874_PWDN) {
		ret = i2c_smbus_write_word_swapped(client, TFA9874_SYS_CTRL0_REG,
						   control0 & ~TFA9874_POWER_MASK);
		if (ret)
			return ret;
	}

	ret = read_poll_timeout(i2c_smbus_read_word_swapped, status,
				status < 0 || (status & TFA9874_CLKS),
				1000, 50000, false, client, TFA9874_STATUS1_REG);
	return ret ?: min(status, 0);
}

static int tfa9874_release_playback(struct snd_soc_dai *dai)
{
	struct tfa9874 *tfa = snd_soc_dai_get_drvdata(dai);
	int ret = tfa9874_set_clocked(dai, false);

	if (ret)
		dev_err(dai->dev, "Failed to power down amplifier: %d\n", ret);
	else
		tfa->playback_state = TFA9874_IDLE;

	return ret;
}

static void tfa9874_release_firmware(void *data)
{
	struct tfa9874 *tfa = data;

	guard(mutex)(&tfa->fw_lock);
	release_firmware(tfa->firmware);
	tfa->firmware = NULL;
	tfa->part = NULL;
}

static int tfa9874_dai_startup(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct tfa9874 *tfa = snd_soc_dai_get_drvdata(dai);
	struct i2c_client *client = to_i2c_client(dai->dev);
	const struct tfa9874_pm3_device *part;
	const struct firmware *fw;
	int ret;

	if (tfa->probe_error)
		return tfa->probe_error;

	guard(mutex)(&tfa->fw_lock);
	if (tfa->firmware)
		return 0;

	ret = request_firmware(&fw, TFA9874_ONEPLUS_FIRMWARE, dai->dev);
	if (ret)
		return ret;

	part = tfa9874_oneplus_match_device(fw, client->addr);
	if (IS_ERR(part)) {
		release_firmware(fw);
		dev_err_ratelimited(dai->dev, "Invalid TFA9874 container: %ld\n", PTR_ERR(part));
		return PTR_ERR(part);
	}

	tfa->part = part;
	tfa->firmware = fw;
	return 0;
}

static int tfa9874_mute_playback(struct snd_soc_dai *dai, int stream)
{
	struct tfa9874 *tfa = snd_soc_dai_get_drvdata(dai);

	if (stream == SNDRV_PCM_STREAM_CAPTURE && !tfa->boost_requested)
		return 0;
	return tfa9874_set_clocked(dai, false);
}

static void tfa9874_dai_shutdown(struct snd_pcm_substream *substream,
				 struct snd_soc_dai *dai)
{
	struct tfa9874 *tfa = snd_soc_dai_get_drvdata(dai);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		tfa9874_release_playback(dai);
	else if (tfa->playback_state == TFA9874_OUTPUT_ENABLED)
		tfa9874_mute_playback(dai, substream->stream);
}

static bool tfa9874_is_key_reg(unsigned int reg)
{
	return reg == TFA9874_TEST_KEY_REG ||
	       reg == TFA9874_MTP_KEY1_REG ||
	       reg == TFA9874_MTP_KEY2_REG;
}

static int tfa9874_flush_shadow(struct i2c_client *client,
				struct tfa9874_reg_shadow *shadow)
{
	unsigned int reg;
	int ret;

	for_each_set_bit(reg, shadow->dirty, 256) {
		if (reg == TFA9874_SYS_CTRL1_REG)
			continue;
		ret = i2c_smbus_write_word_swapped(client, reg, shadow->values[reg]);
		if (ret)
			return ret;
		__clear_bit(reg, shadow->dirty);
	}

	if (test_bit(TFA9874_SYS_CTRL1_REG, shadow->dirty)) {
		ret = i2c_smbus_write_word_swapped(client, TFA9874_SYS_CTRL1_REG,
						   shadow->values[TFA9874_SYS_CTRL1_REG]);
		if (ret)
			return ret;
		__clear_bit(TFA9874_SYS_CTRL1_REG, shadow->dirty);
	}

	return 0;
}

static int tfa9874_setup_registers(struct i2c_client *client, const struct firmware *fw,
				   const struct tfa9874_pm3_ref *items, unsigned int count,
				   bool *boost_requested,
				   struct tfa9874_reg_shadow *shadow)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		const struct tfa9874_pm3_ref *ref = &items[i];
		unsigned int reg, mask, value, next;
		const u8 *data;
		int prev, ret;

		switch (ref->type) {
		case TFA9874_PM3_REGISTER:
			data = tfa9874_pm3_item(fw, ref, TFA9874_PM3_REGISTER, 5);
			if (!data)
				return -EINVAL;

			reg = data[0];
			mask = get_unaligned_le16(data + 3);
			value = get_unaligned_le16(data + 1) & mask;
			break;
		case TFA9874_PM3_BITFIELD: {
			unsigned int field, shift, width;

			data = tfa9874_pm3_item(fw, ref, TFA9874_PM3_BITFIELD, 4);
			if (!data)
				return -EINVAL;

			field = get_unaligned_le16(data + 2);
			reg = field >> 8;
			shift = (field >> 4) & 0xf;
			width = (field & 0xf) + 1;
			value = get_unaligned_le16(data);
			if (shift + width > 16 || value >> width)
				return -EINVAL;

			mask = GENMASK(shift + width - 1, shift);
			value <<= shift;
			break;
		}
		case TFA9874_PM3_PATCH:
		case TFA9874_PM3_DEFAULT:
			return 0;
		default:
			return -EINVAL;
		}

		/* The selected boost mode takes effect with the output stage. */
		if (reg == TFA9874_SYS_CTRL0_REG) {
			if (mask != TFA9874_DCA)
				return -EINVAL;
			*boost_requested = !!value;
			continue;
		}

		/* Execute MTP key unlock/lock sequences verbatim in order. */
		if (tfa9874_is_key_reg(reg)) {
			if (!bitmap_empty(shadow->dirty, 256)) {
				ret = tfa9874_flush_shadow(client, shadow);
				if (ret)
					return ret;
			}
			if (mask == 0xffff) {
				next = value;
			} else {
				prev = i2c_smbus_read_word_swapped(client, reg);
				if (prev < 0)
					return prev;
				next = (prev & ~mask) | value;
				if (next == prev)
					continue;
			}
			ret = i2c_smbus_write_word_swapped(client, reg, next);
			if (ret)
				return ret;
			continue;
		}

		if (mask == 0xffff) {
			if (!test_bit(reg, shadow->known) || shadow->values[reg] != value) {
				shadow->values[reg] = value;
				__set_bit(reg, shadow->known);
				__set_bit(reg, shadow->dirty);
			}
			continue;
		}

		if (!test_bit(reg, shadow->known)) {
			prev = i2c_smbus_read_word_swapped(client, reg);
			if (prev < 0)
				return prev;
			shadow->values[reg] = prev;
			__set_bit(reg, shadow->known);
		}

		next = (shadow->values[reg] & ~mask) | value;
		if (next != shadow->values[reg]) {
			shadow->values[reg] = next;
			__set_bit(reg, shadow->dirty);
		}
	}

	return 0;
}

static int tfa9874_set_key2(struct i2c_client *client, bool unlock)
{
	int ret, close;

	ret = i2c_smbus_write_word_swapped(client, TFA9874_TEST_KEY_REG, TFA9874_TEST_KEY);
	if (!ret)
		ret = i2c_smbus_write_word_swapped(client, TFA9874_MTP_KEY2_REG,
						   unlock ? TFA9874_MTP_KEY : 0);
	close = i2c_smbus_write_word_swapped(client, TFA9874_TEST_KEY_REG, 0);
	return ret ?: close;
}

static int tfa9874_setup_revision(struct i2c_client *client,
				  const struct tfa9874_regval *settings, unsigned int count,
				  struct tfa9874_reg_shadow *shadow)
{
	unsigned int i;
	int ret;

	ret = i2c_smbus_write_word_swapped(client, TFA9874_TEST_KEY_REG, TFA9874_TEST_KEY);
	if (ret)
		return ret;
	ret = i2c_smbus_read_word_swapped(client, TFA9874_KEY_CHALLENGE_REG);
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_word_swapped(client, TFA9874_MTP_KEY1_REG, ret ^ TFA9874_MTP_KEY);
	if (ret)
		return ret;
	ret = tfa9874_set_key2(client, true);
	if (ret)
		return ret;

	for (i = 0; i < count; i++) {
		ret = i2c_smbus_write_word_swapped(client, settings[i].reg, settings[i].value);
		if (ret)
			return ret;
		shadow->values[settings[i].reg] = settings[i].value;
		__set_bit(settings[i].reg, shadow->known);
	}

	return 0;
}

static int tfa9874_configure_down(struct i2c_client *client, struct tfa9874 *tfa,
				  const struct tfa9874_pm3_profile *profile,
				  unsigned int slot)
{
	struct tfa9874_reg_shadow shadow = {};
	const struct tfa9874_regval *settings;
	struct device *dev = &client->dev;
	int ret, lock_ret;
	unsigned int count;

	ACQUIRE(device_try, lock)(dev);
	ret = ACQUIRE_ERR(device_try, &lock);
	if (ret)
		return ret;
	if (dev->driver != &tfa9874_driver.driver || !device_is_bound(dev))
		return -ENODEV;

	if (tfa->reset_held) {
		fsleep(1000);
		ret = gpiod_set_value_cansleep(tfa->reset, 0);
		if (ret)
			return ret;
		fsleep(1000);
		tfa->reset_held = false;
		tfa->configured_slot = -1;
	} else if (tfa->configured_slot >= 0) {
		int ctrl0, ctrl1;

		ctrl0 = i2c_smbus_read_word_swapped(client, TFA9874_SYS_CTRL0_REG);
		if (ctrl0 < 0) {
			tfa->configured_slot = -1;
			return ctrl0;
		}
		ctrl1 = i2c_smbus_read_word_swapped(client, TFA9874_SYS_CTRL1_REG);
		if (ctrl1 < 0) {
			tfa->configured_slot = -1;
			return ctrl1;
		}

		if (!(ctrl0 & TFA9874_I2CR) && (ctrl1 & TFA9874_MANSCONF)) {
			if ((ctrl0 & TFA9874_POWER_MASK) != TFA9874_PWDN) {
				ret = tfa9874_powerdown(client);
				if (ret) {
					tfa->configured_slot = -1;
					return ret;
				}
			}

			ret = i2c_smbus_read_word_swapped(client, TFA9874_STATUS1_REG);
			if (ret < 0) {
				tfa->configured_slot = -1;
				return ret;
			}
			if (ret & TFA9874_MTP_BUSY)
				return -EBUSY;

			if (tfa->configured_slot == (int)slot)
				return 0;

			bool boost = tfa->base_boost_requested;

			ret = tfa9874_set_key2(client, true);
			if (!ret)
				ret = tfa9874_setup_registers(client, tfa->firmware,
							      profile->items,
							      profile->count - 1,
							      &boost, &shadow);
			if (!ret)
				ret = tfa9874_flush_shadow(client, &shadow);
			lock_ret = tfa9874_set_key2(client, false);
			if (lock_ret)
				dev_err(dev, "Failed to lock amplifier configuration: %d\n",
					lock_ret);
			if (!ret && !lock_ret) {
				tfa->boost_requested = boost;
				tfa->configured_slot = slot;
				return 0;
			}
			tfa->configured_slot = -1;
			return ret ?: lock_ret;
		}
		tfa->configured_slot = -1;
	}

	switch (tfa->revision) {
	case 0x0a74:
		settings = tfa9874_rev_a;
		count = ARRAY_SIZE(tfa9874_rev_a);
		break;
	case 0x0b74:
		settings = tfa9874_rev_b;
		count = ARRAY_SIZE(tfa9874_rev_b);
		break;
	case 0x0c74:
		settings = tfa9874_rev_c;
		count = ARRAY_SIZE(tfa9874_rev_c);
		break;
	default:
		return -EOPNOTSUPP;
	}

	ret = tfa9874_powerdown(client);
	if (ret) {
		tfa->configured_slot = -1;
		return ret;
	}
	ret = i2c_smbus_read_word_swapped(client, TFA9874_STATUS1_REG);
	if (ret < 0) {
		tfa->configured_slot = -1;
		return ret;
	}
	if (ret & TFA9874_MTP_BUSY)
		return -EBUSY;

	tfa->configured_slot = -1;
	tfa->base_boost_requested = false;
	tfa->boost_requested = false;
	ret = tfa9874_setup_revision(client, settings, count, &shadow);
	if (!ret)
		ret = tfa9874_setup_registers(client, tfa->firmware, tfa->part->items,
					      tfa->part->count,
					      &tfa->base_boost_requested, &shadow);
	if (!ret) {
		tfa->boost_requested = tfa->base_boost_requested;
		ret = tfa9874_setup_registers(client, tfa->firmware, profile->items,
					      profile->count - 1,
					      &tfa->boost_requested, &shadow);
	}
	if (!ret)
		ret = tfa9874_flush_shadow(client, &shadow);
	lock_ret = tfa9874_set_key2(client, false);
	if (lock_ret)
		dev_err(dev, "Failed to lock amplifier configuration: %d\n", lock_ret);
	if (!ret && !lock_ret)
		tfa->configured_slot = slot;
	return ret ?: lock_ret;
}

static int tfa9874_dai_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params,
				struct snd_soc_dai *dai)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct tfa9874 *tfa = snd_soc_dai_get_drvdata(dai);
	struct i2c_client *client = to_i2c_client(dai->dev);
	const struct tfa9874_pm3_profile *profile;
	struct snd_soc_dai *receiver, *speaker;
	struct tfa9874 *primary;
	const char *expected, *name;
	unsigned int i, profile_slot, slot;
	bool receive, ultrasound;
	u8 selected;
	size_t length;
	int ret;

	if (params_rate(params) != 48000 || params_channels(params) != 2)
		return -EINVAL;

	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE &&
	    params_format(params) == SNDRV_PCM_FORMAT_S16_LE && !rtd->dai_link->no_pcm)
		return 0;
	if (params_format(params) != SNDRV_PCM_FORMAT_S24_LE)
		return -EINVAL;
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		return 0;

	ret = tfa9874_release_playback(dai);
	if (ret)
		return ret;

	if (rtd->dai_link->num_codecs != 2)
		return -EINVAL;

	receiver = snd_soc_rtd_to_codec(rtd, 0);
	speaker = snd_soc_rtd_to_codec(rtd, 1);
	if (receiver->component->driver != &tfa9874_component ||
	    to_i2c_client(receiver->dev)->addr != TFA9874_ONEPLUS_RECEIVER_ADDR ||
	    speaker->component->driver != &tfa9874_component ||
	    to_i2c_client(speaker->dev)->addr != TFA9874_ONEPLUS_SPEAKER_ADDR)
		return -EINVAL;

	primary = snd_soc_dai_get_drvdata(receiver);
	ultrasound = IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC) && q6elliptic_rx_only(rtd);
	selected = ultrasound ? BIT(0) : tfa9874_chip_masks[primary->selection];
	if (!primary->playback_enabled || !(selected & BIT(client->addr - TFA9874_ONEPLUS_RECEIVER_ADDR)))
		return 0;

	receive = ultrasound || primary->profile == TFA9874_PROFILE_RECEIVER;
	if (receive && dai != receiver)
		return 0;

	profile_slot = receive ? 0 : 1;
	slot = profile_slot;
	expected = profile_slot ? "speaker" : "receiver";
	length = strlen(expected) + 1;
	for (i = 0; i < tfa->part->count; i++) {
		const struct tfa9874_pm3_ref *ref = &tfa->part->items[i];

		if (ref->type != TFA9874_PM3_PROFILE || slot--)
			continue;

		profile = tfa9874_pm3_item(tfa->firmware, ref, TFA9874_PM3_PROFILE,
					   sizeof(*profile));
		if (!profile || !profile->count ||
		    get_unaligned_le16(profile->id) != TFA9874_PM3_PROFILE_ID ||
		    !tfa9874_pm3_item(tfa->firmware, ref, TFA9874_PM3_PROFILE,
				      struct_size(profile, items, profile->count - 1)))
			return -EINVAL;

		name = tfa9874_pm3_item(tfa->firmware, &profile->name, TFA9874_PM3_STRING,
					length);
		if (!name || memcmp(name, expected, length))
			return -EINVAL;

		ret = tfa9874_configure_down(client, tfa, profile, profile_slot);
		if (ret)
			return ret;

		tfa->playback_state = TFA9874_CONFIGURED;
		dev_dbg(dai->dev, "Selected TFA9874 %s profile\n", name);
		return 0;
	}

	return -EINVAL;
}

static int tfa9874_enable_output(struct snd_soc_dai *dai, bool boost)
{
	struct tfa9874 *tfa = snd_soc_dai_get_drvdata(dai);
	struct i2c_client *client = to_i2c_client(dai->dev);
	struct device *dev = &client->dev;
	unsigned int power = TFA9874_AMPE | (boost ? TFA9874_DCA : 0);
	int control, ret;

	if (tfa->playback_state != TFA9874_CLOCK_REQUESTED || tfa->boost_requested != boost ||
	    !tfa->reset)
		return -ENODATA;

	ACQUIRE(device_try, lock)(dev);
	ret = ACQUIRE_ERR(device_try, &lock);
	if (ret)
		return ret;
	if (dev->driver != &tfa9874_driver.driver || !device_is_bound(dev))
		return -ENODEV;

	ret = i2c_smbus_read_word_swapped(client, TFA9874_STATUS1_REG);
	if (ret < 0)
		return ret;
	if (!(ret & TFA9874_CLKS))
		return -EIO;
	control = i2c_smbus_read_word_swapped(client, TFA9874_SYS_CTRL0_REG);
	if (control < 0)
		return control;
	/*
	 * MANSCONF can assert AMPE as soon as the I2S clock settles for both
	 * receiver and boosted speaker profiles.
	 */
	if (control & (TFA9874_PWDN | TFA9874_I2CR | (TFA9874_POWER_MASK & ~power)))
		return -EIO;
	if ((control & (TFA9874_POWER_MASK | TFA9874_I2CR)) == power)
		goto verify;

	if (boost && !(control & TFA9874_DCA)) {
		ret = i2c_smbus_write_word_swapped(client, TFA9874_SYS_CTRL0_REG,
						   control | TFA9874_DCA);
		if (ret)
			return ret;
		control |= TFA9874_DCA;
	}
	if ((control & power) != power) {
		ret = i2c_smbus_write_word_swapped(client, TFA9874_SYS_CTRL0_REG,
						   control | power);
		if (ret)
			return ret;
	}

verify:
	control = i2c_smbus_read_word_swapped(client, TFA9874_SYS_CTRL0_REG);
	if (control < 0)
		return control;
	if ((control & (TFA9874_POWER_MASK | TFA9874_I2CR)) != power)
		return -EIO;

	tfa->playback_state = TFA9874_OUTPUT_ENABLED;
	return 0;
}

static int tfa9874_power_down_group(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dai *codec;
	int i, ret = 0, stop;

	for_each_rtd_codec_dais(rtd, i, codec) {
		stop = tfa9874_set_clocked(codec, false);
		if (stop) {
			dev_err(codec->dev, "Failed to power down amplifier: %pe\n", ERR_PTR(stop));
			if (!ret)
				ret = stop;
		}
	}
	return ret;
}

static int tfa9874_dai_prepare(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct tfa9874 *primary = snd_soc_dai_get_drvdata(dai);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec;
	bool receiver;
	u8 selected = tfa9874_chip_masks[primary->selection];
	int i, ret;

	if (substream->stream != SNDRV_PCM_STREAM_PLAYBACK || dai != snd_soc_rtd_to_codec(rtd, 0))
		return 0;
	if (!primary->playback_enabled)
		return 0;
	receiver = primary->profile == TFA9874_PROFILE_RECEIVER;
	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC) && q6elliptic_rx_only(rtd)) {
		receiver = true;
		selected = BIT(0);
	}
	if (receiver) {
		selected &= BIT(0);
		if (!selected || !sdm845_oneplus_receiver_powered(rtd->card)) {
			ret = -ENODATA;
			goto powerdown;
		}
	}

	/* The card's DPCM lock also serializes feedback and receiver power. */
	ret = q6afe_check_quat_rx(cpu->dev->parent, receiver);
	if (ret)
		goto powerdown;

	for_each_rtd_codec_dais(rtd, i, codec) {
		if (!(selected & BIT(i)))
			continue;
		ret = tfa9874_set_clocked(codec, true);
		if (ret)
			goto powerdown;
	}

	for_each_rtd_codec_dais(rtd, i, codec) {
		if (!(selected & BIT(i)))
			continue;
		ret = tfa9874_enable_output(codec, !receiver);
		if (ret)
			goto powerdown;
	}

	return 0;

powerdown:
	tfa9874_power_down_group(rtd);
	return ret;
}

static int tfa9874_dai_hw_free(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		return tfa9874_release_playback(dai);

	return tfa9874_mute_playback(dai, substream->stream);
}

static int tfa9874_dai_mute(struct snd_soc_dai *dai, int mute, int stream)
{
	if (mute)
		return tfa9874_mute_playback(dai, stream);

	return 0;
}

static struct snd_soc_pcm_runtime *tfa9874_control_rtd(struct snd_soc_component *component)
{
	struct snd_soc_pcm_runtime *rtd;

	for_each_card_rtds(component->card, rtd) {
		if (rtd->dai_link->num_codecs == 2 &&
		    snd_soc_rtd_to_codec(rtd, 0)->component == component &&
		    snd_soc_rtd_to_codec(rtd, 1)->component->driver == &tfa9874_component)
			return rtd;
	}

	return NULL;
}

static int tfa9874_control_mute(struct snd_soc_component *component)
{
	struct snd_soc_pcm_runtime *rtd = tfa9874_control_rtd(component);

	return rtd ? tfa9874_power_down_group(rtd) : 0;
}

static const char * const tfa9874_profiles[] = {
	[TFA9874_PROFILE_RECEIVER] = "receive",
	[TFA9874_PROFILE_SPEAKER] = "speaker",
};

static SOC_ENUM_SINGLE_EXT_DECL(tfa9874_profile_enum, tfa9874_profiles);

static int tfa9874_profile_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9874 *tfa = snd_soc_component_get_drvdata(component);

	snd_soc_dpcm_mutex_lock(component->card);
	value->value.enumerated.item[0] = tfa->profile;
	snd_soc_dpcm_mutex_unlock(component->card);
	return 0;
}

static int tfa9874_profile_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9874 *tfa = snd_soc_component_get_drvdata(component);
	unsigned int profile = value->value.enumerated.item[0];
	bool changed;
	int ret = 0;

	if (profile >= ARRAY_SIZE(tfa9874_profiles))
		return -EINVAL;

	snd_soc_dpcm_mutex_lock(component->card);
	changed = tfa->profile != profile;
	if (changed)
		ret = tfa9874_control_mute(component);
	if (!ret)
		tfa->profile = profile;
	snd_soc_dpcm_mutex_unlock(component->card);
	return ret ?: changed;
}

static int tfa9874_control_info(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = 1;
	info->value.integer.min = 0;
	info->value.integer.max = kcontrol->private_value;
	return 0;
}

static int tfa9874_selection_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9874 *tfa = snd_soc_component_get_drvdata(component);

	snd_soc_dpcm_mutex_lock(component->card);
	value->value.integer.value[0] = tfa9874_chip_masks[tfa->selection];
	snd_soc_dpcm_mutex_unlock(component->card);
	return 0;
}

static int tfa9874_selection_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9874 *tfa = snd_soc_component_get_drvdata(component);
	long selection = value->value.integer.value[0];
	bool changed;
	int ret = 0;

	if (selection < 0 || selection >= ARRAY_SIZE(tfa9874_chip_masks))
		return -EINVAL;

	snd_soc_dpcm_mutex_lock(component->card);
	changed = tfa->selection != selection;
	if (changed)
		ret = tfa9874_control_mute(component);
	if (!ret)
		tfa->selection = selection;
	snd_soc_dpcm_mutex_unlock(component->card);
	return ret ?: changed;
}

static int tfa9874_enable_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9874 *tfa = snd_soc_component_get_drvdata(component);

	snd_soc_dpcm_mutex_lock(component->card);
	value->value.integer.value[0] = tfa->playback_enabled;
	snd_soc_dpcm_mutex_unlock(component->card);
	return 0;
}

static int tfa9874_enable_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa9874 *tfa = snd_soc_component_get_drvdata(component);
	long enabled = value->value.integer.value[0];
	bool changed;
	int ret = 0;

	if (enabled < 0 || enabled > 1)
		return -EINVAL;

	snd_soc_dpcm_mutex_lock(component->card);
	changed = tfa->playback_enabled != enabled;
	if (changed && !enabled)
		ret = tfa9874_control_mute(component);
	if (!ret)
		tfa->playback_enabled = enabled;
	snd_soc_dpcm_mutex_unlock(component->card);
	return ret ?: changed;
}

static int tfa9874_mute_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	value->value.integer.value[0] = 0;
	return 0;
}

static int tfa9874_mute_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct snd_soc_pcm_runtime *rtd;
	long mute = value->value.integer.value[0];
	int ret = -ENODEV, stop;

	if (mute < 0 || mute > 1)
		return -EINVAL;
	if (!mute)
		return 0;

	snd_soc_dpcm_mutex_lock(component->card);
	rtd = tfa9874_control_rtd(component);
	if (rtd) {
		struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);

		ret = q6afe_nxp_speaker_mute(cpu->dev->parent);
		stop = tfa9874_power_down_group(rtd);
		ret = ret ?: stop;
	}
	snd_soc_dpcm_mutex_unlock(component->card);
	return ret ?: 1;
}

static const struct snd_kcontrol_new tfa9874_controls[] = {
	SOC_ENUM_EXT("stereo Profile", tfa9874_profile_enum,
		     tfa9874_profile_get, tfa9874_profile_put),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "TFA_CHIP_SELECTOR",
		.info = tfa9874_control_info,
		.get = tfa9874_selection_get,
		.put = tfa9874_selection_put,
		.private_value = ARRAY_SIZE(tfa9874_chip_masks) - 1,
	}, {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Tfa Enable",
		.info = tfa9874_control_info,
		.get = tfa9874_enable_get,
		.put = tfa9874_enable_put,
		.private_value = 1,
	}, {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Tfa Mute",
		.info = tfa9874_control_info,
		.get = tfa9874_mute_get,
		.put = tfa9874_mute_put,
		.private_value = 1,
	},
};

static int tfa9874_component_probe(struct snd_soc_component *component)
{
	if (to_i2c_client(component->dev)->addr != TFA9874_ONEPLUS_RECEIVER_ADDR)
		return 0;

	return snd_soc_add_component_controls(component, tfa9874_controls,
					      ARRAY_SIZE(tfa9874_controls));
}

static const struct snd_soc_dapm_widget tfa9874_widgets[] = {
	SND_SOC_DAPM_OUTPUT("OUT"),
	SND_SOC_DAPM_INPUT("VI Feedback"),
};

static const struct snd_soc_dapm_route tfa9874_routes[] = {
	{ "OUT", NULL, "TFA9874 Playback" },
	{ "TFA9874 Capture", NULL, "VI Feedback" },
};

static const struct snd_soc_component_driver tfa9874_component = {
	.probe = tfa9874_component_probe,
	.dapm_widgets = tfa9874_widgets,
	.num_dapm_widgets = ARRAY_SIZE(tfa9874_widgets),
	.dapm_routes = tfa9874_routes,
	.num_dapm_routes = ARRAY_SIZE(tfa9874_routes),
};

static const struct snd_soc_dai_ops tfa9874_dai_ops = {
	.startup = tfa9874_dai_startup,
	.shutdown = tfa9874_dai_shutdown,
	.hw_params = tfa9874_dai_hw_params,
	.prepare = tfa9874_dai_prepare,
	.hw_free = tfa9874_dai_hw_free,
	.mute_stream = tfa9874_dai_mute,
};

static struct snd_soc_dai_driver tfa9874_dai = {
	.name = "tfa9874-aif",
	.playback = {
		.stream_name = "TFA9874 Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S24_LE,
	},
	.capture = {
		.stream_name = "TFA9874 Capture",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE,
	},
	.ops = &tfa9874_dai_ops,
};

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

static int tfa9874_reset(struct gpio_desc *reset)
{
	int ret;

	if (!reset)
		return 0;

	ret = gpiod_set_value_cansleep(reset, 1);
	if (ret)
		return ret;
	fsleep(1000);

	ret = gpiod_set_value_cansleep(reset, 0);
	if (ret)
		return ret;
	fsleep(1000);
	return 0;
}

static int tfa9874_powerdown(struct i2c_client *client)
{
	int control, ret;

	control = i2c_smbus_read_word_swapped(client, TFA9874_SYS_CTRL0_REG);
	if (control < 0)
		return control;
	if (control & TFA9874_I2CR)
		return -EBUSY;
	if ((control & TFA9874_POWER_MASK) == TFA9874_PWDN)
		return 0;

	control = (control & ~TFA9874_POWER_MASK) | TFA9874_PWDN;
	ret = i2c_smbus_write_word_swapped(client, TFA9874_SYS_CTRL0_REG, control);
	if (ret)
		return ret;

	control = i2c_smbus_read_word_swapped(client, TFA9874_SYS_CTRL0_REG);
	if (control < 0)
		return control;

	return (control & TFA9874_POWER_MASK) == TFA9874_PWDN ? 0 : -EIO;
}

static int tfa9874_identify(struct i2c_client *client, u16 *rev)
{
	struct device *dev = &client->dev;
	int revision;

	revision = i2c_smbus_read_word_swapped(client, TFA9874_REVISION_REG);
	if (revision < 0)
		return dev_err_probe(dev, revision, "Failed to read silicon revision\n");
	if ((revision & TFA9874_PART_MASK) != TFA9874_PART_ID)
		return dev_err_probe(dev, -ENODEV, "Unexpected part revision 0x%04x\n",
				     revision);

	*rev = revision;
	dev_info(dev, "TFA9874 revision 0x%04x\n", revision);
	return 0;
}

static int tfa9874_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	bool oneplus = of_device_is_compatible(dev->of_node, "oneplus,sm8150-tfa9874");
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
	struct gpio_desc *reset;
	struct tfa9874 *tfa;
	u16 revision = 0;
	int ret;

	if (oneplus && client->addr != TFA9874_ONEPLUS_RECEIVER_ADDR &&
	    client->addr != TFA9874_ONEPLUS_SPEAKER_ADDR)
		return dev_err_probe(dev, -ENODEV, "Unexpected OnePlus SM8150 amplifier address\n");

	reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	ret = IS_ERR(reset) ? PTR_ERR(reset) : tfa9874_reset(reset);
	if (!ret)
		ret = tfa9874_identify(client, &revision);
	if (!ret && IS_ENABLED(CONFIG_NVMEM))
		ret = PTR_ERR_OR_ZERO(devm_nvmem_register(dev, &config));
	if (!oneplus || ret == -EPROBE_DEFER)
		return ret;

	if (!ret)
		ret = tfa9874_powerdown(client);
	if (ret)
		dev_warn(dev, "Amplifier unavailable: %pe\n", ERR_PTR(ret));

	tfa = devm_kzalloc(dev, sizeof(*tfa), GFP_KERNEL);
	if (!tfa)
		return -ENOMEM;

	/* Keep the other links on the Tavil card available on amplifier faults. */
	tfa->probe_error = ret;
	tfa->revision = revision;
	tfa->reset = IS_ERR(reset) ? NULL : reset;
	tfa->playback_enabled = true;
	tfa->configured_slot = -1;
	mutex_init(&tfa->fw_lock);
	ret = devm_add_action_or_reset(dev, tfa9874_release_firmware, tfa);
	if (ret)
		return ret;
	i2c_set_clientdata(client, tfa);
	return devm_snd_soc_register_component(dev, &tfa9874_component, &tfa9874_dai, 1);
}

static const struct of_device_id tfa9874_of_match[2] = {
	{ .compatible = "nxp,tfa9874" },
};
MODULE_DEVICE_TABLE(of, tfa9874_of_match);

static struct i2c_driver tfa9874_driver = {
	.driver = {
		.name = "tfa9874",
		.of_match_table = tfa9874_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = tfa9874_probe,
};
module_i2c_driver(tfa9874_driver);

MODULE_DESCRIPTION("NXP TFA9874 amplifier");
MODULE_FIRMWARE(TFA9874_ONEPLUS_FIRMWARE);
MODULE_LICENSE("GPL");
