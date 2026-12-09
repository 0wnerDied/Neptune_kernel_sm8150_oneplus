// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2015-2019, The Linux Foundation. All rights reserved. */

#include <linux/cleanup.h>
#include <linux/compat.h>
#include <linux/firmware.h>
#include <linux/ioctl.h>
#include <linux/mfd/wcd934x/registers.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <sound/hwdep.h>

#include "wcd934x-mad.h"

#define WCD934X_CODEC_HWDEP	1000
#define WCD934X_MAD_CAL_TYPE	1
#define WCD934X_MAD_MAX_CAL	4096
#define WCD934X_MAD_CAL_FW	"wcd934x/wcd934x_mad_audio.bin"

#define WCD934X_MAD_RESET	BIT(1)
#define WCD934X_MAD_CLK		BIT(0)
#define WCD934X_MAD_AUDIO_EN	GENMASK(1, 0)

struct wcd934x_mad_request {
	u32 size;
	void __user *data;
	u32 type;
};

#ifdef CONFIG_COMPAT
struct wcd934x_mad_request32 {
	u32 size;
	compat_uptr_t data;
	u32 type;
};
#endif

struct wcd934x_mad_rms {
	u8 omit_samples;
	u8 comp_time;
	u8 mechanism;
	u8 diff_threshold;
	u8 threshold_low;
	u8 threshold_high;
	u8 reserved[2];
	u8 iir[36];
};

struct wcd934x_mad_cal {
	__le32 version;
	u8 input;
	u8 cycle_time;
	u8 settle_time;
	u8 reserved;
	u8 micbias[8];
	struct wcd934x_mad_rms audio;
	struct wcd934x_mad_rms beacon;
	u8 ultr_comp_time;
	u8 ultr_mechanism;
	u8 ultr_diff_threshold;
	u8 ultr_threshold_low;
	u8 ultr_threshold_high;
	u8 ultr_reserved[39];
};

static_assert(sizeof(struct wcd934x_mad_cal) == 148);

struct wcd934x_mad {
	struct mutex lock; /* Protects the calibration snapshot. */
	struct wcd934x_mad_cal cal;
	bool calibrated;
};

static int wcd934x_mad_store(struct snd_hwdep *hw, u32 size, u32 type,
			     const void __user *data)
{
	struct wcd934x_mad *mad = hw->private_data;
	struct wcd934x_mad_cal cal;

	if (type != WCD934X_MAD_CAL_TYPE || size < sizeof(cal) ||
	    size > WCD934X_MAD_MAX_CAL)
		return -EINVAL;
	if (copy_from_user(&cal, data, sizeof(cal)))
		return -EFAULT;

	guard(mutex)(&mad->lock);
	mad->cal = cal;
	mad->calibrated = true;
	return 0;
}

static int wcd934x_mad_ioctl(struct snd_hwdep *hw, struct file *file,
			     unsigned int cmd, unsigned long arg)
{
	struct wcd934x_mad_request req;

	if (cmd != _IOW('U', 1, struct wcd934x_mad_request))
		return -ENOIOCTLCMD;
	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	return wcd934x_mad_store(hw, req.size, req.type, req.data);
}

#ifdef CONFIG_COMPAT
static int wcd934x_mad_ioctl_compat(struct snd_hwdep *hw, struct file *file,
				    unsigned int cmd, unsigned long arg)
{
	struct wcd934x_mad_request32 req;

	if (cmd != _IOW('U', 1, struct wcd934x_mad_request32))
		return -ENOIOCTLCMD;
	if (copy_from_user(&req, compat_ptr(arg), sizeof(req)))
		return -EFAULT;

	return wcd934x_mad_store(hw, req.size, req.type, compat_ptr(req.data));
}
#endif

static void wcd934x_mad_free(struct snd_hwdep *hw)
{
	kfree(hw->private_data);
}

struct wcd934x_mad *wcd934x_mad_new(struct snd_card *card)
{
	struct wcd934x_mad *mad __free(kfree) = kzalloc_obj(*mad);
	struct snd_hwdep *hw;
	int ret;

	if (!mad)
		return ERR_PTR(-ENOMEM);

	mutex_init(&mad->lock);
	ret = snd_hwdep_new(card, "WCD934x", WCD934X_CODEC_HWDEP, &hw);
	if (ret)
		return ERR_PTR(ret);

	strscpy(hw->name, "WCD934x MAD calibration", sizeof(hw->name));
	hw->private_free = wcd934x_mad_free;
	hw->private_data = mad;
	hw->ops.ioctl = wcd934x_mad_ioctl;
#ifdef CONFIG_COMPAT
	hw->ops.ioctl_compat = wcd934x_mad_ioctl_compat;
#endif
	return no_free_ptr(mad);
}

static int wcd934x_mad_get_cal(struct wcd934x_mad *mad, struct device *dev,
			      struct wcd934x_mad_cal *cal)
{
	const struct firmware *fw;
	int ret;

	if (mad) {
		guard(mutex)(&mad->lock);
		if (mad->calibrated) {
			*cal = mad->cal;
			return 0;
		}
	}

	ret = request_firmware_direct(&fw, WCD934X_MAD_CAL_FW, dev);
	if (ret)
		return ret;
	if (fw->size < sizeof(*cal))
		ret = -EINVAL;
	else
		memcpy(cal, fw->data, sizeof(*cal));
	release_firmware(fw);
	return ret;
}

/* The audio, beacon and ultrasound threshold registers share this layout. */
static int wcd934x_mad_thresholds(struct regmap *map, unsigned int base,
				   u8 comp_time, u8 mechanism, u8 diff,
				   u8 low, u8 high)
{
	const struct reg_sequence thresholds[] = {
		{ base + 4, low },
		{ base + 5, high },
		{ base + 6, diff },
	};
	int ret;

	ret = regmap_update_bits(map, base, GENMASK(6, 4), comp_time << 4);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, base + 1, GENMASK(3, 2), mechanism << 2);
	if (ret)
		return ret;
	return regmap_multi_reg_write(map, thresholds, ARRAY_SIZE(thresholds));
}

static int wcd934x_mad_program_rms(struct regmap *map, unsigned int base,
				   const struct wcd934x_mad_rms *cal,
				   unsigned int diff_mask)
{
	int ret;

	ret = regmap_write(map, base + 7, cal->omit_samples);
	if (ret)
		return ret;
	ret = wcd934x_mad_thresholds(map, base, cal->comp_time, cal->mechanism,
				    cal->diff_threshold & diff_mask,
				    cal->threshold_low, cal->threshold_high);
	if (ret)
		return ret;

	for (unsigned int i = 0; i < ARRAY_SIZE(cal->iir); i++) {
		ret = regmap_update_bits(map, base + 8, GENMASK(5, 0), i);
		if (ret)
			return ret;
		ret = regmap_write(map, base + 9, cal->iir[i]);
		if (ret)
			return ret;
	}

	return 0;
}

int wcd934x_mad_disable(struct regmap *map)
{
	int ret, reset_ret, clk_ret;

	ret = regmap_clear_bits(map, WCD934X_SOC_MAD_AUDIO_CTL_1 + 1,
				WCD934X_MAD_AUDIO_EN);
	reset_ret = regmap_set_bits(map, WCD934X_CPE_SS_MAD_CTL, WCD934X_MAD_RESET);
	clk_ret = regmap_clear_bits(map, WCD934X_CPE_SS_MAD_CTL, WCD934X_MAD_CLK);
	return ret ?: reset_ret ?: clk_ret;
}

int wcd934x_mad_enable(struct wcd934x_mad *mad, struct device *dev,
		       struct regmap *map)
{
	struct wcd934x_mad_cal cal;
	int ret;

	ret = wcd934x_mad_get_cal(mad, dev, &cal);
	if (ret)
		return ret;

	ret = regmap_set_bits(map, WCD934X_SOC_MAD_AUDIO_CTL_1 + 1,
			      WCD934X_MAD_AUDIO_EN);
	if (ret)
		goto disable;
	ret = regmap_write(map, WCD934X_SOC_MAD_MAIN_CTL_2, cal.cycle_time);
	if (ret)
		goto disable;
	ret = regmap_update_bits(map, WCD934X_SOC_MAD_MAIN_CTL_1, GENMASK(7, 3),
				 cal.settle_time << 3);
	if (ret)
		goto disable;
	ret = wcd934x_mad_program_rms(map, WCD934X_SOC_MAD_AUDIO_CTL_1,
				     &cal.audio, GENMASK(5, 0));
	if (ret)
		goto disable;
	ret = wcd934x_mad_program_rms(map, WCD934X_SOC_MAD_BEACON_CTL_1,
				     &cal.beacon, GENMASK(4, 0));
	if (ret)
		goto disable;
	ret = wcd934x_mad_thresholds(map, WCD934X_SOC_MAD_ULTR_CTL_1,
				    cal.ultr_comp_time, cal.ultr_mechanism,
				    cal.ultr_diff_threshold & GENMASK(4, 0),
				    cal.ultr_threshold_low, cal.ultr_threshold_high);
	if (ret)
		goto disable;
	ret = regmap_set_bits(map, WCD934X_CPE_SS_MAD_CTL, WCD934X_MAD_CLK);
	if (ret)
		goto disable;
	ret = regmap_clear_bits(map, WCD934X_CPE_SS_MAD_CTL, WCD934X_MAD_RESET);
	if (!ret)
		return 0;

disable:
	wcd934x_mad_disable(map);
	return ret;
}
