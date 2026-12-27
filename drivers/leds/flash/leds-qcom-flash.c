// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022, 2024-2025 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/leds.h>
#include <linux/led-class-flash.h>
#include <linux/leds-qcom-flash.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/power/qcom_smb5.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/units.h>
#include <media/v4l2-flash-led-class.h>

/* registers definitions */
#define FLASH_REVISION_REG		0x00
#define FLASH_4CH_REVISION_V0P1		0x01

#define FLASH_TYPE_REG			0x04
#define FLASH_TYPE_VAL			0x18

#define FLASH_SUBTYPE_REG		0x05
#define FLASH_SUBTYPE_3CH_PM8150_VAL	0x04
#define FLASH_SUBTYPE_3CH_PMI8998_VAL	0x03
#define FLASH_SUBTYPE_4CH_VAL		0x07

#define FLASH_STS_3CH_OTST1		BIT(0)
#define FLASH_STS_3CH_OTST2		BIT(1)
#define FLASH_STS_3CH_OTST3		BIT(2)
#define FLASH_STS_3CH_BOB_THM_OVERLOAD	BIT(3)
#define FLASH_STS_3CH_VPH_DROOP		BIT(4)
#define FLASH_STS_3CH_BOB_ILIM_S1	BIT(5)
#define FLASH_STS_3CH_BOB_ILIM_S2	BIT(6)
#define FLASH_STS_3CH_BCL_IBAT		BIT(7)

#define FLASH_STS_4CH_VPH_LOW		BIT(0)
#define FLASH_STS_4CH_BCL_IBAT		BIT(1)
#define FLASH_STS_4CH_BOB_ILIM_S1	BIT(2)
#define FLASH_STS_4CH_BOB_ILIM_S2	BIT(3)
#define FLASH_STS_4CH_OTST2		BIT(4)
#define FLASH_STS_4CH_OTST1		BIT(5)
#define FLASH_STS_4CHG_BOB_THM_OVERLOAD	BIT(6)

#define FLASH_TIMER_EN_BIT		BIT(7)
#define FLASH_TIMER_VAL_MASK		GENMASK(6, 0)
#define FLASH_TIMER_STEP_MS		10

#define FLASH_STROBE_HW_SW_SEL_BIT	BIT(2)
#define SW_STROBE_VAL			0
#define HW_STROBE_VAL			1
#define FLASH_HW_STROBE_TRIGGER_SEL_BIT	BIT(1)
#define STROBE_LEVEL_TRIGGER_VAL	0
#define STROBE_EDGE_TRIGGER_VAL		1
#define FLASH_STROBE_POLARITY_BIT	BIT(0)
#define STROBE_ACTIVE_HIGH_VAL		1

#define FLASH_IRES_MASK_4CH		BIT(0)
#define FLASH_IRES_MASK_3CH		GENMASK(1, 0)
#define FLASH_IRES_12P5MA_VAL		0
#define FLASH_IRES_5MA_VAL_4CH		1
#define FLASH_IRES_5MA_VAL_3CH		3

/* constants */
#define FLASH_CURRENT_MAX_UA		1500000
#define TORCH_CURRENT_MAX_UA		500000
#define FLASH_TOTAL_CURRENT_MAX_UA	2000000
#define FLASH_CURRENT_DEFAULT_UA	1000000
#define TORCH_CURRENT_DEFAULT_UA	200000

#define TORCH_IRES_UA			5000
#define FLASH_IRES_UA			12500

#define FLASH_TIMEOUT_MAX_US		1280000
#define FLASH_TIMEOUT_STEP_US		10000

#define UA_PER_MA			1000

#define QCOM_FLASH_TORCH_MAX_BRIGHTNESS	500
#define QCOM_FLASH_COMPANION_TORCHES	3
#define QCOM_FLASH_COMPANION_SWITCHES	4

/* thermal threshold constants */
#define OTST_3CH_MIN_VAL		3
#define OTST1_4CH_V0P1_MIN_VAL		3

#define OTST1_MAX_CURRENT_UA		1000000
#define OTST2_MAX_CURRENT_UA		500000
#define OTST3_MAX_CURRENT_UA		200000

/* PM8150L battery and boost limits from the OnePlus SM8150 flash data. */
#define PM8150L_VPH_DROOP_CODE		5
#define PM8150L_VPH_MARGIN_UV		50000
#define PM8150L_VPH_MIN_UV		((25 + PM8150L_VPH_DROOP_CODE) * 100000 + \
					 PM8150L_VPH_MARGIN_UV)
#define PM8150L_BATTERY_OCP_UA		4500000
#define PM8150L_BATTERY_MAX_OCV_UV	4500000
#define PM8150L_FALLBACK_ESR_UOHM	200000
#define PM8150L_FLASH_MAX_VIN_UV		3850000
#define PM8150L_BOB_EFFICIENCY		900

#define PM8150L_HDRM_REG			0x4d
#define PM8150L_HDRM_325MV_100MV		0x84
#define PM8150L_AUTO_HDRM_REG		0x50
#define PM8150L_WARMUP_REG		0x51
#define PM8150L_ISC_DELAY_REG		0x52
#define PM8150L_THERM_RAMP_REG		0x55
#define PM8150L_THERM_RAMP_BACK_UP	BIT(7)
#define PM8150L_VPH_DROOP_REG		0x61
#define PM8150L_VPH_DROOP_HYST		GENMASK(5, 4)
#define PM8150L_VPH_DROOP_THRESH		GENMASK(2, 0)
#define PM8150L_VPH_DEBOUNCE_REG		0x62
#define PM8150L_FAULT_DETECT_REG		0x76
#define PM8150L_VPH_DROOP_DETECT		BIT(2)
#define PM8150L_OPEN_CIRCUIT_DETECT	BIT(1)
#define PM8150L_SHORT_CIRCUIT_DETECT	BIT(0)

enum hw_type {
	QCOM_MVFLASH_3CH,
	QCOM_MVFLASH_4CH,
};

enum led_mode {
	FLASH_MODE,
	TORCH_MODE,
};

enum led_strobe {
	SW_STROBE,
	HW_STROBE,
};

enum {
	REG_STATUS1,
	REG_STATUS2,
	REG_STATUS3,
	REG_CHAN_TIMER,
	REG_ITARGET,
	REG_MODULE_EN,
	REG_IRESOLUTION,
	REG_CHAN_STROBE,
	REG_CHAN_EN,
	REG_THERM_THRSH1,
	REG_THERM_THRSH2,
	REG_THERM_THRSH3,
	REG_TORCH_CLAMP,
	REG_MAX_COUNT,
};

static const struct reg_field mvflash_3ch_pmi8998_regs[REG_MAX_COUNT] = {
	[REG_STATUS1]		= REG_FIELD(0x08, 0, 5),
	[REG_STATUS2]		= REG_FIELD(0x09, 0, 7),
	[REG_STATUS3]		= REG_FIELD(0x0a, 0, 7),
	[REG_CHAN_TIMER]	= REG_FIELD_ID(0x40, 0, 7, 3, 1),
	[REG_ITARGET]		= REG_FIELD_ID(0x43, 0, 6, 3, 1),
	[REG_MODULE_EN]		= REG_FIELD(0x46, 7, 7),
	[REG_IRESOLUTION]	= REG_FIELD(0x47, 0, 5),
	[REG_CHAN_STROBE]	= REG_FIELD_ID(0x49, 0, 2, 3, 1),
	[REG_CHAN_EN]		= REG_FIELD(0x4c, 0, 2),
	[REG_THERM_THRSH1]	= REG_FIELD(0x56, 0, 2),
	[REG_THERM_THRSH2]	= REG_FIELD(0x57, 0, 2),
	[REG_THERM_THRSH3]	= REG_FIELD(0x58, 0, 2),
	[REG_TORCH_CLAMP]	= REG_FIELD(0xea, 0, 6),
};

static const struct reg_field mvflash_3ch_regs[REG_MAX_COUNT] = {
	[REG_STATUS1]		= REG_FIELD(0x08, 0, 7),
	[REG_STATUS2]		= REG_FIELD(0x09, 0, 7),
	[REG_STATUS3]		= REG_FIELD(0x0a, 0, 7),
	[REG_CHAN_TIMER]	= REG_FIELD_ID(0x40, 0, 7, 3, 1),
	[REG_ITARGET]		= REG_FIELD_ID(0x43, 0, 6, 3, 1),
	[REG_MODULE_EN]		= REG_FIELD(0x46, 7, 7),
	[REG_IRESOLUTION]	= REG_FIELD(0x47, 0, 5),
	[REG_CHAN_STROBE]	= REG_FIELD_ID(0x49, 0, 2, 3, 1),
	[REG_CHAN_EN]		= REG_FIELD(0x4c, 0, 2),
	[REG_THERM_THRSH1]	= REG_FIELD(0x56, 0, 2),
	[REG_THERM_THRSH2]	= REG_FIELD(0x57, 0, 2),
	[REG_THERM_THRSH3]	= REG_FIELD(0x58, 0, 2),
	[REG_TORCH_CLAMP]	= REG_FIELD(0xec, 0, 6),
};

static const struct reg_field mvflash_4ch_regs[REG_MAX_COUNT] = {
	[REG_STATUS1]		= REG_FIELD(0x06, 0, 7),
	[REG_STATUS2]		= REG_FIELD(0x07, 0, 6),
	[REG_STATUS3]		= REG_FIELD(0x09, 0, 7),
	[REG_CHAN_TIMER]	= REG_FIELD_ID(0x3e, 0, 7, 4, 1),
	[REG_ITARGET]		= REG_FIELD_ID(0x42, 0, 6, 4, 1),
	[REG_MODULE_EN]		= REG_FIELD(0x46, 7, 7),
	[REG_IRESOLUTION]	= REG_FIELD(0x49, 0, 3),
	[REG_CHAN_STROBE]	= REG_FIELD_ID(0x4a, 0, 6, 4, 1),
	[REG_CHAN_EN]		= REG_FIELD(0x4e, 0, 3),
	[REG_THERM_THRSH1]	= REG_FIELD(0x7a, 0, 2),
	[REG_THERM_THRSH2]	= REG_FIELD(0x78, 0, 2),
	[REG_TORCH_CLAMP]	= REG_FIELD(0xed, 0, 6),
};

struct qcom_flash_led;

struct qcom_flash_data {
	struct regmap		*regmap;
	struct v4l2_flash	**v4l2_flash;
	struct power_supply	*battery;
	const struct qcom_flash_pair *pair;
	struct qcom_flash_led	*leds[4];
	struct regmap_field     *r_fields[REG_MAX_COUNT];
	struct mutex		lock;
	enum hw_type		hw_type;
	u32			total_ua;
	u32			therm_thrsh_reg;
	u32			torch_brightness[QCOM_FLASH_COMPANION_TORCHES];
	u8			therm_thrsh[3];
	u8			leds_count;
	u8			max_channels;
	u8			chan_en_bits;
	u8			assigned_channels;
	u8			revision;
	u8			torch_clamp;
	bool			torch_switch_enabled;
};

struct qcom_flash_torch_cdev {
	struct led_classdev	cdev;
	struct qcom_flash_data	*flash_data;
	u8			index;
};

struct qcom_flash_switch_cdev {
	struct led_classdev	cdev;
	struct qcom_flash_data	*flash_data;
};

struct qcom_flash_led {
	struct qcom_flash_data		*flash_data;
	struct led_classdev_flash	flash;
	u32				max_flash_current_ua;
	u32				max_torch_current_ma;
	u32				max_timeout_ms;
	u32				flash_current_ua;
	u32				flash_timeout_ms;
	u32				current_in_use_ua;
	u8				chan_id[4];
	u8				chan_mask;
	u8				chan_count;
	bool				enabled;
};

static int set_flash_module_en(struct qcom_flash_led *led, bool en)
{
	struct qcom_flash_data *flash_data = led->flash_data;
	u8 chan_en_bits;
	int rc;

	chan_en_bits = flash_data->chan_en_bits;
	if (en)
		chan_en_bits |= led->chan_mask;
	else
		chan_en_bits &= ~led->chan_mask;

	rc = regmap_field_write(flash_data->r_fields[REG_MODULE_EN], !!chan_en_bits);
	if (!rc)
		flash_data->chan_en_bits = chan_en_bits;

	return rc;
}

static int qcom_flash_thermal_limit(struct qcom_flash_data *flash_data, u32 *limit_ua)
{
	bool three_chan = flash_data->hw_type == QCOM_MVFLASH_3CH;
	u32 sts;
	int i, rc, restore;

	/* Sample the thermal status at the lowest supported thresholds. */
	if (three_chan) {
		u8 min_thrsh[3];

		for (i = 0; i < ARRAY_SIZE(min_thrsh); i++)
			min_thrsh[i] = (flash_data->therm_thrsh[i] & ~GENMASK(2, 0)) |
				       OTST_3CH_MIN_VAL;

		rc = regmap_bulk_write(flash_data->regmap, flash_data->therm_thrsh_reg,
				       min_thrsh, sizeof(min_thrsh));
		if (!rc)
			rc = regmap_field_read(flash_data->r_fields[REG_STATUS2], &sts);

		restore = regmap_bulk_write(flash_data->regmap, flash_data->therm_thrsh_reg,
					    flash_data->therm_thrsh,
					    sizeof(flash_data->therm_thrsh));
		if (!rc)
			rc = restore;
	} else {
		for (i = 0; i < 2; i++) {
			u32 min_thrsh = (i == 0 && flash_data->revision == FLASH_4CH_REVISION_V0P1) ?
					OTST1_4CH_V0P1_MIN_VAL : 0;

			rc = regmap_field_write(flash_data->r_fields[REG_THERM_THRSH1 + i],
						min_thrsh);
			if (rc)
				break;
		}

		if (!rc)
			rc = regmap_field_read(flash_data->r_fields[REG_STATUS2], &sts);

		for (i = 0; i < 2; i++) {
			restore = regmap_field_write(flash_data->r_fields[REG_THERM_THRSH1 + i],
						     flash_data->therm_thrsh[i]);
			if (!rc)
				rc = restore;
		}
	}
	if (rc)
		return rc;

	if (flash_data->battery &&
	    (sts & (FLASH_STS_3CH_VPH_DROOP | FLASH_STS_3CH_BCL_IBAT |
		    FLASH_STS_3CH_BOB_ILIM_S1 | FLASH_STS_3CH_BOB_ILIM_S2 |
		    FLASH_STS_3CH_BOB_THM_OVERLOAD)))
		return -EAGAIN;

	*limit_ua = FLASH_TOTAL_CURRENT_MAX_UA;
	if (three_chan) {
		if (sts & FLASH_STS_3CH_OTST3)
			*limit_ua = OTST3_MAX_CURRENT_UA;
		else if (sts & FLASH_STS_3CH_OTST2)
			*limit_ua = OTST2_MAX_CURRENT_UA;
		else if (sts & FLASH_STS_3CH_OTST1)
			*limit_ua = OTST1_MAX_CURRENT_UA;
	} else {
		if (sts & FLASH_STS_4CH_OTST2)
			*limit_ua = OTST2_MAX_CURRENT_UA;
		else if (sts & FLASH_STS_4CH_OTST1)
			*limit_ua = OTST1_MAX_CURRENT_UA;
	}

	return 0;
}

static int set_flash_current(struct qcom_flash_led *led, u32 current_ua, enum led_mode mode)
{
	struct qcom_flash_data *flash_data = led->flash_data;
	u32 ires_ua;
	u8 shift, ires_mask = 0, ires_val = 0, chan_id, itarget;
	int i, rc;

	/*
	 * Split the current across the channels and set the
	 * IRESOLUTION and ITARGET registers accordingly.
	 */
	ires_ua = mode == FLASH_MODE ? FLASH_IRES_UA : TORCH_IRES_UA;
	itarget = current_ua / (led->chan_count * ires_ua) - 1;

	for (i = 0; i < led->chan_count; i++) {
		chan_id = led->chan_id[i];

		rc = regmap_fields_write(flash_data->r_fields[REG_ITARGET], chan_id, itarget);
		if (rc)
			return rc;

		if (flash_data->hw_type == QCOM_MVFLASH_3CH) {
			shift = chan_id * 2;
			ires_mask |= FLASH_IRES_MASK_3CH << shift;
			ires_val |= ((mode == FLASH_MODE) ?
				(FLASH_IRES_12P5MA_VAL << shift) :
				(FLASH_IRES_5MA_VAL_3CH << shift));
		} else if (flash_data->hw_type == QCOM_MVFLASH_4CH) {
			shift = chan_id;
			ires_mask |= FLASH_IRES_MASK_4CH << shift;
			ires_val |= ((mode == FLASH_MODE) ?
				(FLASH_IRES_12P5MA_VAL << shift) :
				(FLASH_IRES_5MA_VAL_4CH << shift));
		} else {
			dev_err(led->flash.led_cdev.dev,
					"HW type %d is not supported\n", flash_data->hw_type);
			return -EOPNOTSUPP;
		}
	}

	return regmap_field_update_bits(flash_data->r_fields[REG_IRESOLUTION], ires_mask, ires_val);
}

static int set_flash_timeout(struct qcom_flash_led *led, u32 timeout_ms)
{
	struct qcom_flash_data *flash_data = led->flash_data;
	u8 timer = 0;
	int rc, i;

	timeout_ms = min(timeout_ms, led->max_timeout_ms);
	/* Code zero selects the first 10 ms interval. */
	if (timeout_ms)
		timer = FLASH_TIMER_EN_BIT |
			FIELD_PREP(FLASH_TIMER_VAL_MASK, timeout_ms / FLASH_TIMER_STEP_MS - 1);

	for (i = 0; i < led->chan_count; i++) {
		rc = regmap_fields_write(flash_data->r_fields[REG_CHAN_TIMER],
					 led->chan_id[i], timer);
		if (rc)
			return rc;
	}

	return 0;
}

static int qcom_flash_disable(struct qcom_flash_led *led)
{
	struct qcom_flash_data *flash_data = led->flash_data;
	int rc;

	if (!led->enabled && !led->current_in_use_ua &&
	    !(flash_data->chan_en_bits & led->chan_mask))
		return 0;

	rc = regmap_field_update_bits(flash_data->r_fields[REG_CHAN_EN], led->chan_mask, 0);
	if (rc)
		return rc;

	led->enabled = false;
	flash_data->total_ua -= led->current_in_use_ua;
	led->current_in_use_ua = 0;
	return set_flash_module_en(led, false);
}

static int qcom_flash_enable(struct qcom_flash_led *led, enum led_strobe strobe)
{
	struct qcom_flash_data *flash_data = led->flash_data;
	u8 strobe_sel;
	int rc, i;

	strobe_sel = FIELD_PREP(FLASH_STROBE_HW_SW_SEL_BIT,
				strobe == SW_STROBE ? SW_STROBE_VAL : HW_STROBE_VAL) |
		     FIELD_PREP(FLASH_HW_STROBE_TRIGGER_SEL_BIT, STROBE_LEVEL_TRIGGER_VAL) |
		     FIELD_PREP(FLASH_STROBE_POLARITY_BIT, STROBE_ACTIVE_HIGH_VAL);

	for (i = 0; i < led->chan_count; i++) {
		rc = regmap_fields_write(flash_data->r_fields[REG_CHAN_STROBE],
					 led->chan_id[i], strobe_sel);
		if (rc)
			return rc;
	}

	led->enabled = true;
	return regmap_field_update_bits(flash_data->r_fields[REG_CHAN_EN],
					led->chan_mask, led->chan_mask);
}

static u32 pm8150l_flash_battery_limit(int ocv_uv, int resistance_uohm, int current_ua)
{
	s64 discharge_limit_ua, spare_ua;
	u32 vph_uv;
	u64 power;

	if (ocv_uv <= PM8150L_VPH_MIN_UV || ocv_uv > PM8150L_BATTERY_MAX_OCV_UV ||
	    resistance_uohm <= 0)
		return 0;

	discharge_limit_ua = div_s64((s64)(ocv_uv - PM8150L_VPH_MIN_UV) * MICRO, resistance_uohm);
	if (discharge_limit_ua <= PM8150L_BATTERY_OCP_UA) {
		vph_uv = PM8150L_VPH_MIN_UV;
	} else {
		discharge_limit_ua = PM8150L_BATTERY_OCP_UA;
		vph_uv = ocv_uv - div_s64(discharge_limit_ua * resistance_uohm, MICRO);
	}

	/* Negative power_supply current is discharge. Ignore charge headroom. */
	spare_ua = discharge_limit_ua + min(current_ua, 0);
	if (spare_ua <= 0)
		return 0;

	power = (u64)spare_ua * vph_uv * PM8150L_BOB_EFFICIENCY;
	return min_t(u64, div64_u64(power, (u64)PM8150L_FLASH_MAX_VIN_UV * PERMILLE),
		     FLASH_TOTAL_CURRENT_MAX_UA);
}

static bool qcom_flash_telemetry_missing(int rc)
{
	return rc == -ENODATA || rc == -EOPNOTSUPP || rc == -EINVAL;
}

static int qcom_flash_limit_by_battery(struct power_supply *battery, u32 *limit_ua)
{
	union power_supply_propval present, ocv, resistance, current_ua;
	u32 battery_limit_ua;
	int rc;

	rc = power_supply_get_property(battery, POWER_SUPPLY_PROP_PRESENT, &present);
	if (rc || present.intval != 1)
		return rc ?: -ENODATA;

	rc = power_supply_get_property(battery, POWER_SUPPLY_PROP_INTERNAL_RESISTANCE, &resistance);
	if (!rc)
		rc = power_supply_get_property(battery, POWER_SUPPLY_PROP_VOLTAGE_OCV, &ocv);
	if (rc) {
		if (!qcom_flash_telemetry_missing(rc))
			return rc;
		rc = power_supply_get_property(battery, POWER_SUPPLY_PROP_VOLTAGE_NOW, &ocv);
		if (rc)
			return qcom_flash_telemetry_missing(rc) ? 0 : rc;
		ocv.intval = min(ocv.intval, PM8150L_BATTERY_MAX_OCV_UV);
		resistance.intval = PM8150L_FALLBACK_ESR_UOHM;
	}

	rc = qcom_smb5_read_live_battery_current(battery, &current_ua);
	if (rc) {
		if (!qcom_flash_telemetry_missing(rc))
			return rc;
		rc = power_supply_get_property(battery, POWER_SUPPLY_PROP_CURRENT_NOW, &current_ua);
		if (rc) {
			if (!qcom_flash_telemetry_missing(rc))
				return rc;
			current_ua.intval = 0;
		}
	}

	battery_limit_ua = pm8150l_flash_battery_limit(ocv.intval, resistance.intval,
						       current_ua.intval);
	*limit_ua = min(*limit_ua, battery_limit_ua);
	return 0;
}

static int qcom_flash_output_limit(struct qcom_flash_data *flash_data, u32 *limit_ua)
{
	int rc;

	rc = qcom_flash_thermal_limit(flash_data, limit_ua);
	if (rc)
		return rc;

	if (IS_REACHABLE(CONFIG_CHARGER_QCOM_SMB2) && flash_data->battery)
		return qcom_flash_limit_by_battery(flash_data->battery, limit_ua);

	return 0;
}

static int qcom_flash_set_output_locked(struct qcom_flash_led *led, enum led_mode mode,
					enum led_strobe strobe, u32 current_ua, u32 timeout_ms)
{
	struct qcom_flash_data *flash_data = led->flash_data;
	u32 step = (mode == FLASH_MODE ? FLASH_IRES_UA : TORCH_IRES_UA) * led->chan_count;
	u32 limit_ua;
	int rc;

	lockdep_assert_held(&flash_data->lock);
	rc = qcom_flash_disable(led);
	if (rc || !current_ua)
		return rc;
	if (flash_data->battery && strobe == HW_STROBE)
		return -EOPNOTSUPP;

	rc = qcom_flash_output_limit(flash_data, &limit_ua);
	if (rc)
		return rc;

	if (limit_ua <= flash_data->total_ua)
		return -EAGAIN;
	current_ua = min(max(current_ua, step), limit_ua - flash_data->total_ua);
	current_ua = rounddown(current_ua, step);
	if (!current_ua)
		return -EAGAIN;

	rc = set_flash_current(led, current_ua, mode);
	if (rc)
		return rc;
	rc = set_flash_timeout(led, timeout_ms);
	if (rc)
		return rc;

	rc = set_flash_module_en(led, true);
	if (!rc) {
		led->current_in_use_ua = current_ua;
		flash_data->total_ua += current_ua;
		rc = qcom_flash_enable(led, strobe);
	}
	if (rc)
		qcom_flash_disable(led);

	return rc;
}

static int qcom_flash_set_output(struct qcom_flash_led *led, enum led_mode mode,
				 enum led_strobe strobe, u32 current_ua, u32 timeout_ms)
{
	struct qcom_flash_data *flash_data = led->flash_data;

	guard(mutex)(&flash_data->lock);
	if (flash_data->pair)
		return -EBUSY;

	return qcom_flash_set_output_locked(led, mode, strobe, current_ua, timeout_ms);
}

static inline struct qcom_flash_led *flcdev_to_qcom_fled(struct led_classdev_flash *flcdev)
{
	return container_of(flcdev, struct qcom_flash_led, flash);
}

static int qcom_flash_brightness_set(struct led_classdev_flash *fled_cdev, u32 brightness)
{
	struct qcom_flash_led *led = flcdev_to_qcom_fled(fled_cdev);

	WRITE_ONCE(led->flash_current_ua, min(led->max_flash_current_ua, brightness));
	return 0;
}

static int qcom_flash_timeout_set(struct led_classdev_flash *fled_cdev, u32 timeout)
{
	struct qcom_flash_led *led = flcdev_to_qcom_fled(fled_cdev);

	WRITE_ONCE(led->flash_timeout_ms, timeout / USEC_PER_MSEC);
	return 0;
}

static int qcom_flash_strobe_set(struct led_classdev_flash *fled_cdev, bool state)
{
	struct qcom_flash_led *led = flcdev_to_qcom_fled(fled_cdev);
	u32 current_ua = state ? READ_ONCE(led->flash_current_ua) : 0;

	return qcom_flash_set_output(led, FLASH_MODE, SW_STROBE, current_ua,
				     READ_ONCE(led->flash_timeout_ms));
}

static int qcom_flash_strobe_get(struct led_classdev_flash *fled_cdev, bool *state)
{
	struct qcom_flash_led *led = flcdev_to_qcom_fled(fled_cdev);

	guard(mutex)(&led->flash_data->lock);
	*state = led->enabled;
	return 0;
}

static int qcom_flash_fault_get(struct led_classdev_flash *fled_cdev, u32 *fault)
{
	struct qcom_flash_led *led = flcdev_to_qcom_fled(fled_cdev);
	struct qcom_flash_data *flash_data = led->flash_data;
	u8 shift, chan_id, chan_mask = 0;
	u8 ot_mask = 0, oc_mask = 0, uv_mask = 0;
	u32 val, fault_sts = 0;
	int i, rc;

	rc = regmap_field_read(flash_data->r_fields[REG_STATUS1], &val);
	if (rc)
		return rc;

	for (i = 0; i < led->chan_count; i++) {
		chan_id = led->chan_id[i];
		shift = chan_id * 2;

		if (val & BIT(shift))
			fault_sts |= LED_FAULT_SHORT_CIRCUIT;

		chan_mask |= BIT(chan_id);
	}

	rc = regmap_field_read(flash_data->r_fields[REG_STATUS2], &val);
	if (rc)
		return rc;

	if (flash_data->hw_type == QCOM_MVFLASH_3CH) {
		ot_mask = FLASH_STS_3CH_OTST1 |
			  FLASH_STS_3CH_OTST2 |
			  FLASH_STS_3CH_OTST3 |
			  FLASH_STS_3CH_BOB_THM_OVERLOAD;
		oc_mask = FLASH_STS_3CH_BOB_ILIM_S1 |
			  FLASH_STS_3CH_BOB_ILIM_S2 |
			  FLASH_STS_3CH_BCL_IBAT;
		uv_mask = FLASH_STS_3CH_VPH_DROOP;
	} else if (flash_data->hw_type == QCOM_MVFLASH_4CH) {
		ot_mask = FLASH_STS_4CH_OTST2 |
			  FLASH_STS_4CH_OTST1 |
			  FLASH_STS_4CHG_BOB_THM_OVERLOAD;
		oc_mask = FLASH_STS_4CH_BCL_IBAT |
			  FLASH_STS_4CH_BOB_ILIM_S1 |
			  FLASH_STS_4CH_BOB_ILIM_S2;
		uv_mask = FLASH_STS_4CH_VPH_LOW;
	}

	if (val & ot_mask)
		fault_sts |= LED_FAULT_OVER_TEMPERATURE;

	if (val & oc_mask)
		fault_sts |= LED_FAULT_OVER_CURRENT;

	if (val & uv_mask)
		fault_sts |= LED_FAULT_INPUT_VOLTAGE;

	rc = regmap_field_read(flash_data->r_fields[REG_STATUS3], &val);
	if (rc)
		return rc;

	if (flash_data->hw_type == QCOM_MVFLASH_3CH) {
		if (val & chan_mask)
			fault_sts |= LED_FAULT_TIMEOUT;
	} else if (flash_data->hw_type == QCOM_MVFLASH_4CH) {
		for (i = 0; i < led->chan_count; i++) {
			chan_id = led->chan_id[i];
			shift = chan_id * 2;

			if (val & BIT(shift))
				fault_sts |= LED_FAULT_TIMEOUT;
		}
	}

	*fault = fault_sts;
	return 0;
}

static int qcom_flash_led_brightness_set(struct led_classdev *led_cdev,
					enum led_brightness brightness)
{
	struct led_classdev_flash *fled_cdev = lcdev_to_flcdev(led_cdev);
	struct qcom_flash_led *led = flcdev_to_qcom_fled(fled_cdev);
	u32 current_ua = brightness * led->max_torch_current_ma * UA_PER_MA / LED_FULL;

	return qcom_flash_set_output(led, TORCH_MODE, SW_STROBE, current_ua, 0);
}

static const struct led_flash_ops qcom_flash_ops = {
	.flash_brightness_set = qcom_flash_brightness_set,
	.strobe_set = qcom_flash_strobe_set,
	.strobe_get = qcom_flash_strobe_get,
	.timeout_set = qcom_flash_timeout_set,
	.fault_get = qcom_flash_fault_get,
};

/* A validated pair contains both flash LED devices of a guarded controller. */
int qcom_flash_pair_get_limits(const struct qcom_flash_pair *pair, u32 torch_ma[2])
{
	struct qcom_flash_led *first, *second;

	if (!pair->leds[0] || !pair->leds[1] || pair->leds[0] == pair->leds[1] ||
	    pair->leds[0]->ops != &qcom_flash_ops || pair->leds[1]->ops != &qcom_flash_ops)
		return -EINVAL;

	first = flcdev_to_qcom_fled(pair->leds[0]);
	second = flcdev_to_qcom_fled(pair->leds[1]);
	if (first->flash_data != second->flash_data || first->flash_data->leds_count != 2 ||
	    !first->flash_data->battery)
		return -EINVAL;

	torch_ma[0] = first->max_torch_current_ma;
	torch_ma[1] = second->max_torch_current_ma;

	return 0;
}
EXPORT_SYMBOL_GPL(qcom_flash_pair_get_limits);

int qcom_flash_pair_acquire(const struct qcom_flash_pair *pair)
{
	struct qcom_flash_data *flash_data = flcdev_to_qcom_fled(pair->leds[0])->flash_data;

	guard(mutex)(&flash_data->lock);
	if (flash_data->pair || flash_data->total_ua)
		return -EBUSY;

	flash_data->pair = pair;
	flash_data->torch_switch_enabled = false;
	return 0;
}
EXPORT_SYMBOL_GPL(qcom_flash_pair_acquire);

static int qcom_flash_pair_disable(const struct qcom_flash_pair *pair)
{
	int rc, second;

	rc = qcom_flash_disable(flcdev_to_qcom_fled(pair->leds[0]));
	second = qcom_flash_disable(flcdev_to_qcom_fled(pair->leds[1]));

	return rc ?: second;
}

int qcom_flash_pair_release(const struct qcom_flash_pair *pair)
{
	struct qcom_flash_data *flash_data = flcdev_to_qcom_fled(pair->leds[0])->flash_data;
	int rc;

	guard(mutex)(&flash_data->lock);
	if (flash_data->pair != pair)
		return -EACCES;

	rc = qcom_flash_pair_disable(pair);
	flash_data->pair = NULL;

	return rc;
}
EXPORT_SYMBOL_GPL(qcom_flash_pair_release);

int qcom_flash_pair_available(const struct qcom_flash_pair *pair, u32 *current_ua)
{
	struct qcom_flash_data *flash_data = flcdev_to_qcom_fled(pair->leds[0])->flash_data;
	int rc;

	guard(mutex)(&flash_data->lock);
	if (flash_data->pair != pair)
		return -EACCES;

	rc = qcom_flash_output_limit(flash_data, current_ua);
	if (!rc)
		*current_ua -= min(*current_ua, flash_data->total_ua);

	return rc;
}
EXPORT_SYMBOL_GPL(qcom_flash_pair_available);

int qcom_flash_pair_set(const struct qcom_flash_pair *pair, bool flash, const u32 current_ma[2])
{
	struct qcom_flash_data *flash_data = flcdev_to_qcom_fled(pair->leds[0])->flash_data;
	unsigned int i;
	int rc;

	guard(mutex)(&flash_data->lock);
	if (flash_data->pair != pair)
		return -EACCES;

	rc = qcom_flash_pair_disable(pair);
	if (rc)
		return rc;

	for (i = 0; i < ARRAY_SIZE(pair->leds); i++) {
		struct qcom_flash_led *led = flcdev_to_qcom_fled(pair->leds[i]);
		u32 limit_ua = flash ? led->max_flash_current_ua :
				       led->max_torch_current_ma * UA_PER_MA;
		u32 current_ua = min(current_ma[i], limit_ua / UA_PER_MA) * UA_PER_MA;

		if (!current_ua)
			continue;
		rc = qcom_flash_set_output_locked(led, flash ? FLASH_MODE : TORCH_MODE, SW_STROBE,
						  current_ua, flash ? led->max_timeout_ms : 0);
		if (rc) {
			qcom_flash_pair_disable(pair);
			return rc;
		}
	}

	return 0;
}
EXPORT_SYMBOL_GPL(qcom_flash_pair_set);

#if IS_ENABLED(CONFIG_V4L2_FLASH_LED_CLASS)
static int qcom_flash_external_strobe_set(struct v4l2_flash *v4l2_flash, bool enable)
{
	struct qcom_flash_led *led = flcdev_to_qcom_fled(v4l2_flash->fled_cdev);
	u32 current_ua = enable ? READ_ONCE(led->flash_current_ua) : 0;

	return qcom_flash_set_output(led, FLASH_MODE, HW_STROBE, current_ua,
				     READ_ONCE(led->flash_timeout_ms));
}

static enum led_brightness
qcom_flash_intensity_to_led_brightness(struct v4l2_flash *v4l2_flash, s32 intensity)
{
	struct led_classdev_flash *fled_cdev = v4l2_flash->fled_cdev;
	struct qcom_flash_led *led = flcdev_to_qcom_fled(fled_cdev);
	u32 current_ma = intensity / UA_PER_MA;

	current_ma = min_t(u32, current_ma, led->max_torch_current_ma);
	if (!current_ma)
		return LED_OFF;

	return (current_ma * LED_FULL) / led->max_torch_current_ma;
}

static s32 qcom_flash_brightness_to_led_intensity(struct v4l2_flash *v4l2_flash,
					enum led_brightness brightness)
{
	struct led_classdev_flash *fled_cdev = v4l2_flash->fled_cdev;
	struct qcom_flash_led *led = flcdev_to_qcom_fled(fled_cdev);

	return (brightness * led->max_torch_current_ma * UA_PER_MA) / LED_FULL;
}

static const struct v4l2_flash_ops qcom_v4l2_flash_ops = {
	.external_strobe_set = qcom_flash_external_strobe_set,
	.intensity_to_led_brightness = qcom_flash_intensity_to_led_brightness,
	.led_brightness_to_intensity = qcom_flash_brightness_to_led_intensity,
};

static int
qcom_flash_v4l2_init(struct device *dev, struct qcom_flash_led *led, struct fwnode_handle *fwnode)
{
	struct qcom_flash_data *flash_data = led->flash_data;
	struct v4l2_flash_config v4l2_cfg = { 0 };
	struct led_flash_setting *intensity = &v4l2_cfg.intensity;
	struct v4l2_flash *v4l2_flash;

	if (!(led->flash.led_cdev.flags & LED_DEV_CAP_FLASH))
		return 0;

	intensity->min = intensity->step = TORCH_IRES_UA * led->chan_count;
	intensity->max = led->max_torch_current_ma * UA_PER_MA;
	intensity->val = min_t(u32, intensity->max, TORCH_CURRENT_DEFAULT_UA);

	strscpy(v4l2_cfg.dev_name, led->flash.led_cdev.dev->kobj.name,
					sizeof(v4l2_cfg.dev_name));

	v4l2_cfg.has_external_strobe = !flash_data->battery;
	v4l2_cfg.flash_faults = LED_FAULT_INPUT_VOLTAGE |
				LED_FAULT_OVER_CURRENT |
				LED_FAULT_SHORT_CIRCUIT |
				LED_FAULT_OVER_TEMPERATURE |
				LED_FAULT_TIMEOUT;

	v4l2_flash = v4l2_flash_init(dev, fwnode, &led->flash, &qcom_v4l2_flash_ops, &v4l2_cfg);
	if (IS_ERR(v4l2_flash))
		return PTR_ERR(v4l2_flash);

	flash_data->v4l2_flash[flash_data->leds_count] = v4l2_flash;
	return 0;
}
# else
static int
qcom_flash_v4l2_init(struct device *dev, struct qcom_flash_led *led, struct fwnode_handle *fwnode)
{
	return 0;
}
#endif

static int qcom_flash_register_led_device(struct device *dev,
		struct fwnode_handle *node, struct qcom_flash_led *led)
{
	struct qcom_flash_data *flash_data = led->flash_data;
	struct led_init_data init_data;
	struct led_classdev_flash *flash = &led->flash;
	struct led_flash_setting *brightness, *timeout;
	u32 current_ua, timeout_us;
	u32 channels[ARRAY_SIZE(led->chan_id)];
	int i, rc, count;
	u8 torch_clamp;

	count = fwnode_property_count_u32(node, "led-sources");
	if (count <= 0) {
		dev_err(dev, "No led-sources specified\n");
		return -ENODEV;
	}

	if (count > flash_data->max_channels) {
		dev_err(dev, "led-sources count %u exceeds maximum channel count %u\n",
				count, flash_data->max_channels);
		return -EINVAL;
	}

	rc = fwnode_property_read_u32_array(node, "led-sources", channels, count);
	if (rc < 0) {
		dev_err(dev, "Failed to read led-sources property, rc=%d\n", rc);
		return rc;
	}

	led->chan_count = count;

	for (i = 0; i < count; i++) {
		if ((channels[i] == 0) || (channels[i] > flash_data->max_channels)) {
			dev_err(dev, "led-source out of HW support range [1-%u]\n",
					flash_data->max_channels);
			return -EINVAL;
		}

		led->chan_id[i] = channels[i] - 1;
		if (flash_data->assigned_channels & BIT(led->chan_id[i]))
			return dev_err_probe(dev, -EINVAL, "Duplicate flash LED channel\n");

		led->chan_mask |= BIT(led->chan_id[i]);
		flash_data->assigned_channels |= BIT(led->chan_id[i]);
	}

	rc = fwnode_property_read_u32(node, "led-max-microamp", &current_ua);
	if (rc < 0) {
		dev_err(dev, "Failed to read led-max-microamp property, rc=%d\n", rc);
		return rc;
	}

	if (current_ua < TORCH_IRES_UA * led->chan_count)
		return dev_err_probe(dev, -EINVAL, "Torch current below hardware minimum\n");

	current_ua = min_t(u32, current_ua, TORCH_CURRENT_MAX_UA * led->chan_count);
	led->max_torch_current_ma = current_ua / UA_PER_MA;

	torch_clamp = (current_ua / led->chan_count) / TORCH_IRES_UA;
	if (torch_clamp != 0)
		torch_clamp--;

	flash_data->torch_clamp = max_t(u8, flash_data->torch_clamp, torch_clamp);

	if (fwnode_property_present(node, "flash-max-microamp")) {
		flash->led_cdev.flags |= LED_DEV_CAP_FLASH;

		rc = fwnode_property_read_u32(node, "flash-max-microamp", &current_ua);
		if (rc < 0) {
			dev_err(dev, "Failed to read flash-max-microamp property, rc=%d\n",
					rc);
			return rc;
		}

		if (current_ua < FLASH_IRES_UA * led->chan_count)
			return dev_err_probe(dev, -EINVAL,
					     "Flash current below hardware minimum\n");

		current_ua = min_t(u32, current_ua, FLASH_CURRENT_MAX_UA * led->chan_count);
		current_ua = min_t(u32, current_ua, FLASH_TOTAL_CURRENT_MAX_UA);

		/* Initialize flash class LED device brightness settings */
		brightness = &flash->brightness;
		brightness->min = brightness->step = FLASH_IRES_UA * led->chan_count;
		brightness->max = current_ua;
		brightness->val = min_t(u32, current_ua, FLASH_CURRENT_DEFAULT_UA);

		led->max_flash_current_ua = current_ua;
		led->flash_current_ua = brightness->val;

		rc = fwnode_property_read_u32(node, "flash-max-timeout-us", &timeout_us);
		if (rc < 0) {
			dev_err(dev, "Failed to read flash-max-timeout-us property, rc=%d\n",
					rc);
			return rc;
		}
		if (timeout_us < FLASH_TIMEOUT_STEP_US)
			return dev_err_probe(dev, -EINVAL,
					     "Flash timeout below hardware minimum\n");

		timeout_us = min_t(u32, timeout_us, FLASH_TIMEOUT_MAX_US);

		/* Initialize flash class LED device timeout settings */
		timeout = &flash->timeout;
		timeout->min = timeout->step = FLASH_TIMEOUT_STEP_US;
		timeout->val = timeout->max = timeout_us;

		led->max_timeout_ms = led->flash_timeout_ms = timeout_us / USEC_PER_MSEC;

		flash->ops = &qcom_flash_ops;
	}

	flash->led_cdev.brightness_set_blocking = qcom_flash_led_brightness_set;

	init_data.fwnode = node;
	init_data.devicename = NULL;
	init_data.default_label = NULL;
	init_data.devname_mandatory = false;

	rc = devm_led_classdev_flash_register_ext(dev, flash, &init_data);
	if (rc < 0) {
		dev_err(dev, "Register flash LED classdev failed, rc=%d\n", rc);
		return rc;
	}

	return qcom_flash_v4l2_init(dev, led, node);
}

static void qcom_flash_put_battery(void *data)
{
	power_supply_put(data);
}

struct qcom_flash_battery_match {
	struct fwnode_handle *node;
	struct power_supply *battery;
};

static int qcom_flash_match_battery(struct power_supply *psy, void *data)
{
	struct qcom_flash_battery_match *match = data;
	struct power_supply *battery;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY || !psy->dev.parent ||
	    dev_fwnode(psy->dev.parent) != match->node)
		return 0;
	if (match->battery)
		return -EINVAL;

	battery = power_supply_get_by_name(psy->desc->name);
	if (battery != psy) {
		if (battery)
			power_supply_put(battery);
		return -EPROBE_DEFER;
	}

	match->battery = battery;
	return 0;
}

static int qcom_flash_find_battery(struct device *dev, struct qcom_flash_data *flash_data)
{
	struct qcom_flash_battery_match match = {};
	struct power_supply *battery;
	int ret;

	match.node = fwnode_find_reference(dev_fwnode(dev), "power-supplies", 0);
	if (IS_ERR(match.node))
		return -ENODEV;

	ret = power_supply_for_each_psy(&match, qcom_flash_match_battery);
	fwnode_handle_put(match.node);
	battery = match.battery;
	if (ret) {
		if (battery)
			power_supply_put(battery);
		return ret;
	}
	if (!battery)
		return -EPROBE_DEFER;

	if (!device_link_add(dev, battery->dev.parent, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		power_supply_put(battery);
		return -EINVAL;
	}

	ret = devm_add_action_or_reset(dev, qcom_flash_put_battery, battery);
	if (!ret)
		flash_data->battery = battery;
	return ret;
}

static int pm8150l_flash_init(struct regmap *regmap, u32 base)
{
	static const struct {
		u8 reg;
		u8 mask;
		u8 value;
	} settings[] = {
		{ PM8150L_HDRM_REG, U8_MAX, PM8150L_HDRM_325MV_100MV },
		{ PM8150L_HDRM_REG + 1, U8_MAX, PM8150L_HDRM_325MV_100MV },
		{ PM8150L_HDRM_REG + 2, U8_MAX, PM8150L_HDRM_325MV_100MV },
		{ PM8150L_AUTO_HDRM_REG, GENMASK(2, 0), GENMASK(2, 0) },
		{ PM8150L_WARMUP_REG, GENMASK(1, 0), 2 },
		{ PM8150L_ISC_DELAY_REG, GENMASK(1, 0), 3 },
		{ PM8150L_THERM_RAMP_REG, PM8150L_THERM_RAMP_BACK_UP, PM8150L_THERM_RAMP_BACK_UP },
		{ PM8150L_VPH_DROOP_REG, PM8150L_VPH_DROOP_HYST | PM8150L_VPH_DROOP_THRESH,
		  FIELD_PREP_CONST(PM8150L_VPH_DROOP_HYST, 2) |
		  FIELD_PREP_CONST(PM8150L_VPH_DROOP_THRESH, PM8150L_VPH_DROOP_CODE) },
		{ PM8150L_VPH_DEBOUNCE_REG, GENMASK(1, 0), 2 },
		{ PM8150L_FAULT_DETECT_REG, GENMASK(2, 0), PM8150L_VPH_DROOP_DETECT |
		  PM8150L_OPEN_CIRCUIT_DETECT | PM8150L_SHORT_CIRCUIT_DETECT },
	};
	int i, rc;

	for (i = 0; i < ARRAY_SIZE(settings); i++) {
		rc = regmap_update_bits(regmap, base + settings[i].reg,
					settings[i].mask, settings[i].value);
		if (rc)
			return rc;
	}

	return 0;
}

static u32 qcom_flash_torch_brightness_to_ua(const struct qcom_flash_led *led,
					     unsigned int brightness)
{
	if (!brightness)
		return 0;

	brightness = min_t(unsigned int, brightness, QCOM_FLASH_TORCH_MAX_BRIGHTNESS);
	return div_u64((u64)brightness * led->max_torch_current_ma * UA_PER_MA,
		       QCOM_FLASH_TORCH_MAX_BRIGHTNESS);
}

static int qcom_flash_disable_all_locked(struct qcom_flash_data *flash_data)
{
	unsigned int i, count = min_t(unsigned int, flash_data->leds_count,
				      QCOM_FLASH_COMPANION_TORCHES);
	int rc = 0;

	lockdep_assert_held(&flash_data->lock);
	for (i = 0; i < count; i++) {
		int err;

		if (!flash_data->leds[i])
			continue;
		err = qcom_flash_disable(flash_data->leds[i]);
		if (!rc)
			rc = err;
	}

	return rc;
}

static int qcom_flash_torch_brightness_set(struct led_classdev *led_cdev,
					   enum led_brightness brightness)
{
	struct qcom_flash_torch_cdev *torch = container_of(led_cdev,
							   struct qcom_flash_torch_cdev,
							   cdev);
	struct qcom_flash_data *flash_data = torch->flash_data;
	struct qcom_flash_led *led;
	u32 current_ua;

	guard(mutex)(&flash_data->lock);
	flash_data->torch_brightness[torch->index] = brightness;
	if (torch->index >= flash_data->leds_count)
		return 0;

	led = flash_data->leds[torch->index];
	if (!led)
		return 0;

	if (!brightness) {
		if (!flash_data->pair && led->enabled)
			return qcom_flash_disable(led);
		return 0;
	}

	if (!flash_data->torch_switch_enabled)
		return 0;
	if (flash_data->pair)
		return -EBUSY;

	current_ua = qcom_flash_torch_brightness_to_ua(led, brightness);
	return qcom_flash_set_output_locked(led, TORCH_MODE, SW_STROBE, current_ua, 0);
}

static int qcom_flash_switch_brightness_set(struct led_classdev *led_cdev,
					    enum led_brightness brightness)
{
	struct qcom_flash_switch_cdev *sw = container_of(led_cdev,
							 struct qcom_flash_switch_cdev,
							 cdev);
	struct qcom_flash_data *flash_data = sw->flash_data;
	u32 currents[QCOM_FLASH_COMPANION_TORCHES] = { 0 };
	bool any_cached = false;
	unsigned int i, count;
	int rc;

	guard(mutex)(&flash_data->lock);
	count = min_t(unsigned int, flash_data->leds_count,
		      QCOM_FLASH_COMPANION_TORCHES);

	if (!brightness) {
		flash_data->torch_switch_enabled = false;
		if (flash_data->pair)
			return 0;
		return qcom_flash_disable_all_locked(flash_data);
	}

	if (flash_data->pair)
		return -EBUSY;

	for (i = 0; i < count; i++) {
		if (!flash_data->leds[i])
			continue;
		currents[i] = qcom_flash_torch_brightness_to_ua(flash_data->leds[i],
								flash_data->torch_brightness[i]);
		if (currents[i])
			any_cached = true;
	}

	if (!any_cached) {
		for (i = 0; i < count; i++) {
			if (!flash_data->leds[i])
				continue;
			currents[i] = min_t(u32, TORCH_CURRENT_DEFAULT_UA,
					    flash_data->leds[i]->max_torch_current_ma * UA_PER_MA);
		}
	}

	rc = qcom_flash_disable_all_locked(flash_data);
	if (rc) {
		flash_data->torch_switch_enabled = false;
		return rc;
	}

	for (i = 0; i < count; i++) {
		if (!flash_data->leds[i] || !currents[i])
			continue;
		rc = qcom_flash_set_output_locked(flash_data->leds[i], TORCH_MODE,
						  SW_STROBE, currents[i], 0);
		if (rc) {
			qcom_flash_disable_all_locked(flash_data);
			flash_data->torch_switch_enabled = false;
			return rc;
		}
	}

	flash_data->torch_switch_enabled = true;
	return 0;
}

static const char *const qcom_flash_torch_names[QCOM_FLASH_COMPANION_TORCHES] = {
	"led:torch_0",
	"led:torch_1",
	"led:torch_2",
};

static const char *const qcom_flash_switch_names[QCOM_FLASH_COMPANION_SWITCHES] = {
	"led:switch_0",
	"led:switch_1",
	"led:switch_2",
	"led:switch_3",
};

static int qcom_flash_register_companion_leds(struct device *dev,
					      struct qcom_flash_data *flash_data)
{
	struct qcom_flash_torch_cdev *torches;
	struct qcom_flash_switch_cdev *switches;
	unsigned int i;
	int rc;

	torches = devm_kcalloc(dev, QCOM_FLASH_COMPANION_TORCHES,
			       sizeof(*torches), GFP_KERNEL);
	if (!torches)
		return -ENOMEM;

	switches = devm_kcalloc(dev, QCOM_FLASH_COMPANION_SWITCHES,
				sizeof(*switches), GFP_KERNEL);
	if (!switches)
		return -ENOMEM;

	for (i = 0; i < QCOM_FLASH_COMPANION_TORCHES; i++) {
		torches[i].flash_data = flash_data;
		torches[i].index = i;
		torches[i].cdev.name = qcom_flash_torch_names[i];
		torches[i].cdev.max_brightness = QCOM_FLASH_TORCH_MAX_BRIGHTNESS;
		torches[i].cdev.brightness_set_blocking = qcom_flash_torch_brightness_set;

		rc = devm_led_classdev_register(dev, &torches[i].cdev);
		if (rc)
			return rc;
	}

	for (i = 0; i < QCOM_FLASH_COMPANION_SWITCHES; i++) {
		switches[i].flash_data = flash_data;
		switches[i].cdev.name = qcom_flash_switch_names[i];
		switches[i].cdev.max_brightness = LED_ON;
		switches[i].cdev.brightness_set_blocking = qcom_flash_switch_brightness_set;

		rc = devm_led_classdev_register(dev, &switches[i].cdev);
		if (rc)
			return rc;
	}

	return 0;
}

static int qcom_flash_led_probe(struct platform_device *pdev)
{
	struct qcom_flash_data *flash_data;
	struct qcom_flash_led *led;
	struct device *dev = &pdev->dev;
	struct regmap *regmap;
	struct reg_field regs[REG_MAX_COUNT];
	const struct reg_field *reg_template;
	int count, i, rc;
	u32 val, reg_base;

	flash_data = devm_kzalloc(dev, sizeof(*flash_data), GFP_KERNEL);
	if (!flash_data)
		return -ENOMEM;

	regmap = dev_get_regmap(dev->parent, NULL);
	if (!regmap) {
		dev_err(dev, "Failed to get parent regmap\n");
		return -EINVAL;
	}
	flash_data->regmap = regmap;

	rc = fwnode_property_read_u32(dev->fwnode, "reg", &reg_base);
	if (rc < 0) {
		dev_err(dev, "Failed to get register base address, rc=%d\n", rc);
		return rc;
	}

	rc = regmap_read(regmap, reg_base + FLASH_TYPE_REG, &val);
	if (rc < 0) {
		dev_err(dev, "Read flash LED module type failed, rc=%d\n", rc);
		return rc;
	}

	if (val != FLASH_TYPE_VAL) {
		dev_err(dev, "type %#x is not a flash LED module\n", val);
		return -ENODEV;
	}

	rc = regmap_read(regmap, reg_base + FLASH_SUBTYPE_REG, &val);
	if (rc < 0) {
		dev_err(dev, "Read flash LED module subtype failed, rc=%d\n", rc);
		return rc;
	}

	if (device_property_present(dev, "power-supplies")) {
		if (!IS_REACHABLE(CONFIG_CHARGER_QCOM_SMB2) ||
		    val != FLASH_SUBTYPE_3CH_PM8150_VAL ||
		    !device_is_compatible(dev, "qcom,pm8150l-flash-led"))
			return -EOPNOTSUPP;

		rc = qcom_flash_find_battery(dev, flash_data);
		if (rc)
			return dev_err_probe(dev, rc, "Cannot acquire flash battery supply\n");
	}

	if (val == FLASH_SUBTYPE_3CH_PM8150_VAL) {
		flash_data->hw_type = QCOM_MVFLASH_3CH;
		flash_data->max_channels = 3;
		reg_template = mvflash_3ch_regs;
	} else if (val == FLASH_SUBTYPE_3CH_PMI8998_VAL) {
		flash_data->hw_type = QCOM_MVFLASH_3CH;
		flash_data->max_channels = 3;
		reg_template = mvflash_3ch_pmi8998_regs;
	} else if (val == FLASH_SUBTYPE_4CH_VAL) {
		flash_data->hw_type = QCOM_MVFLASH_4CH;
		flash_data->max_channels = 4;
		reg_template = mvflash_4ch_regs;

		rc = regmap_read(regmap, reg_base + FLASH_REVISION_REG, &val);
		if (rc < 0) {
			dev_err(dev, "Failed to read flash LED module revision, rc=%d\n", rc);
			return rc;
		}

		flash_data->revision = val;
	} else {
		dev_err(dev, "flash LED subtype %#x is not yet supported\n", val);
		return -ENODEV;
	}

	memcpy(regs, reg_template, sizeof(regs));
	for (i = 0; i < REG_MAX_COUNT; i++)
		regs[i].reg += reg_base;

	rc = devm_regmap_field_bulk_alloc(dev, regmap, flash_data->r_fields, regs, REG_MAX_COUNT);
	if (rc < 0) {
		dev_err(dev, "Failed to allocate regmap field, rc=%d\n", rc);
		return rc;
	}

	if (flash_data->battery) {
		rc = regmap_field_write(flash_data->r_fields[REG_CHAN_EN], 0);
		if (rc)
			return rc;
		rc = regmap_field_write(flash_data->r_fields[REG_MODULE_EN], 0);
		if (rc)
			return rc;
		rc = pm8150l_flash_init(regmap, reg_base);
		if (rc)
			return dev_err_probe(dev, rc, "Cannot set PM8150L flash protections\n");
	}

	if (flash_data->hw_type == QCOM_MVFLASH_3CH) {
		flash_data->therm_thrsh_reg = regs[REG_THERM_THRSH1].reg;
		rc = regmap_bulk_read(regmap, flash_data->therm_thrsh_reg,
				      flash_data->therm_thrsh, sizeof(flash_data->therm_thrsh));
		if (rc < 0)
			return dev_err_probe(dev, rc, "Failed to read thermal thresholds\n");
	} else {
		for (i = 0; i < 2; i++) {
			rc = regmap_field_read(flash_data->r_fields[REG_THERM_THRSH1 + i], &val);
			if (rc < 0)
				return dev_err_probe(dev, rc, "Failed to read thermal threshold\n");
			flash_data->therm_thrsh[i] = val;
		}
	}

	platform_set_drvdata(pdev, flash_data);
	rc = devm_mutex_init(dev, &flash_data->lock);
	if (rc)
		return rc;

	count = device_get_child_node_count(dev);
	if (count == 0 || count > flash_data->max_channels) {
		dev_err(dev, "No child or child count exceeds %d\n", flash_data->max_channels);
		return -EINVAL;
	}

	flash_data->v4l2_flash = devm_kcalloc(dev, count,
			sizeof(*flash_data->v4l2_flash), GFP_KERNEL);
	if (!flash_data->v4l2_flash)
		return -ENOMEM;

	device_for_each_child_node_scoped(dev, child) {
		led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
		if (!led) {
			rc = -ENOMEM;
			goto release;
		}

		led->flash_data = flash_data;
		rc = qcom_flash_register_led_device(dev, child, led);
		if (rc < 0)
			goto release;

		flash_data->leds[flash_data->leds_count] = led;
		flash_data->leds_count++;
	}

	rc = regmap_field_write(flash_data->r_fields[REG_TORCH_CLAMP], flash_data->torch_clamp);
	if (rc)
		goto release;

	if (flash_data->battery) {
		rc = qcom_flash_register_companion_leds(dev, flash_data);
		if (rc)
			goto release;
	}

	return 0;

release:
	i = flash_data->leds_count;
	while (i)
		v4l2_flash_release(flash_data->v4l2_flash[--i]);
	return rc;
}

static void qcom_flash_led_remove(struct platform_device *pdev)
{
	struct qcom_flash_data *flash_data = platform_get_drvdata(pdev);
	unsigned int i = flash_data->leds_count;

	while (i)
		v4l2_flash_release(flash_data->v4l2_flash[--i]);
}

static const struct of_device_id qcom_flash_led_match_table[] = {
	{ .compatible = "qcom,spmi-flash-led" },
	{ .compatible = "" }
};

MODULE_DEVICE_TABLE(of, qcom_flash_led_match_table);
static struct platform_driver qcom_flash_led_driver = {
	.driver = {
		.name = "leds-qcom-flash",
		.of_match_table = qcom_flash_led_match_table,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = qcom_flash_led_probe,
	.remove = qcom_flash_led_remove,
};

module_platform_driver(qcom_flash_led_driver);

MODULE_DESCRIPTION("QCOM Flash LED driver");
MODULE_LICENSE("GPL");
