// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2018-2019, The Linux Foundation. All rights reserved. */

#include <linux/bitops.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#define BCL_IRQ_STATUS		0x08
#define BCL_MONITOR_CTL		0x46
#define BCL_MONITOR_EN		BIT(7)
#define BCL_VBAT_ADC_LOW	0x48
#define BCL_IBAT_HIGH		0x4b
#define BCL_VBAT_READ		0x76
#define BCL_IBAT_READ		0x86
#define BCL_VBAT_STEP_UV	49827
#define BCL_IBAT_STEP_UA	78127
#define BCL_VBAT_NO_READING	0x7f
#define BCL_FIRST_VBAT		2
#define BCL_FIRST_LEVEL		5
#define BCL_NUM_LEVELS		3

struct qcom_bcl;

struct qcom_bcl_adc {
	struct qcom_bcl *bcl;
	unsigned int reg;
	int last;
};

struct qcom_bcl_level {
	struct qcom_bcl *bcl;
	struct thermal_zone_device *tz;
	unsigned int mask;
	int irq;
};

struct qcom_bcl {
	struct regmap *regmap;
	unsigned int base;
	u8 boot_ibat[BCL_FIRST_VBAT];
	bool boot_ibat_valid;
	struct qcom_bcl_adc adc[BCL_FIRST_LEVEL];
	struct qcom_bcl_level levels[BCL_NUM_LEVELS];
};

static int qcom_bcl_get_sample(struct thermal_zone_device *tz, int *temp)
{
	struct qcom_bcl_adc *adc = thermal_zone_device_priv(tz);
	struct qcom_bcl *bcl = adc->bcl;
	unsigned int val;
	int ret;

	ret = regmap_read(bcl->regmap, bcl->base + adc->reg, &val);
	if (ret)
		return ret;

	/* Consecutive reads can return a sentinel until the ADC updates. */
	if (adc->reg == BCL_IBAT_READ) {
		if (val)
			adc->last = sign_extend32(val, 7) * BCL_IBAT_STEP_UA / 1000;
	} else if (val != BCL_VBAT_NO_READING) {
		adc->last = val * BCL_VBAT_STEP_UV / 1000;
	}

	*temp = adc->last;
	return 0;
}

static const struct thermal_zone_device_ops qcom_bcl_adc_ops = {
	.get_temp = qcom_bcl_get_sample,
};

static int qcom_bcl_ibat_trip(struct thermal_trip *trip, void *data)
{
	u8 *limit = data;
	unsigned int code;

	if (*limit || trip->type != THERMAL_TRIP_PASSIVE || trip->temperature <= 0)
		return -EINVAL;

	/* The threshold has twice the resolution of the signed sample. */
	code = div_u64((u64)trip->temperature * 2000, BCL_IBAT_STEP_UA);
	if (!code || code > U8_MAX)
		return -ERANGE;

	*limit = code;
	return 0;
}

static int qcom_bcl_set_ibat_limits(struct device *dev, struct qcom_bcl *bcl,
				    const u8 *limits)
{
	u8 old[BCL_FIRST_VBAT], actual[BCL_FIRST_VBAT];
	unsigned int addr = bcl->base + BCL_IBAT_HIGH;
	int ret;

	if (!limits[0] || limits[0] >= limits[1])
		return -EINVAL;

	ret = regmap_bulk_read(bcl->regmap, addr, old, sizeof(old));
	if (ret)
		return ret;

	memcpy(bcl->boot_ibat, old, sizeof(old));
	bcl->boot_ibat_valid = true;
	dev_info(dev, "IBAT high/too high: firmware %02x/%02x, trips %02x/%02x\n",
		 old[0], old[1], limits[0], limits[1]);

	/* Only the sampled current is signed. Thresholds use the full byte. */
	if (!old[0] || old[0] > old[1])
		return -ERANGE;

	for (int i = 0; i < ARRAY_SIZE(old); i++) {
		if (old[i] <= limits[i])
			continue;
		ret = regmap_write(bcl->regmap, addr + i, limits[i]);
		if (ret)
			return ret;
	}

	ret = regmap_bulk_read(bcl->regmap, addr, actual, sizeof(actual));
	if (ret)
		return ret;
	for (int i = 0; i < ARRAY_SIZE(old); i++)
		if (actual[i] != min(old[i], limits[i]))
			return -EIO;

	return 0;
}

static ssize_t ibat_limits_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct qcom_bcl *bcl = dev_get_drvdata(dev);
	u8 limits[BCL_FIRST_VBAT];
	int ret;

	ret = regmap_bulk_read(bcl->regmap, bcl->base + BCL_IBAT_HIGH,
			       limits, sizeof(limits));
	if (ret)
		return ret;

	return sysfs_emit(buf, "%02x %02x %02x %02x\n", bcl->boot_ibat[0],
			  bcl->boot_ibat[1], limits[0], limits[1]);
}
static DEVICE_ATTR_RO(ibat_limits);

static struct attribute *qcom_bcl_attrs[] = {
	&dev_attr_ibat_limits.attr,
	NULL
};

static const struct attribute_group qcom_bcl_group = {
	.attrs = qcom_bcl_attrs,
};

struct qcom_bcl_voltage_trip {
	struct thermal_zone_device *tz;
	int mv;
};

static int qcom_bcl_update_voltage_trip(struct thermal_trip *trip, void *data)
{
	struct qcom_bcl_voltage_trip *voltage = data;

	if (!(trip->flags & THERMAL_TRIP_FLAG_LOW))
		return -EINVAL;

	thermal_zone_set_trip_temp(voltage->tz, trip, voltage->mv);
	return 0;
}

static int qcom_bcl_read_voltage_trip(struct qcom_bcl *bcl,
				      struct thermal_zone_device *tz, unsigned int index)
{
	struct qcom_bcl_voltage_trip voltage = { .tz = tz };
	unsigned int val;
	int ret;

	ret = regmap_read(bcl->regmap, bcl->base + BCL_VBAT_ADC_LOW + index, &val);
	if (ret)
		return ret;

	/* Level 0 uses a half ADC step. The other two are comparators. */
	if (!index)
		voltage.mv = val * BCL_VBAT_STEP_UV / 2000;
	else
		voltage.mv = min(2250U + val * 25, 3600U);

	if (voltage.mv < 2000 || voltage.mv > 3600)
		return -ERANGE;

	ret = thermal_zone_for_each_trip(tz, qcom_bcl_update_voltage_trip, &voltage);
	if (!ret)
		thermal_zone_device_update(tz, THERMAL_EVENT_UNSPECIFIED);

	return ret;
}

static int qcom_bcl_get_level(struct thermal_zone_device *tz, int *temp)
{
	struct qcom_bcl_level *level = thermal_zone_device_priv(tz);
	struct qcom_bcl *bcl = level->bcl;
	unsigned int val;
	int ret;

	ret = regmap_read(bcl->regmap, bcl->base + BCL_IRQ_STATUS, &val);
	if (ret)
		return ret;
	*temp = val & level->mask;
	return 0;
}

static const struct thermal_zone_device_ops qcom_bcl_thermal_ops = {
	.get_temp = qcom_bcl_get_level,
};

static irqreturn_t qcom_bcl_handle_irq(int irq, void *data)
{
	struct qcom_bcl_level *level = data;

	thermal_zone_device_update(level->tz, THERMAL_EVENT_UNSPECIFIED);
	return IRQ_HANDLED;
}

static int qcom_bcl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	u8 limits[BCL_FIRST_VBAT] = {};
	bool program_ibat;
	struct qcom_bcl *bcl;
	int ret;

	bcl = devm_kzalloc(dev, sizeof(*bcl), GFP_KERNEL);
	if (!bcl)
		return -ENOMEM;

	bcl->regmap = dev_get_regmap(dev->parent, NULL);
	if (!bcl->regmap)
		return -ENODEV;

	ret = device_property_read_u32(dev, "reg", &bcl->base);
	if (ret)
		return ret;

	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = devm_device_init_wakeup(dev);
		if (ret)
			return ret;
	}

	for (int i = 0; i < BCL_NUM_LEVELS; i++) {
		struct qcom_bcl_level *level = &bcl->levels[i];

		level->bcl = bcl;
		level->mask = BIT(i);
		level->tz = devm_thermal_of_zone_register(dev, BCL_FIRST_LEVEL + i,
							  level, &qcom_bcl_thermal_ops);
		if (IS_ERR(level->tz)) {
			if (PTR_ERR(level->tz) == -ENODEV)
				continue;
			return PTR_ERR(level->tz);
		}

		level->irq = platform_get_irq(pdev, i);
		if (level->irq < 0)
			return level->irq;
		ret = devm_request_threaded_irq(dev, level->irq, NULL,
						qcom_bcl_handle_irq, IRQF_ONESHOT,
						dev_name(dev), level);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request BCL IRQ %d\n", i);
	}

	ret = regmap_set_bits(bcl->regmap, bcl->base + BCL_MONITOR_CTL, BCL_MONITOR_EN);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable BCL monitoring\n");

	for (int i = 0; i < BCL_NUM_LEVELS; i++)
		if (bcl->levels[i].irq)
			thermal_zone_device_update(bcl->levels[i].tz, THERMAL_EVENT_UNSPECIFIED);

	program_ibat = of_device_is_compatible(dev->parent->of_node, "qcom,pm8150b") &&
		       !device_property_read_bool(dev, "qcom,ibat-use-qg-adc-5a");

	/* Optional ADC channels must not unwind live mitigation IRQs. */
	for (int i = 0; i < BCL_FIRST_LEVEL; i++) {
		struct qcom_bcl_adc *adc = &bcl->adc[i];
		struct thermal_zone_device *tz;

		adc->bcl = bcl;
		adc->reg = i < BCL_FIRST_VBAT ? BCL_IBAT_READ : BCL_VBAT_READ;
		tz = devm_thermal_of_zone_register(dev, i, adc, &qcom_bcl_adc_ops);
		if (IS_ERR(tz)) {
			if (PTR_ERR(tz) != -ENODEV)
				dev_warn(dev, "cannot register BCL ADC %d: %pe\n", i, tz);
			continue;
		}

		if (i >= BCL_FIRST_VBAT) {
			ret = qcom_bcl_read_voltage_trip(bcl, tz, i - BCL_FIRST_VBAT);
			if (ret)
				dev_warn(dev, "using DT voltage trip for ADC %d: %d\n", i, ret);
		} else if (program_ibat) {
			ret = thermal_zone_for_each_trip(tz, qcom_bcl_ibat_trip, &limits[i]);
			if (ret)
				limits[i] = 0;
		}
	}

	if (program_ibat && (limits[0] || limits[1])) {
		ret = qcom_bcl_set_ibat_limits(dev, bcl, limits);
		if (ret)
			dev_warn(dev, "cannot verify IBAT limits: %d\n", ret);
	}

	platform_set_drvdata(pdev, bcl);
	if (bcl->boot_ibat_valid) {
		ret = devm_device_add_group(dev, &qcom_bcl_group);
		if (ret)
			dev_warn(dev, "cannot expose IBAT limits: %d\n", ret);
	}

	return 0;
}

static int qcom_bcl_suspend(struct device *dev)
{
	struct qcom_bcl *bcl = dev_get_drvdata(dev);
	int ret;

	if (!device_may_wakeup(dev))
		return 0;

	for (int i = 0; i < BCL_NUM_LEVELS; i++) {
		if (!bcl->levels[i].irq)
			continue;
		ret = enable_irq_wake(bcl->levels[i].irq);
		if (ret) {
			while (i--)
				if (bcl->levels[i].irq)
					disable_irq_wake(bcl->levels[i].irq);
			return ret;
		}
	}
	return 0;
}

static int qcom_bcl_resume(struct device *dev)
{
	struct qcom_bcl *bcl = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		for (int i = 0; i < BCL_NUM_LEVELS; i++)
			if (bcl->levels[i].irq)
				disable_irq_wake(bcl->levels[i].irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(qcom_bcl_pm, qcom_bcl_suspend, qcom_bcl_resume);

static const struct of_device_id qcom_bcl_match[] = {
	{ .compatible = "qcom,bcl-v5" },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, qcom_bcl_match);

static struct platform_driver qcom_bcl_driver = {
	.probe = qcom_bcl_probe,
	.driver = {
		.name = "qcom-bcl-v5",
		.of_match_table = qcom_bcl_match,
		.pm = pm_sleep_ptr(&qcom_bcl_pm),
	},
};
module_platform_driver(qcom_bcl_driver);

MODULE_DESCRIPTION("Qualcomm PMIC5 battery current limit monitor");
MODULE_LICENSE("GPL");
