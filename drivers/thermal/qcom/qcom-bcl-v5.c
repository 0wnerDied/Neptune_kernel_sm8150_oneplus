// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2018-2019, The Linux Foundation. All rights reserved. */

#include <linux/bitops.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#define BCL_IRQ_STATUS		0x08
#define BCL_MONITOR_CTL		0x46
#define BCL_MONITOR_EN		BIT(7)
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
	if (adc->last == THERMAL_TEMP_INVALID)
		return -EAGAIN;

	*temp = adc->last;
	return 0;
}

static const struct thermal_zone_device_ops qcom_bcl_adc_ops = {
	.get_temp = qcom_bcl_get_sample,
};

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

	/* Optional ADC channels must not unwind live mitigation IRQs. */
	for (int i = 0; i < BCL_FIRST_LEVEL; i++) {
		struct qcom_bcl_adc *adc = &bcl->adc[i];
		struct thermal_zone_device *tz;

		adc->bcl = bcl;
		adc->reg = i < BCL_FIRST_VBAT ? BCL_IBAT_READ : BCL_VBAT_READ;
		adc->last = THERMAL_TEMP_INVALID;
		tz = devm_thermal_of_zone_register(dev, i, adc, &qcom_bcl_adc_ops);
		if (IS_ERR(tz) && PTR_ERR(tz) != -ENODEV)
			dev_warn(dev, "cannot register BCL ADC %d: %pe\n", i, tz);
	}

	platform_set_drvdata(pdev, bcl);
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
