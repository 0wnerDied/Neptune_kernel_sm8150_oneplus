// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 Pro infrared proximity emitter power control.
 *
 * Copyright (C) 2013-2019 OnePlus Mobile Comm Corp., Ltd.
 */

#include <linux/cleanup.h>
#include <linux/interrupt.h>
#include <linux/kstrtox.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

#define ONEPLUS_IR_SUPPLY_UV	2960000
#define ONEPLUS_IR_LOAD_UA	20000

struct oneplus_ir {
	struct device *dev;
	struct regulator *vdd;
	struct mutex lock; /* Serialize regulator votes. */
	bool enabled;
	unsigned int shut_down_state2;
	u64 last_edge;
};

static int oneplus_ir_set_power(struct oneplus_ir *ir, bool enable)
{
	int ret;

	guard(mutex)(&ir->lock);
	if (ir->enabled == enable)
		return 0;

	if (enable)
		ret = regulator_enable(ir->vdd);
	else
		ret = regulator_disable(ir->vdd);
	if (ret)
		return ret;

	WRITE_ONCE(ir->enabled, enable);
	return 0;
}

static ssize_t infrared_power_enable_show(struct device *dev,
					  struct device_attribute *attr, char *buf)
{
	struct oneplus_ir *ir = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(ir->enabled));
}

static ssize_t infrared_power_enable_store(struct device *dev,
					   struct device_attribute *attr,
					   const char *buf, size_t count)
{
	struct oneplus_ir *ir = dev_get_drvdata(dev);
	unsigned int enable;
	int ret;

	ret = kstrtouint(buf, 10, &enable);
	if (ret)
		return ret;

	ret = oneplus_ir_set_power(ir, enable != 0);
	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR_RW(infrared_power_enable);

static ssize_t infrared_shut_down_state2_show(struct device *dev,
					      struct device_attribute *attr, char *buf)
{
	struct oneplus_ir *ir = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ir->shut_down_state2));
}

static ssize_t infrared_shut_down_state2_store(struct device *dev,
					       struct device_attribute *attr,
					       const char *buf, size_t count)
{
	struct oneplus_ir *ir = dev_get_drvdata(dev);
	unsigned int state;
	int ret;

	ret = kstrtouint(buf, 10, &state);
	if (ret)
		return ret;

	WRITE_ONCE(ir->shut_down_state2, state);
	return count;
}
static DEVICE_ATTR_RW(infrared_shut_down_state2);

static struct attribute *oneplus_ir_attrs[] = {
	&dev_attr_infrared_power_enable.attr,
	&dev_attr_infrared_shut_down_state2.attr,
	NULL
};
ATTRIBUTE_GROUPS(oneplus_ir);

static void oneplus_ir_power_off(void *data)
{
	struct oneplus_ir *ir = data;
	int ret;

	ret = oneplus_ir_set_power(ir, false);
	if (ret)
		dev_warn(ir->dev, "unable to disable infrared supply: %d\n", ret);
}

static irqreturn_t oneplus_ir_irq(int irq, void *data)
{
	struct oneplus_ir *ir = data;
	u64 now = ktime_get_boottime_ns();

	/* A lone pulse signals a fall. Infrared events send a burst. */
	if (ir->last_edge && now - ir->last_edge <= NSEC_PER_MSEC) {
		WRITE_ONCE(ir->shut_down_state2, 1);
		pm_wakeup_event(ir->dev, 100);
	}
	ir->last_edge = now;

	return IRQ_HANDLED;
}

static int oneplus_ir_setup_irq(struct platform_device *pdev,
				struct oneplus_ir *ir)
{
	struct device *dev = &pdev->dev;
	int irq, ret;

	irq = platform_get_irq_optional(pdev, 0);
	if (irq == -ENXIO)
		return 0;
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, oneplus_ir_irq, 0, dev_name(dev), ir);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request proximity IRQ\n");

	if (!device_property_read_bool(dev, "wakeup-source"))
		return 0;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	return devm_pm_set_wake_irq(dev, irq);
}

static int oneplus_ir_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct oneplus_ir *ir;
	int ret;

	ir = devm_kzalloc(dev, sizeof(*ir), GFP_KERNEL);
	if (!ir)
		return -ENOMEM;

	ir->dev = dev;
	ir->shut_down_state2 = 1;
	ret = devm_mutex_init(dev, &ir->lock);
	if (ret)
		return ret;

	ir->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ir->vdd))
		return dev_err_probe(dev, PTR_ERR(ir->vdd), "missing infrared supply\n");

	ret = regulator_set_voltage(ir->vdd, ONEPLUS_IR_SUPPLY_UV, ONEPLUS_IR_SUPPLY_UV);
	if (ret)
		return dev_err_probe(dev, ret, "unable to set infrared supply voltage\n");

	ret = regulator_set_load(ir->vdd, ONEPLUS_IR_LOAD_UA);
	if (ret)
		return dev_err_probe(dev, ret, "unable to set infrared supply load\n");

	ret = devm_add_action_or_reset(dev, oneplus_ir_power_off, ir);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, ir);
	return oneplus_ir_setup_irq(pdev, ir);
}

static void oneplus_ir_shutdown(struct platform_device *pdev)
{
	oneplus_ir_power_off(platform_get_drvdata(pdev));
}

static const struct of_device_id oneplus_ir_of_match[] = {
	{ .compatible = "oneplus,guacamole-ir-proximity" },
	{ .compatible = "" }
};

static struct platform_driver oneplus_ir_driver = {
	.driver = {
		.name = "oneplus-ir-proximity",
		.of_match_table = oneplus_ir_of_match,
		.dev_groups = oneplus_ir_groups,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = oneplus_ir_probe,
	.shutdown = oneplus_ir_shutdown,
};
builtin_platform_driver(oneplus_ir_driver);

MODULE_AUTHOR("Quentin Lin <quentin.lin@oneplus.com>");
MODULE_DESCRIPTION("OnePlus 7 Pro infrared proximity emitter power control");
MODULE_LICENSE("GPL");
