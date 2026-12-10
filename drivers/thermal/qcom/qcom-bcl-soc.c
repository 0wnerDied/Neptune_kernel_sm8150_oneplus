// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2018, The Linux Foundation. All rights reserved. */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/thermal.h>

#define BCL_SOC_FULL	100

enum bcl_soc_sensor {
	BCL_SOC_CAPACITY,
	BCL_SOC_DEPLETION,
};

struct bcl_soc {
	struct thermal_zone_device *capacity;
	struct thermal_zone_device *depletion;
	struct power_supply *battery;
	struct power_supply *usb;
	struct notifier_block supply_nb;
	struct device_node *usb_trip;
	u32 unplugged_trip;
};

static int bcl_soc_get_capacity(struct thermal_zone_device *tz, int *capacity)
{
	struct bcl_soc *bcl = thermal_zone_device_priv(tz);
	union power_supply_propval value;
	int ret;

	ret = power_supply_get_property(bcl->battery, POWER_SUPPLY_PROP_CAPACITY,
					&value);
	if (ret)
		return ret;
	if (value.intval < 0 || value.intval > BCL_SOC_FULL)
		return -ERANGE;

	*capacity = value.intval;
	return 0;
}

static int bcl_soc_get_depletion(struct thermal_zone_device *tz, int *depletion)
{
	int ret = bcl_soc_get_capacity(tz, depletion);

	if (!ret)
		*depletion = BCL_SOC_FULL - *depletion;
	return ret;
}

static const struct thermal_zone_device_ops bcl_soc_capacity_ops = {
	.get_temp = bcl_soc_get_capacity,
};

static const struct thermal_zone_device_ops bcl_soc_depletion_ops = {
	.get_temp = bcl_soc_get_depletion,
};

static int bcl_soc_update_usb_trip(struct thermal_trip *trip, void *data)
{
	struct bcl_soc *bcl = data;
	union power_supply_propval present;
	int ret, temp;

	if (trip->priv != bcl->usb_trip)
		return 0;
	if (trip->type != THERMAL_TRIP_PASSIVE)
		return -EINVAL;

	ret = power_supply_get_property(bcl->usb, POWER_SUPPLY_PROP_PRESENT,
					&present);
	if (!ret) {
		temp = present.intval ? BCL_SOC_FULL : bcl->unplugged_trip;
		thermal_zone_set_trip_temp(bcl->depletion, trip, temp);
	}
	return 1;
}

static int bcl_soc_supply_changed(struct notifier_block *nb,
				  unsigned long event, void *supply)
{
	struct bcl_soc *bcl = container_of(nb, struct bcl_soc, supply_nb);

	if (event != PSY_EVENT_PROP_CHANGED)
		return NOTIFY_DONE;
	if (supply == bcl->usb)
		thermal_zone_for_each_trip(bcl->depletion, bcl_soc_update_usb_trip, bcl);
	else if (supply != bcl->battery)
		return NOTIFY_DONE;

	thermal_zone_device_update(bcl->depletion, THERMAL_EVENT_UNSPECIFIED);
	thermal_zone_device_update(bcl->capacity, THERMAL_EVENT_UNSPECIFIED);
	return NOTIFY_OK;
}

static void bcl_soc_unreg_notifier(void *data)
{
	power_supply_unreg_notifier(data);
}

static void bcl_soc_put_supply(void *data)
{
	power_supply_put(data);
}

static void bcl_soc_put_trip(void *data)
{
	of_node_put(data);
}

static int bcl_soc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bcl_soc *bcl;
	int ret;

	bcl = devm_kzalloc(dev, sizeof(*bcl), GFP_KERNEL);
	if (!bcl)
		return -ENOMEM;

	bcl->usb_trip = of_parse_phandle(dev->of_node, "qcom,usb-trip", 0);
	if (!bcl->usb_trip)
		return dev_err_probe(dev, -EINVAL, "missing USB trip\n");
	ret = devm_add_action_or_reset(dev, bcl_soc_put_trip, bcl->usb_trip);
	if (ret)
		return ret;

	ret = of_property_read_u32(bcl->usb_trip, "temperature", &bcl->unplugged_trip);
	if (ret || bcl->unplugged_trip > BCL_SOC_FULL)
		return dev_err_probe(dev, -EINVAL, "invalid USB trip threshold\n");

	bcl->usb = devm_power_supply_get_by_reference(dev, "power-supplies");
	if (IS_ERR(bcl->usb))
		return dev_err_probe(dev, PTR_ERR(bcl->usb), "failed to get USB supply\n");
	if (!bcl->usb)
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for USB supply\n");

	bcl->battery = power_supply_get_by_name("battery");
	if (!bcl->battery)
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for battery supply\n");
	ret = devm_add_action_or_reset(dev, bcl_soc_put_supply, bcl->battery);
	if (ret)
		return ret;

	if (!device_link_add(dev, bcl->usb->dev.parent, DL_FLAG_AUTOREMOVE_CONSUMER) ||
	    !device_link_add(dev, bcl->battery->dev.parent, DL_FLAG_AUTOREMOVE_CONSUMER))
		return dev_err_probe(dev, -EINVAL, "failed to link power supplies\n");

	bcl->capacity = devm_thermal_of_zone_register(dev, BCL_SOC_CAPACITY, bcl,
						     &bcl_soc_capacity_ops);
	if (IS_ERR(bcl->capacity))
		return dev_err_probe(dev, PTR_ERR(bcl->capacity),
				     "failed to register battery capacity\n");

	bcl->depletion = devm_thermal_of_zone_register(dev, BCL_SOC_DEPLETION, bcl,
						      &bcl_soc_depletion_ops);
	if (IS_ERR(bcl->depletion))
		return dev_err_probe(dev, PTR_ERR(bcl->depletion),
				     "failed to register battery depletion\n");

	bcl->supply_nb.notifier_call = bcl_soc_supply_changed;
	ret = power_supply_reg_notifier(&bcl->supply_nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, bcl_soc_unreg_notifier, &bcl->supply_nb);
	if (ret)
		return ret;

	ret = thermal_zone_for_each_trip(bcl->depletion, bcl_soc_update_usb_trip, bcl);
	if (ret <= 0)
		return dev_err_probe(dev, -EINVAL, "USB trip must belong to the depletion zone\n");

	thermal_zone_device_update(bcl->depletion, THERMAL_EVENT_UNSPECIFIED);
	return 0;
}

static const struct of_device_id bcl_soc_of_match[] = {
	{ .compatible = "qcom,msm-bcl-soc" },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, bcl_soc_of_match);

static struct platform_driver bcl_soc_driver = {
	.probe = bcl_soc_probe,
	.driver = {
		.name = "qcom-bcl-soc",
		.of_match_table = bcl_soc_of_match,
	},
};
module_platform_driver(bcl_soc_driver);

MODULE_DESCRIPTION("Qualcomm battery state of charge limits");
MODULE_LICENSE("GPL");
