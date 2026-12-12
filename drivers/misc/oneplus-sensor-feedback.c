// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 sensor feedback. The sensor service notifies the kernel of
 * records already published in Qualcomm SMEM. Keep only the inventory
 * bitmaps locally. No raw sensor samples are retained.
 */

#include <linux/build_bug.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/kobject.h>
#include <linux/kstrtox.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/qcom/smem.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#define SENSOR_FB_SMEM_ITEM		128
#define SENSOR_FB_MAX_EVENTS		109
#define SENSOR_FB_AVAILABLE_LIST	1000

struct sensor_fb_event {
	__le16 id;
	__le16 reserved;
	__le32 count;
	__le32 data[3];
};

static_assert(sizeof(struct sensor_fb_event) == 20);

struct sensor_fb_data {
	struct mutex lock; /* serialize batch consumption and inventory reads */
	u32 physical;
	u32 virtual;
	u16 pending;
	bool valid;
	struct platform_device *soc_pdev;
	struct kobject *soc_kobj;
	struct kobj_attribute soc_adsp_notify_attr;
	struct kobj_attribute soc_sensor_list_attr;
};

static int sensor_fb_parse(const char *buf, size_t count, u16 *events)
{
	char text[32], *type, *number;
	size_t len;
	u16 node;

	/* oplus_sensor_fb writes a zero-padded eight-byte ASCII pair. */
	if (!count || count >= sizeof(text))
		return -EINVAL;
	len = strnlen(buf, count);
	if (len < count && memchr_inv(buf + len, 0, count - len))
		return -EINVAL;
	memcpy(text, buf, len);
	text[len] = '\0';
	number = strim(text);
	type = strsep(&number, " \t");
	if (!number || kstrtou16(type, 10, &node) ||
	    kstrtou16(skip_spaces(number), 10, events))
		return -EINVAL;
	if (node)
		return -EOPNOTSUPP;
	if (*events > SENSOR_FB_MAX_EVENTS)
		return -ERANGE;

	return 0;
}

static int sensor_fb_consume(struct sensor_fb_data *fb, const void *smem, size_t size,
			     u16 events)
{
	struct sensor_fb_event event;
	int i;

	if (events > size / sizeof(event))
		return -EMSGSIZE;

	/* The service signals a completed batch after the DSP publishes it. */
	dma_rmb();
	for (i = 0; i < events; i++) {
		memcpy(&event, smem + i * sizeof(event), sizeof(event));
		if (le16_to_cpu(event.id) != SENSOR_FB_AVAILABLE_LIST)
			continue;
		fb->physical = le32_to_cpu(event.data[0]);
		fb->virtual = le32_to_cpu(event.data[1]);
		fb->valid = true;
	}
	return 0;
}

static ssize_t sensor_fb_notify(struct sensor_fb_data *fb, const char *buf, size_t count)
{
	const void *smem;
	size_t size;
	u16 events;
	int ret;

	ret = sensor_fb_parse(buf, count, &events);
	if (ret)
		return ret;
	if (!events)
		return count;
	if (!IS_REACHABLE(CONFIG_QCOM_SMEM))
		return -EOPNOTSUPP;

	guard(mutex)(&fb->lock);
	smem = qcom_smem_get(QCOM_SMEM_HOST_ANY, SENSOR_FB_SMEM_ITEM, &size);
	if (IS_ERR(smem))
		return PTR_ERR(smem);

	WRITE_ONCE(fb->pending, events);
	ret = sensor_fb_consume(fb, smem, size, events);
	WRITE_ONCE(fb->pending, 0);
	if (ret)
		return ret;
	return count;
}

static ssize_t sensor_fb_list(struct sensor_fb_data *fb, char *buf)
{
	guard(mutex)(&fb->lock);
	if (!fb->valid)
		return -ENODATA;

	return sysfs_emit(buf, "phy = 0x%x, virt = 0x%x\n", fb->physical, fb->virtual);
}

static ssize_t sensor_list_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sensor_fb_list(dev_get_drvdata(dev), buf);
}
static DEVICE_ATTR_RO(sensor_list);

static ssize_t adsp_notify_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct sensor_fb_data *fb = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(fb->pending));
}

static ssize_t adsp_notify_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	return sensor_fb_notify(dev_get_drvdata(dev), buf, count);
}
static DEVICE_ATTR_RW(adsp_notify);

static ssize_t soc_sensor_list_show(struct kobject *kobj, struct kobj_attribute *attr,
				    char *buf)
{
	struct sensor_fb_data *fb = container_of(attr, struct sensor_fb_data,
						 soc_sensor_list_attr);

	return sensor_fb_list(fb, buf);
}

static ssize_t soc_adsp_notify_show(struct kobject *kobj, struct kobj_attribute *attr,
				    char *buf)
{
	struct sensor_fb_data *fb = container_of(attr, struct sensor_fb_data,
						 soc_adsp_notify_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(fb->pending));
}

static ssize_t soc_adsp_notify_store(struct kobject *kobj, struct kobj_attribute *attr,
				     const char *buf, size_t count)
{
	struct sensor_fb_data *fb = container_of(attr, struct sensor_fb_data,
						 soc_adsp_notify_attr);

	return sensor_fb_notify(fb, buf, count);
}

static void sensor_fb_cleanup_soc_compat(void *data)
{
	struct sensor_fb_data *fb = data;

	if (fb->soc_kobj) {
		sysfs_remove_file(fb->soc_kobj, &fb->soc_adsp_notify_attr.attr);
		sysfs_remove_file(fb->soc_kobj, &fb->soc_sensor_list_attr.attr);
		kobject_put(fb->soc_kobj);
		fb->soc_kobj = NULL;
	}
	if (fb->soc_pdev) {
		put_device(&fb->soc_pdev->dev);
		fb->soc_pdev = NULL;
	}
}

static int sensor_fb_setup_soc_compat(struct device *dev,
				      struct sensor_fb_data *fb)
{
	struct device_node *soc_np;
	struct platform_device *soc_pdev = NULL;
	struct kobject *kobj;
	int ret;

	soc_np = of_find_node_by_path("/soc");
	if (!soc_np)
		soc_np = of_find_node_by_path("/soc@0");
	if (soc_np) {
		soc_pdev = of_find_device_by_node(soc_np);
		of_node_put(soc_np);
	}
	if (!soc_pdev)
		return 0;

	if (dev->parent == &soc_pdev->dev &&
	    !strcmp(dev_name(dev), "soc:sensor_fb")) {
		put_device(&soc_pdev->dev);
		return 0;
	}

	fb->soc_pdev = soc_pdev;
	fb->soc_adsp_notify_attr = (struct kobj_attribute){
		.attr = { .name = "adsp_notify", .mode = 0644 },
		.show = soc_adsp_notify_show,
		.store = soc_adsp_notify_store,
	};
	sysfs_attr_init(&fb->soc_adsp_notify_attr.attr);
	fb->soc_sensor_list_attr = (struct kobj_attribute){
		.attr = { .name = "sensor_list", .mode = 0444 },
		.show = soc_sensor_list_show,
	};
	sysfs_attr_init(&fb->soc_sensor_list_attr.attr);

	kobj = kobject_create_and_add("soc:sensor_fb", &soc_pdev->dev.kobj);
	if (!kobj) {
		sensor_fb_cleanup_soc_compat(fb);
		return -ENOMEM;
	}
	ret = sysfs_create_file(kobj, &fb->soc_adsp_notify_attr.attr);
	if (ret) {
		kobject_put(kobj);
		sensor_fb_cleanup_soc_compat(fb);
		return ret;
	}
	ret = sysfs_create_file(kobj, &fb->soc_sensor_list_attr.attr);
	if (ret) {
		sysfs_remove_file(kobj, &fb->soc_adsp_notify_attr.attr);
		kobject_put(kobj);
		sensor_fb_cleanup_soc_compat(fb);
		return ret;
	}
	fb->soc_kobj = kobj;

	return devm_add_action_or_reset(dev, sensor_fb_cleanup_soc_compat, fb);
}

static struct attribute *sensor_fb_attrs[] = {
	&dev_attr_adsp_notify.attr,
	&dev_attr_sensor_list.attr,
	NULL,
};
ATTRIBUTE_GROUPS(sensor_fb);

static int sensor_fb_probe(struct platform_device *pdev)
{
	struct sensor_fb_data *fb;
	int ret;

	fb = devm_kzalloc(&pdev->dev, sizeof(*fb), GFP_KERNEL);
	if (!fb)
		return -ENOMEM;

	ret = devm_mutex_init(&pdev->dev, &fb->lock);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, fb);
	ret = sensor_fb_setup_soc_compat(&pdev->dev, fb);
	if (ret)
		return ret;

	return 0;
}

static const struct of_device_id sensor_fb_of_match[] = {
	{ .compatible = "oplus,sensor-feedback" },
	{ .compatible = "" },
};

static const struct platform_device_id sensor_fb_id_table[] = {
	{ .name = "soc:sensor_fb" },
	{ .name = "" }
};

static struct platform_driver sensor_fb_driver = {
	.probe = sensor_fb_probe,
	.driver = {
		.name = "oplus-sensor-feedback",
		.of_match_table = sensor_fb_of_match,
		.dev_groups = sensor_fb_groups,
	},
	.id_table = sensor_fb_id_table,
};

static int __init sensor_fb_init(void)
{
	struct device_node *np;
	struct platform_device *pdev;
	int ret;

	ret = platform_driver_register(&sensor_fb_driver);
	if (ret)
		return ret;

	np = of_find_compatible_node(NULL, NULL, "oplus,sensor-feedback");
	if (np) {
		of_node_put(np);
		return 0;
	}

	pdev = platform_device_register_simple("soc:sensor_fb",
					       PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(pdev)) {
		platform_driver_unregister(&sensor_fb_driver);
		return PTR_ERR(pdev);
	}
	return 0;
}
late_initcall(sensor_fb_init);
