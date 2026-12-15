// SPDX-License-Identifier: GPL-2.0-only
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kstrtox.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/proc_fs.h>
#include <linux/property.h>
#include <linux/pstore_ram.h>
#include <linux/remoteproc.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include "oneplus-project-info.h"

#define RF_CABLE_NUM_GPIOS	2
#define RF_CABLE_DEBOUNCE_MS	500
#define RF_CABLE_WAKE_MS	5000

struct oneplus_rf_cable {
	struct device *dev;
	struct gpio_descs *sense;
	struct rproc *modem;
	struct delayed_work sample_work;
	struct work_struct restart_work;
	/* Serialize the proc controls and GPIO state updates. */
	struct mutex lock;
	int irqs[RF_CABLE_NUM_GPIOS];
	int enabled;
	int factory_mode;
	bool connected;
	bool wake_irqs_armed;
};

static int oneplus_rf_sample(struct oneplus_rf_cable *cable)
{
	struct gpio_descs *sense = cable->sense;
	unsigned long values = 0;
	int ret;

	ret = gpiod_get_array_value_cansleep(sense->ndescs, sense->desc,
					     sense->info, &values);
	if (ret)
		return ret;

	dev_info_once(cable->dev, "RF sense gpio0=%d gpio1=%d\n",
		      !!(values & BIT(0)), !!(values & BIT(1)));

	return !!(values & GENMASK(RF_CABLE_NUM_GPIOS - 1, 0));
}

static void oneplus_rf_restart(struct work_struct *work)
{
	struct oneplus_rf_cable *cable =
		container_of(work, typeof(*cable), restart_work);
	int ret;

	ret = rproc_restart(cable->modem);
	if (ret)
		dev_err(cable->dev, "failed to restart modem: %d\n", ret);
}

static int oneplus_rf_set_connected(struct oneplus_rf_cable *cable,
				    bool connected)
{
	int ret;

	lockdep_assert_held(&cable->lock);
	if (connected == cable->connected)
		return 0;

	ret = oneplus_project_set_rf(ONEPLUS_RF_CABLE_STATE, connected);
	if (ret)
		return ret;

	ramoops_boot_progress("RF cable change %u -> %u\n", cable->connected, connected);
	dev_info_ratelimited(cable->dev, "RF cable change %u -> %u\n",
			     cable->connected, connected);
	cable->connected = connected;
	queue_work(system_freezable_wq, &cable->restart_work);
	return 0;
}

static void oneplus_rf_sample_work(struct work_struct *work)
{
	struct oneplus_rf_cable *cable =
		container_of(to_delayed_work(work), typeof(*cable), sample_work);
	int ret;

	guard(mutex)(&cable->lock);
	if (!cable->enabled)
		return;

	ret = oneplus_rf_sample(cable);
	if (ret >= 0)
		ret = oneplus_rf_set_connected(cable, ret);
	if (ret)
		dev_err_ratelimited(cable->dev,
				    "failed to update RF cable: %d\n", ret);
}

static irqreturn_t oneplus_rf_irq(int irq, void *data)
{
	struct oneplus_rf_cable *cable = data;

	if (READ_ONCE(cable->enabled)) {
		pm_wakeup_event(cable->dev, RF_CABLE_WAKE_MS);
		mod_delayed_work(system_freezable_wq, &cable->sample_work,
				 msecs_to_jiffies(RF_CABLE_DEBOUNCE_MS));
	}

	return IRQ_HANDLED;
}

static ssize_t oneplus_rf_read_int(char __user *buf, size_t count, loff_t *pos,
				   int value)
{
	char text[16];
	size_t len = scnprintf(text, sizeof(text), "%d\n", value);

	return simple_read_from_buffer(buf, count, pos, text, len);
}

static ssize_t oneplus_rf_config_read(struct file *file, char __user *buf,
				      size_t count, loff_t *pos)
{
	struct oneplus_rf_cable *cable = pde_data(file_inode(file));

	return oneplus_rf_read_int(buf, count, pos, READ_ONCE(cable->enabled));
}

static ssize_t oneplus_rf_config_write(struct file *file,
				       const char __user *buf,
				       size_t count, loff_t *pos)
{
	struct oneplus_rf_cable *cable = pde_data(file_inode(file));
	int connected, enabled, ret;

	ret = kstrtoint_from_user(buf, count, 0, &enabled);
	if (ret)
		return ret;

	guard(mutex)(&cable->lock);
	if (cable->enabled == enabled)
		return count;

	connected = enabled ? oneplus_rf_sample(cable) : 1;
	if (connected < 0)
		return connected;

	ret = oneplus_rf_set_connected(cable, connected);
	if (ret)
		return ret;

	WRITE_ONCE(cable->enabled, enabled);
	if (enabled)
		mod_delayed_work(system_freezable_wq, &cable->sample_work,
				 msecs_to_jiffies(RF_CABLE_DEBOUNCE_MS));
	return count;
}

static const struct proc_ops oneplus_rf_config_ops = {
	.proc_read = oneplus_rf_config_read,
	.proc_write = oneplus_rf_config_write,
};

static ssize_t oneplus_rf_factory_read(struct file *file, char __user *buf,
				       size_t count, loff_t *pos)
{
	struct oneplus_rf_cable *cable = pde_data(file_inode(file));
	int mode = READ_ONCE(cable->factory_mode);

	return oneplus_rf_read_int(buf, count, pos, mode);
}

static ssize_t oneplus_rf_factory_write(struct file *file,
					const char __user *buf,
					size_t count, loff_t *pos)
{
	struct oneplus_rf_cable *cable = pde_data(file_inode(file));
	int mode, ret;

	ret = kstrtoint_from_user(buf, count, 0, &mode);
	if (ret)
		return ret;

	guard(mutex)(&cable->lock);
	ret = oneplus_project_set_rf(ONEPLUS_RF_FACTORY_MODE, mode);
	if (ret)
		return ret;

	WRITE_ONCE(cable->factory_mode, mode);
	queue_work(system_freezable_wq, &cable->restart_work);
	return count;
}

static const struct proc_ops oneplus_rf_factory_ops = {
	.proc_read = oneplus_rf_factory_read,
	.proc_write = oneplus_rf_factory_write,
};

static void oneplus_rf_remove_proc(void *data)
{
	proc_remove(data);
}

static int oneplus_rf_create_proc(struct oneplus_rf_cable *cable,
				  const char *name,
				  const struct proc_ops *ops)
{
	struct proc_dir_entry *entry;

	entry = proc_create_data(name, 0644, NULL, ops, cable);
	if (!entry)
		return -ENOMEM;

	return devm_add_action_or_reset(cable->dev, oneplus_rf_remove_proc,
					entry);
}

static void oneplus_rf_put_modem(void *data)
{
	rproc_put(data);
}

static int oneplus_rf_get_modem(struct oneplus_rf_cable *cable)
{
	struct device *dev = cable->dev;
	struct device_node *modem __free(device_node) =
		of_parse_phandle(dev->of_node, "oneplus,modem", 0);
	int ret;

	if (!modem || !of_device_is_available(modem))
		return -ENODEV;

	cable->modem = rproc_get_by_phandle(modem->phandle);
	if (!cable->modem)
		return -EPROBE_DEFER;

	ret = devm_add_action_or_reset(dev, oneplus_rf_put_modem, cable->modem);
	if (ret)
		return ret;

	if (!device_link_add(dev, cable->modem->dev.parent,
			     DL_FLAG_AUTOREMOVE_CONSUMER))
		return -EINVAL;

	return 0;
}

static int oneplus_rf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct oneplus_rf_cable *cable;
	int connected, ret, i;

	if (oneplus_is_ftm_boot())
		return oneplus_project_set_rf(ONEPLUS_RF_CABLE_STATE, true);

	cable = devm_kzalloc(dev, sizeof(*cable), GFP_KERNEL);
	if (!cable)
		return -ENOMEM;

	cable->dev = dev;
	mutex_init(&cable->lock);
	cable->sense = devm_gpiod_get_array(dev, "sense", GPIOD_IN);
	if (IS_ERR(cable->sense))
		return dev_err_probe(dev, PTR_ERR(cable->sense),
				     "failed to get RF sense GPIOs\n");
	if (cable->sense->ndescs != RF_CABLE_NUM_GPIOS)
		return dev_err_probe(dev, -EINVAL,
				     "expected two RF sense GPIOs\n");

	ret = oneplus_rf_get_modem(cable);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to get modem remoteproc\n");

	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = devm_device_init_wakeup(dev);
		if (ret)
			return ret;
	}

	ret = devm_work_autocancel(dev, &cable->restart_work,
				   oneplus_rf_restart);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &cable->sample_work,
					   oneplus_rf_sample_work);
	if (ret)
		return ret;

	for (i = 0; i < RF_CABLE_NUM_GPIOS; i++) {
		ret = gpiod_to_irq(cable->sense->desc[i]);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "failed to map RF sense IRQ\n");
		cable->irqs[i] = ret;

		ret = devm_request_irq(dev, cable->irqs[i], oneplus_rf_irq,
				       IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
				       "oneplus-rf-cable", cable);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request RF sense IRQ\n");
	}

	scoped_guard(mutex, &cable->lock) {
		WRITE_ONCE(cable->enabled, 1);
		connected = oneplus_rf_sample(cable);
		ret = connected;
		if (ret >= 0)
			ret = oneplus_project_set_rf(ONEPLUS_RF_CABLE_STATE,
						     connected);
		if (ret) {
			WRITE_ONCE(cable->enabled, 0);
			return dev_err_probe(dev, ret,
					     "failed to initialize RF state\n");
		}
		cable->connected = connected;
		ramoops_boot_progress("RF cable initial=%u\n", cable->connected);
	}

	ret = oneplus_rf_create_proc(cable, "rf_cable_config",
				     &oneplus_rf_config_ops);
	if (ret)
		return ret;

	ret = oneplus_rf_create_proc(cable, "rf_factory_mode",
				     &oneplus_rf_factory_ops);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, cable);
	return 0;
}

static int oneplus_rf_suspend(struct device *dev)
{
	struct oneplus_rf_cable *cable = dev_get_drvdata(dev);
	int i, ret;

	if (!cable || !device_may_wakeup(dev) || !READ_ONCE(cable->enabled))
		return 0;

	for (i = 0; i < RF_CABLE_NUM_GPIOS; i++) {
		ret = enable_irq_wake(cable->irqs[i]);
		if (ret) {
			while (i)
				disable_irq_wake(cable->irqs[--i]);
			return ret;
		}
	}
	cable->wake_irqs_armed = true;

	return 0;
}

static int oneplus_rf_resume(struct device *dev)
{
	struct oneplus_rf_cable *cable = dev_get_drvdata(dev);
	int i;

	if (!cable)
		return 0;

	if (cable->wake_irqs_armed) {
		for (i = 0; i < RF_CABLE_NUM_GPIOS; i++)
			disable_irq_wake(cable->irqs[i]);
		cable->wake_irqs_armed = false;
	}
	if (READ_ONCE(cable->enabled))
		mod_delayed_work(system_freezable_wq, &cable->sample_work,
				 msecs_to_jiffies(RF_CABLE_DEBOUNCE_MS));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(oneplus_rf_pm, oneplus_rf_suspend,
				oneplus_rf_resume);

static const struct of_device_id oneplus_rf_of_match[] = {
	{ .compatible = "oneplus,guacamole-rf-cable" },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, oneplus_rf_of_match);

static struct platform_driver oneplus_rf_driver = {
	.probe = oneplus_rf_probe,
	.driver = {
		.name = "oneplus-rf-cable",
		.of_match_table = oneplus_rf_of_match,
		.pm = pm_sleep_ptr(&oneplus_rf_pm),
	},
};
module_platform_driver(oneplus_rf_driver);

MODULE_DESCRIPTION("OnePlus 7 Pro RF cable detection");
MODULE_LICENSE("GPL");
