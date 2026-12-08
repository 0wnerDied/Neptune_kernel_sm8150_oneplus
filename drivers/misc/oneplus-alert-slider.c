// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/workqueue.h>

#define SLIDER_DEBOUNCE_MS	15
#define SLIDER_INITIAL_DELAY	(5 * HZ)

enum oneplus_slider_contact {
	SLIDER_SILENT,
	SLIDER_VIBRATE,
	SLIDER_RING,
	SLIDER_NUM_CONTACTS,
};

struct oneplus_slider {
	struct device *dev;
	struct gpio_descs *contacts;
	struct delayed_work work;
	int irqs[SLIDER_NUM_CONTACTS];
	unsigned long reported;
	bool initial_pending;
	bool wake_armed;
};

static void oneplus_slider_debounce(struct oneplus_slider *slider)
{
	/* An early edge must not advance the initial Android report. */
	if (!READ_ONCE(slider->initial_pending))
		mod_delayed_work(system_freezable_wq, &slider->work,
				 msecs_to_jiffies(SLIDER_DEBOUNCE_MS));
}

static void oneplus_slider_sample(struct work_struct *work)
{
	struct oneplus_slider *slider =
		container_of(to_delayed_work(work), struct oneplus_slider, work);
	struct gpio_descs *contacts = slider->contacts;
	char name[] = "NAME=soc:tri_state_key";
	char state[sizeof("STATE=USB=0\nUSB-HOST=0\n(null)=0")];
	char *envp[3] = { name, state, NULL };
	unsigned long active = 0;
	int ret;

	WRITE_ONCE(slider->initial_pending, false);
	ret = gpiod_get_array_value_cansleep(contacts->ndescs, contacts->desc,
					     contacts->info, &active);
	if (ret) {
		dev_err_ratelimited(slider->dev, "failed to read contacts: %d\n", ret);
		return;
	}

	if (!is_power_of_2(active) || active == slider->reported)
		return;

	/* The Android daemon expects the original extcon field names. */
	snprintf(state, sizeof(state), "STATE=USB=%d\nUSB-HOST=%d\n(null)=%d",
		 !(active & BIT(SLIDER_RING)), !(active & BIT(SLIDER_VIBRATE)),
		 !(active & BIT(SLIDER_SILENT)));
	ret = kobject_uevent_env(&slider->dev->kobj, KOBJ_CHANGE, envp);
	if (ret) {
		dev_err_ratelimited(slider->dev, "failed to report position: %d\n", ret);
		return;
	}

	slider->reported = active;
}

static irqreturn_t oneplus_slider_irq(int irq, void *data)
{
	struct oneplus_slider *slider = data;

	pm_wakeup_event(slider->dev, 2 * SLIDER_DEBOUNCE_MS);
	oneplus_slider_debounce(slider);
	return IRQ_HANDLED;
}

static int oneplus_slider_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct oneplus_slider *slider;
	int i, ret;

	slider = devm_kzalloc(dev, sizeof(*slider), GFP_KERNEL);
	if (!slider)
		return -ENOMEM;

	slider->dev = dev;
	slider->contacts = devm_gpiod_get_array(dev, "slider", GPIOD_IN);
	if (IS_ERR(slider->contacts))
		return dev_err_probe(dev, PTR_ERR(slider->contacts),
				     "failed to get slider contacts\n");
	if (slider->contacts->ndescs != SLIDER_NUM_CONTACTS)
		return dev_err_probe(dev, -EINVAL, "expected three slider contacts\n");

	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = devm_device_init_wakeup(dev);
		if (ret)
			return ret;
	}

	ret = devm_delayed_work_autocancel(dev, &slider->work, oneplus_slider_sample);
	if (ret)
		return ret;

	slider->initial_pending = true;
	for (i = 0; i < SLIDER_NUM_CONTACTS; i++) {
		ret = gpiod_to_irq(slider->contacts->desc[i]);
		if (ret < 0)
			return dev_err_probe(dev, ret, "failed to map slider interrupt\n");
		slider->irqs[i] = ret;

		ret = devm_request_irq(dev, slider->irqs[i], oneplus_slider_irq,
				       IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
				       dev_name(dev), slider);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request slider interrupt\n");
	}

	platform_set_drvdata(pdev, slider);
	/* Give the Android daemon time to subscribe before the first report. */
	queue_delayed_work(system_freezable_wq, &slider->work,
			   SLIDER_INITIAL_DELAY);
	return 0;
}

static int oneplus_slider_suspend(struct device *dev)
{
	struct oneplus_slider *slider = dev_get_drvdata(dev);
	int i, ret;

	if (!device_may_wakeup(dev))
		return 0;

	for (i = 0; i < SLIDER_NUM_CONTACTS; i++) {
		ret = enable_irq_wake(slider->irqs[i]);
		if (ret) {
			while (i)
				disable_irq_wake(slider->irqs[--i]);
			return ret;
		}
	}
	slider->wake_armed = true;

	return 0;
}

static int oneplus_slider_resume(struct device *dev)
{
	struct oneplus_slider *slider = dev_get_drvdata(dev);
	int i;

	if (slider->wake_armed) {
		for (i = 0; i < SLIDER_NUM_CONTACTS; i++)
			disable_irq_wake(slider->irqs[i]);
		slider->wake_armed = false;
	}

	oneplus_slider_debounce(slider);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(oneplus_slider_pm, oneplus_slider_suspend,
				oneplus_slider_resume);

static const struct of_device_id oneplus_slider_of_match[] = {
	{ .compatible = "oneplus,guacamole-alert-slider" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, oneplus_slider_of_match);

static struct platform_driver oneplus_slider_driver = {
	.probe = oneplus_slider_probe,
	.driver = {
		.name = "oneplus-alert-slider",
		.of_match_table = oneplus_slider_of_match,
		.pm = pm_sleep_ptr(&oneplus_slider_pm),
	},
};
module_platform_driver(oneplus_slider_driver);

MODULE_DESCRIPTION("OnePlus 7 Pro alert slider driver");
MODULE_LICENSE("GPL");
