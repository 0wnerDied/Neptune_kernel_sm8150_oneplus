// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kmsg_dump.h>
#include <linux/kobject.h>
#include <linux/ktime.h>
#include <linux/leds-aw8697.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/proc_fs.h>
#include <linux/property.h>
#include <linux/qcom_early_wdt.h>
#include <linux/reboot.h>
#include <linux/sched/debug.h>
#include <linux/seq_file.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#define SLIDER_DEBOUNCE_MS		15
#define SLIDER_BOOT_SYNC_FIRST_S	5
#define SLIDER_BOOT_SYNC_SECOND_S	15
#define SLIDER_RESCUE_WINDOW_NS		(4ULL * NSEC_PER_SEC)
#define SLIDER_RESCUE_BOOT_LIMIT_NS	(300ULL * NSEC_PER_SEC)
#define SLIDER_RESCUE_TOGGLES		3

enum oneplus_slider_contact {
	SLIDER_SILENT,
	SLIDER_VIBRATE,
	SLIDER_RING,
	SLIDER_NUM_CONTACTS,
};

enum oneplus_slider_state {
	SLIDER_STATE_UNKNOWN = 0,
	SLIDER_STATE_SILENT = 1,
	SLIDER_STATE_VIBRATE = 2,
	SLIDER_STATE_RING = 3,
};

struct oneplus_slider {
	struct device *dev;
	struct gpio_descs *contacts;
	struct input_dev *input;
	struct proc_dir_entry *proc_dir;
	struct mutex lock;
	struct delayed_work work;
	struct delayed_work boot_sync_work;
	int irqs[SLIDER_NUM_CONTACTS];
	unsigned long reported;
	unsigned int state;
	unsigned int boot_sync_stage;
	u64 rescue_first_ns;
	unsigned int rescue_count;
	bool wake_armed;
};

static unsigned int oneplus_slider_active_to_state(unsigned long active)
{
	if (active & BIT(SLIDER_SILENT))
		return SLIDER_STATE_SILENT;
	if (active & BIT(SLIDER_VIBRATE))
		return SLIDER_STATE_VIBRATE;
	if (active & BIT(SLIDER_RING))
		return SLIDER_STATE_RING;
	return SLIDER_STATE_UNKNOWN;
}

static unsigned int oneplus_slider_state_to_key(unsigned int state)
{
	switch (state) {
	case SLIDER_STATE_SILENT:
		return KEY_F1;
	case SLIDER_STATE_VIBRATE:
		return KEY_F2;
	case SLIDER_STATE_RING:
		return KEY_F3;
	default:
		return KEY_RESERVED;
	}
}

static void oneplus_slider_debounce(struct oneplus_slider *slider)
{
	mod_delayed_work(system_freezable_wq, &slider->work,
			 msecs_to_jiffies(SLIDER_DEBOUNCE_MS));
}

static void oneplus_slider_check_rescue(struct oneplus_slider *slider)
{
	u64 now = ktime_get_boottime_ns();

	if (now >= SLIDER_RESCUE_BOOT_LIMIT_NS) {
		slider->rescue_count = 0;
		return;
	}

	if (!slider->rescue_count || now - slider->rescue_first_ns > SLIDER_RESCUE_WINDOW_NS) {
		slider->rescue_first_ns = now;
		slider->rescue_count = 1;
		return;
	}

	if (++slider->rescue_count < SLIDER_RESCUE_TOGGLES)
		return;

	slider->rescue_count = 0;
	dev_emerg(slider->dev,
		  "alert slider 3x rescue: dumping blocked tasks and rebooting to fastboot\n");
	show_state_filter(TASK_UNINTERRUPTIBLE);
	qcom_early_wdt_set_fastboot_cookie();
	qcom_pon_set_bootloader_mode();
	reboot_mode = REBOOT_WARM;
	kmsg_dump(KMSG_DUMP_PANIC);
	emergency_restart();
}

static void oneplus_slider_report(struct oneplus_slider *slider, bool force)
{
	struct gpio_descs *contacts = slider->contacts;
	char name[] = "NAME=soc:tri_state_key";
	char state_env[sizeof("STATE=USB=0\nUSB-HOST=0\n(null)=0")];
	char *envp[3] = { name, state_env, NULL };
	unsigned long active = 0;
	unsigned int prev_state, pos, key;
	int ret;

	guard(mutex)(&slider->lock);
	ret = gpiod_get_array_value_cansleep(contacts->ndescs, contacts->desc,
					     contacts->info, &active);
	if (ret) {
		dev_err_ratelimited(slider->dev, "failed to read contacts: %d\n", ret);
		return;
	}

	if (!is_power_of_2(active))
		return;

	prev_state = slider->state;
	pos = oneplus_slider_active_to_state(active);
	if (pos != prev_state && pos != SLIDER_STATE_RING) {
		struct device_node *haptic __free(device_node) =
			of_parse_phandle(slider->dev->of_node, "oneplus,haptics", 0);

		aw8697_stop_vibration(haptic);
	}
	WRITE_ONCE(slider->state, pos);

	if (!force && prev_state != SLIDER_STATE_UNKNOWN && pos != prev_state)
		oneplus_slider_check_rescue(slider);

	if (!force && active == slider->reported)
		return;

	/* The Android daemon expects the original extcon field names. */
	snprintf(state_env, sizeof(state_env), "STATE=USB=%d\nUSB-HOST=%d\n(null)=%d",
		 !(active & BIT(SLIDER_RING)), !(active & BIT(SLIDER_VIBRATE)),
		 !(active & BIT(SLIDER_SILENT)));
	ret = kobject_uevent_env(&slider->dev->kobj, KOBJ_CHANGE, envp);
	if (ret) {
		dev_err_ratelimited(slider->dev, "failed to report position: %d\n", ret);
		return;
	}

	key = oneplus_slider_state_to_key(pos);
	if (slider->input && key != KEY_RESERVED) {
		input_report_key(slider->input, key, 1);
		input_sync(slider->input);
		input_report_key(slider->input, key, 0);
		input_sync(slider->input);
	}

	slider->reported = active;
}

static void oneplus_slider_sample(struct work_struct *work)
{
	struct oneplus_slider *slider =
		container_of(to_delayed_work(work), struct oneplus_slider, work);

	oneplus_slider_report(slider, false);
}

static void oneplus_slider_boot_sync(struct work_struct *work)
{
	struct oneplus_slider *slider =
		container_of(to_delayed_work(work), struct oneplus_slider,
			     boot_sync_work);

	oneplus_slider_report(slider, true);

	if (slider->boot_sync_stage == 0) {
		slider->boot_sync_stage = 1;
		queue_delayed_work(system_freezable_wq, &slider->boot_sync_work,
				   (SLIDER_BOOT_SYNC_SECOND_S - SLIDER_BOOT_SYNC_FIRST_S) * HZ);
	} else {
		slider->boot_sync_stage = 2;
	}
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct oneplus_slider *slider = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(slider->state));
}
static DEVICE_ATTR_RO(state);

static struct attribute *oneplus_slider_attrs[] = {
	&dev_attr_state.attr,
	NULL
};
ATTRIBUTE_GROUPS(oneplus_slider);

static DEFINE_MUTEX(oneplus_slider_proc_lock);
static struct proc_dir_entry *oneplus_slider_proc_dir;
static struct oneplus_slider *oneplus_slider_active;
static char oneplus_slider_calib[128] = "0\n";

static int oneplus_slider_global_proc_show(struct seq_file *m, void *v)
{
	enum oneplus_slider_state state = SLIDER_STATE_RING;

	guard(mutex)(&oneplus_slider_proc_lock);
	if (oneplus_slider_active)
		state = READ_ONCE(oneplus_slider_active->state);
	seq_printf(m, "%u\n", state);
	return 0;
}

static ssize_t oneplus_slider_calib_read(struct file *file, char __user *buf,
					 size_t len, loff_t *pos)
{
	char out[sizeof(oneplus_slider_calib)];

	scoped_guard(mutex, &oneplus_slider_proc_lock)
		strscpy(out, oneplus_slider_calib, sizeof(out));
	return simple_read_from_buffer(buf, len, pos, out, strlen(out));
}

static ssize_t oneplus_slider_calib_write(struct file *file,
					  const char __user *buf,
					  size_t len, loff_t *pos)
{
	char tmp[sizeof(oneplus_slider_calib)] = {};
	size_t n = min(len, sizeof(tmp) - 1);

	if (n && copy_from_user(tmp, buf, n))
		return -EFAULT;

	guard(mutex)(&oneplus_slider_proc_lock);
	strscpy(oneplus_slider_calib, tmp, sizeof(oneplus_slider_calib));
	return len;
}

static const struct proc_ops oneplus_slider_calib_ops = {
	.proc_read = oneplus_slider_calib_read,
	.proc_write = oneplus_slider_calib_write,
	.proc_lseek = default_llseek,
};

static void oneplus_slider_remove_proc(void *data)
{
	struct oneplus_slider *slider = data;

	guard(mutex)(&oneplus_slider_proc_lock);
	if (oneplus_slider_active == slider)
		oneplus_slider_active = NULL;
}

static int oneplus_slider_setup_proc(struct device *dev,
				     struct oneplus_slider *slider)
{
	scoped_guard(mutex, &oneplus_slider_proc_lock)
		oneplus_slider_active = slider;

	return devm_add_action_or_reset(dev, oneplus_slider_remove_proc, slider);
}

static int oneplus_slider_setup_input(struct device *dev,
				      struct oneplus_slider *slider)
{
	struct input_dev *input;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = "oplus,tri-state-key";
	input->id.bustype = BUS_HOST;
	input_set_capability(input, EV_KEY, KEY_F1);
	input_set_capability(input, EV_KEY, KEY_F2);
	input_set_capability(input, EV_KEY, KEY_F3);

	slider->input = input;
	return input_register_device(input);
}

static void oneplus_slider_read_initial(struct oneplus_slider *slider)
{
	struct gpio_descs *contacts = slider->contacts;
	unsigned long active = 0;

	if (!gpiod_get_array_value_cansleep(contacts->ndescs, contacts->desc,
					    contacts->info, &active) &&
	    is_power_of_2(active))
		WRITE_ONCE(slider->state, oneplus_slider_active_to_state(active));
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
	ret = devm_mutex_init(dev, &slider->lock);
	if (ret)
		return ret;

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

	ret = oneplus_slider_setup_input(dev, slider);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register slider input device\n");

	ret = oneplus_slider_setup_proc(dev, slider);
	if (ret)
		return dev_err_probe(dev, ret, "failed to create slider procfs entry\n");

	ret = devm_delayed_work_autocancel(dev, &slider->work, oneplus_slider_sample);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &slider->boot_sync_work,
					   oneplus_slider_boot_sync);
	if (ret)
		return ret;

	oneplus_slider_read_initial(slider);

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
	/* Re-emit the slider position at 5s and 15s for late Android listeners. */
	queue_delayed_work(system_freezable_wq, &slider->boot_sync_work,
			   SLIDER_BOOT_SYNC_FIRST_S * HZ);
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
	struct gpio_descs *contacts = slider->contacts;
	unsigned long active = 0;
	int i, ret;

	if (slider->wake_armed) {
		for (i = 0; i < SLIDER_NUM_CONTACTS; i++)
			disable_irq_wake(slider->irqs[i]);
		slider->wake_armed = false;
	}

	ret = gpiod_get_array_value_cansleep(contacts->ndescs, contacts->desc,
					     contacts->info, &active);
	if (ret || !is_power_of_2(active) ||
	    oneplus_slider_active_to_state(active) != READ_ONCE(slider->state))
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
		.dev_groups = oneplus_slider_groups,
		.pm = pm_sleep_ptr(&oneplus_slider_pm),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
static int __init oneplus_slider_init(void)
{
	if (IS_ENABLED(CONFIG_PROC_FS)) {
		oneplus_slider_proc_dir = proc_mkdir("tristatekey", NULL);
		if (oneplus_slider_proc_dir) {
			proc_create_single("tri_state", 0444,
					   oneplus_slider_proc_dir,
					   oneplus_slider_global_proc_show);
			proc_create("hall_data_calib", 0666,
				    oneplus_slider_proc_dir,
				    &oneplus_slider_calib_ops);
		}
	}

	return platform_driver_register(&oneplus_slider_driver);
}
module_init(oneplus_slider_init);

static void __exit oneplus_slider_exit(void)
{
	platform_driver_unregister(&oneplus_slider_driver);
	proc_remove(oneplus_slider_proc_dir);
	oneplus_slider_proc_dir = NULL;
}
module_exit(oneplus_slider_exit);

MODULE_DESCRIPTION("OnePlus 7 Pro alert slider driver");
MODULE_LICENSE("GPL");
