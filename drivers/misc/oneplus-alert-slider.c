// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/iio/magnetometer/mxm1120.h>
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
#include <linux/of_platform.h>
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

#define SLIDER_HALL_WINDOW		22
#define SLIDER_HALL_VALUES		6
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

enum oneplus_slider_hall {
	HALL_DOWN,
	HALL_UP,
	SLIDER_NUM_HALL,
};

struct oneplus_slider {
	struct device *dev;
	struct gpio_descs *contacts;
	struct iio_channel *hall[SLIDER_NUM_HALL];
	int calib[SLIDER_HALL_VALUES];
	int tolerance;
	int outer_limit;
	int num_irqs;
	bool calibrated;
	bool recalibrating;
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
		  "alert slider 3x rescue: rebooting to fastboot\n");
	if (IS_BUILTIN(CONFIG_ONEPLUS_ALERT_SLIDER))
		show_state_filter(TASK_UNINTERRUPTIBLE);
	qcom_early_wdt_set_fastboot_cookie();
	qcom_pon_set_bootloader_mode();
	reboot_mode = REBOOT_WARM;
	if (IS_BUILTIN(CONFIG_ONEPLUS_ALERT_SLIDER))
		kmsg_dump(KMSG_DUMP_PANIC);
	emergency_restart();
}

static int oneplus_hall_sample(struct oneplus_slider *slider, int *down, int *up)
{
	int ret;

	if (!IS_REACHABLE(CONFIG_MXM1120))
		return -EOPNOTSUPP;

	ret = iio_read_channel_raw(slider->hall[HALL_DOWN], down);
	if (ret < 0)
		return ret;

	ret = iio_read_channel_raw(slider->hall[HALL_UP], up);
	return ret < 0 ? ret : 0;
}

static unsigned long oneplus_hall_position(struct oneplus_slider *slider,
					   int down, int up)
{
	int delta = up - down;
	int i;

	/* Use the vendor power-on rule until Android supplies calibration. */
	if (!slider->calibrated) {
		if (down < 0 || up < 0)
			delta = -delta;
		if (delta > 30)
			return BIT(SLIDER_SILENT);
		if (delta < -30)
			return BIT(SLIDER_RING);
		return BIT(SLIDER_VIBRATE);
	}

	for (i = 0; i < SLIDER_NUM_CONTACTS; i++) {
		int ref_down = slider->calib[i * 2];
		int ref_up = slider->calib[i * 2 + 1];
		int diff = delta - (ref_up - ref_down);
		int limit = slider->tolerance;

		/* Common magnetic offsets are interference, not movement. */
		if (abs(down + up - ref_down - ref_up) > slider->outer_limit)
			continue;
		if (i != SLIDER_VIBRATE && (ref_up - ref_down) * diff > 0)
			limit = slider->outer_limit;
		if (abs(diff) < limit)
			return BIT(i);
	}

	return 0;
}

static int oneplus_hall_read(struct oneplus_slider *slider, unsigned long *active)
{
	int down, up, ret, err;
	int range = SLIDER_HALL_WINDOW;
	int low, high;

	ret = oneplus_hall_sample(slider, &down, &up);
	if (ret)
		return ret;

	*active = oneplus_hall_position(slider, down, up);

	/* Only the near sensor is needed at either end of the travel. */
	low = *active == BIT(SLIDER_SILENT) ? -500 : max(down - range, -512);
	high = *active == BIT(SLIDER_SILENT) ? 500 : min(down + range, 511);
	ret = mxm1120_set_window(slider->hall[HALL_DOWN], low, high);
	low = *active == BIT(SLIDER_RING) ? -500 : max(up - range, -512);
	high = *active == BIT(SLIDER_RING) ? 500 : min(up + range, 511);
	err = mxm1120_set_window(slider->hall[HALL_UP], low, high);

	return ret ?: err;
}

static int oneplus_slider_read(struct oneplus_slider *slider, unsigned long *active)
{
	struct gpio_descs *contacts = slider->contacts;

	if (!contacts)
		return oneplus_hall_read(slider, active);

	return gpiod_get_array_value_cansleep(contacts->ndescs, contacts->desc,
					      contacts->info, active);
}

static int oneplus_hall_parse(const char *buf, size_t len, int *values, size_t count)
{
	char text[64], *cursor = text;
	size_t i;

	if (!len || len >= sizeof(text) || memchr(buf, '\0', len))
		return -EINVAL;
	memcpy(text, buf, len);
	text[len] = '\0';

	for (i = 0; i < count; i++) {
		char *field = strsep(&cursor, ",");

		if (!field || kstrtoint(strim(field), 10, &values[i]))
			return -EINVAL;
		if (values[i] < -512 || values[i] > 511)
			return -ERANGE;
	}

	return cursor ? -EINVAL : 0;
}

static int oneplus_hall_parse_calib(const char *buf, size_t len, int *values)
{
	int top, mid, bottom, ret;

	ret = oneplus_hall_parse(buf, len, values, SLIDER_HALL_VALUES);
	if (ret)
		return ret;

	top = values[1] - values[0];
	mid = values[3] - values[2];
	bottom = values[5] - values[4];
	if ((top - mid) * (mid - bottom) <= 0)
		return -EINVAL;

	return 0;
}

static void oneplus_hall_calibrate(struct oneplus_slider *slider, const int *values)
{
	guard(mutex)(&slider->lock);
	memcpy(slider->calib, values, sizeof(slider->calib));
	slider->calibrated = true;
	slider->recalibrating = true;
	oneplus_slider_debounce(slider);
}

static ssize_t hall_data_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct oneplus_slider *slider = dev_get_drvdata(dev);
	int down, up, ret;

	guard(mutex)(&slider->lock);
	ret = oneplus_hall_sample(slider, &down, &up);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d, %d\n", down, up);
}
static DEVICE_ATTR_RO(hall_data);

static ssize_t hall_data_calib_show(struct device *dev, struct device_attribute *attr,
				    char *buf)
{
	struct oneplus_slider *slider = dev_get_drvdata(dev);
	int *v = slider->calib;

	guard(mutex)(&slider->lock);
	return sysfs_emit(buf, "%d,%d,%d,%d,%d,%d\n",
			  v[0], v[1], v[2], v[3], v[4], v[5]);
}

static ssize_t hall_data_calib_store(struct device *dev, struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct oneplus_slider *slider = dev_get_drvdata(dev);
	int values[SLIDER_HALL_VALUES], ret;

	ret = oneplus_hall_parse_calib(buf, count, values);
	if (ret)
		return ret;

	oneplus_hall_calibrate(slider, values);
	return count;
}
static DEVICE_ATTR_RW(hall_data_calib);

static ssize_t hall_set_value_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	struct oneplus_slider *slider = dev_get_drvdata(dev);

	guard(mutex)(&slider->lock);
	return sysfs_emit(buf, "%d,%d\n", slider->tolerance, slider->outer_limit);
}

static ssize_t hall_set_value_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct oneplus_slider *slider = dev_get_drvdata(dev);
	int v[2], ret;

	ret = oneplus_hall_parse(buf, count, v, ARRAY_SIZE(v));
	if (ret)
		return ret;
	if (v[0] <= 0 || v[1] < v[0])
		return -ERANGE;

	guard(mutex)(&slider->lock);
	slider->tolerance = v[0];
	slider->outer_limit = v[1];
	slider->recalibrating = true;
	oneplus_slider_debounce(slider);
	return count;
}
static DEVICE_ATTR_RW(hall_set_value);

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

static struct device_attribute dev_attr_tri_state =
	__DEVICE_ATTR(tri_state, 0444, state_show, NULL);

static struct attribute *oneplus_hall_attrs[] = {
	&dev_attr_hall_data.attr,
	&dev_attr_hall_data_calib.attr,
	&dev_attr_hall_set_value.attr,
	&dev_attr_tri_state.attr,
	NULL
};

static const struct attribute_group oneplus_hall_group = {
	.attrs = oneplus_hall_attrs,
};

static void oneplus_hall_unregister(void *data)
{
	platform_device_unregister(data);
}

static int oneplus_hall_register(struct oneplus_slider *slider)
{
	static const struct attribute_group *groups[] = {
		&oneplus_hall_group,
		&oneplus_slider_group,
		NULL
	};
	struct device_node *node __free(device_node) = of_find_node_by_path("/soc");
	struct platform_device *soc __free(platform_device_put) = NULL;
	struct platform_device *hall __free(platform_device_put) = NULL;
	int ret;

	if (!node)
		return -ENODEV;
	soc = of_find_device_by_node(node);
	if (!soc)
		return -EPROBE_DEFER;

	/* Android uses both the platform bus name and the labeled SoC path. */
	hall = platform_device_alloc("soc:tri_state_key", PLATFORM_DEVID_NONE);
	if (!hall)
		return -ENOMEM;

	hall->dev.parent = &soc->dev;
	hall->dev.groups = groups;
	platform_set_drvdata(hall, slider);
	ret = platform_device_add(hall);
	if (ret)
		return ret;

	return devm_add_action_or_reset(slider->dev, oneplus_hall_unregister,
					no_free_ptr(hall));
}

static int oneplus_slider_init_sensors(struct oneplus_slider *slider)
{
	static const char * const names[] = { "hall-down", "hall-up" };
	struct device *dev = slider->dev;
	int i, ret;

	if (device_property_present(dev, "slider-gpios")) {
		slider->contacts = devm_gpiod_get_array(dev, "slider", GPIOD_IN);
		if (IS_ERR(slider->contacts))
			return PTR_ERR(slider->contacts);
		if (slider->contacts->ndescs != SLIDER_NUM_CONTACTS)
			return -EINVAL;

		slider->num_irqs = SLIDER_NUM_CONTACTS;
		for (i = 0; i < slider->num_irqs; i++) {
			ret = gpiod_to_irq(slider->contacts->desc[i]);
			if (ret < 0)
				return ret;
			slider->irqs[i] = ret;
		}
		return 0;
	}

	if (!IS_REACHABLE(CONFIG_MXM1120))
		return -EOPNOTSUPP;

	slider->tolerance = 15;
	slider->outer_limit = 22;
	slider->num_irqs = SLIDER_NUM_HALL;
	for (i = 0; i < slider->num_irqs; i++) {
		slider->hall[i] = devm_iio_channel_get(dev, names[i]);
		if (IS_ERR(slider->hall[i]))
			return PTR_ERR(slider->hall[i]);
		ret = devm_mxm1120_get_window_irq(dev, slider->hall[i]);
		if (ret < 0)
			return ret;
		slider->irqs[i] = ret;
	}

	return 0;
}

static void oneplus_slider_report(struct oneplus_slider *slider, bool force)
{
	char name[] = "NAME=soc:tri_state_key";
	char state_env[sizeof("STATE=USB=0\nUSB-HOST=0\n(null)=0")];
	char *envp[3] = { name, state_env, NULL };
	unsigned long active = 0;
	unsigned int prev_state, pos, key;
	int ret;

	guard(mutex)(&slider->lock);
	ret = oneplus_slider_read(slider, &active);
	if (ret) {
		dev_err_ratelimited(slider->dev, "failed to read slider: %d\n", ret);
		if (!slider->contacts)
			queue_delayed_work(system_freezable_wq, &slider->work,
					   msecs_to_jiffies(250));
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

	if (!force && !slider->recalibrating && prev_state != SLIDER_STATE_UNKNOWN &&
	    pos != prev_state) {
		int down, up;

		/* Confirm Hall movement with a fresh conversion before rescue. */
		if (slider->contacts ||
		    (!oneplus_hall_sample(slider, &down, &up) &&
		     oneplus_hall_position(slider, down, up) == active))
			oneplus_slider_check_rescue(slider);
	}
	if (slider->recalibrating)
		slider->rescue_count = 0;
	slider->recalibrating = false;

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

	scoped_guard(mutex, &oneplus_slider_proc_lock) {
		struct oneplus_slider *slider = oneplus_slider_active;

		if (slider && !slider->contacts) {
			int *v = slider->calib;

			guard(mutex)(&slider->lock);
			scnprintf(out, sizeof(out), "%d,%d,%d,%d,%d,%d\n",
				  v[0], v[1], v[2], v[3], v[4], v[5]);
		} else {
			strscpy(out, oneplus_slider_calib);
		}
	}
	return simple_read_from_buffer(buf, len, pos, out, strlen(out));
}

static ssize_t oneplus_slider_calib_write(struct file *file,
					  const char __user *buf,
					  size_t len, loff_t *pos)
{
	char tmp[sizeof(oneplus_slider_calib)] = {};
	int values[SLIDER_HALL_VALUES], ret;

	if (len >= sizeof(tmp))
		return -E2BIG;
	if (copy_from_user(tmp, buf, len))
		return -EFAULT;
	ret = oneplus_hall_parse_calib(tmp, len, values);
	if (ret)
		return ret;

	guard(mutex)(&oneplus_slider_proc_lock);
	if (oneplus_slider_active) {
		if (oneplus_slider_active->contacts)
			return -EOPNOTSUPP;
		oneplus_hall_calibrate(oneplus_slider_active, values);
	}
	strscpy(oneplus_slider_calib, tmp);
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
	int values[SLIDER_HALL_VALUES];

	scoped_guard(mutex, &oneplus_slider_proc_lock) {
		oneplus_slider_active = slider;
		if (!slider->contacts &&
		    !oneplus_hall_parse_calib(oneplus_slider_calib,
					      strlen(oneplus_slider_calib), values))
			oneplus_hall_calibrate(slider, values);
	}

	return devm_add_action_or_reset(dev, oneplus_slider_remove_proc, slider);
}

static int oneplus_slider_setup_input(struct device *dev,
				      struct oneplus_slider *slider)
{
	struct input_dev *input;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = slider->contacts ? "oplus,tri-state-key" : "oplus,hall_tri_state_key";
	input->id.bustype = BUS_HOST;
	input_set_capability(input, EV_KEY, KEY_F1);
	input_set_capability(input, EV_KEY, KEY_F2);
	input_set_capability(input, EV_KEY, KEY_F3);

	slider->input = input;
	return input_register_device(input);
}

static int oneplus_slider_read_initial(struct oneplus_slider *slider)
{
	unsigned long active = 0;
	int ret;

	guard(mutex)(&slider->lock);
	ret = oneplus_slider_read(slider, &active);
	if (ret)
		return ret;
	if (is_power_of_2(active))
		WRITE_ONCE(slider->state, oneplus_slider_active_to_state(active));
	return 0;
}

static irqreturn_t oneplus_slider_irq(int irq, void *data)
{
	struct oneplus_slider *slider = data;

	pm_wakeup_event(slider->dev, slider->contacts ? 2 * SLIDER_DEBOUNCE_MS : 250);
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

	ret = oneplus_slider_init_sensors(slider);
	if (ret)
		return dev_err_probe(dev, ret, "failed to acquire slider sensors\n");

	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = devm_device_init_wakeup(dev);
		if (ret)
			return ret;
	}

	ret = oneplus_slider_setup_input(dev, slider);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register slider input device\n");

	ret = devm_delayed_work_autocancel(dev, &slider->work, oneplus_slider_sample);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &slider->boot_sync_work,
					   oneplus_slider_boot_sync);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, slider);
	for (i = 0; i < slider->num_irqs; i++) {
		unsigned long flags = IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING;

		ret = devm_request_irq(dev, slider->irqs[i], oneplus_slider_irq,
				       slider->contacts ? flags : 0, dev_name(dev), slider);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request slider interrupt\n");
	}

	ret = oneplus_slider_read_initial(slider);
	if (ret)
		return dev_err_probe(dev, ret, "failed to sample slider\n");
	if (!slider->contacts) {
		ret = devm_device_add_group(dev, &oneplus_hall_group);
		if (ret)
			return ret;
		ret = oneplus_hall_register(slider);
		if (ret)
			return ret;
	}

	ret = oneplus_slider_setup_proc(dev, slider);
	if (ret)
		return dev_err_probe(dev, ret, "failed to create slider procfs entry\n");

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

	for (i = 0; i < slider->num_irqs; i++) {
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
		for (i = 0; i < slider->num_irqs; i++)
			disable_irq_wake(slider->irqs[i]);
		slider->wake_armed = false;
	}

	/* The Hall variant must refresh its interrupt windows on resume. */
	if (slider->contacts) {
		unsigned long active = 0;

		guard(mutex)(&slider->lock);
		if (!oneplus_slider_read(slider, &active) && is_power_of_2(active) &&
		    active == slider->reported &&
		    oneplus_slider_active_to_state(active) == slider->state)
			return 0;
	}

	oneplus_slider_debounce(slider);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(oneplus_slider_pm, oneplus_slider_suspend,
				oneplus_slider_resume);

static const struct of_device_id oneplus_slider_of_match[] = {
	{ .compatible = "oneplus,guacamole-alert-slider" },
	{ .compatible = "oneplus,guacamoleb-alert-slider" },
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
	int ret;

	if (IS_ENABLED(CONFIG_PROC_FS)) {
		oneplus_slider_proc_dir = proc_mkdir("tristatekey", NULL);
		if (oneplus_slider_proc_dir) {
			proc_set_user(oneplus_slider_proc_dir, GLOBAL_ROOT_UID, KGIDT_INIT(1000));
			proc_create_single("tri_state", 0444,
					   oneplus_slider_proc_dir,
					   oneplus_slider_global_proc_show);
			proc_create("hall_data_calib", 0664,
				    oneplus_slider_proc_dir,
				    &oneplus_slider_calib_ops);
		}
	}

	ret = platform_driver_register(&oneplus_slider_driver);
	if (ret)
		proc_remove(oneplus_slider_proc_dir);
	return ret;
}
module_init(oneplus_slider_init);

static void __exit oneplus_slider_exit(void)
{
	platform_driver_unregister(&oneplus_slider_driver);
	proc_remove(oneplus_slider_proc_dir);
	oneplus_slider_proc_dir = NULL;
}
module_exit(oneplus_slider_exit);

MODULE_IMPORT_NS("IIO_CONSUMER");
MODULE_DESCRIPTION("OnePlus 7 series alert slider driver");
MODULE_LICENSE("GPL");
