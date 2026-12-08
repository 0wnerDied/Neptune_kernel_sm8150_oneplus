// SPDX-License-Identifier: GPL-2.0-only

#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/kernel.h>
#include <linux/kstrtox.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/slab.h>
#include <linux/string.h>

#define GUACAMOLE_POPUP_HALL_MAX	512
#define GUACAMOLE_POPUP_SENSITIVITY_0P034MT	2

enum guacamole_popup_calibration_field {
	POPUP_DOWN_LIMIT,
	POPUP_UP_LIMIT,
	POPUP_BRAKE_DOWN_HALL_DOWN,
	POPUP_BRAKE_DOWN_HALL_UP,
	POPUP_BRAKE_UP_HALL_DOWN,
	POPUP_BRAKE_UP_HALL_UP,
	POPUP_CLOSED_HALL_DOWN,
	POPUP_CLOSED_HALL_UP,
	POPUP_OPEN_HALL_DOWN,
	POPUP_OPEN_HALL_UP,
	POPUP_TRAVEL,
	POPUP_SENSITIVITY,
	POPUP_CALIBRATION_FIELDS,
};

enum guacamole_popup_position {
	POPUP_POSITION_OPEN = 0,
	POPUP_POSITION_CLOSED = 1,
	POPUP_POSITION_BETWEEN = 2,
};

struct guacamole_popup {
	struct device *dev;
	struct gpio_desc *sleep;
	struct gpio_desc *boost;
	struct gpio_desc *direction;
	struct gpio_desc *mode1;
	struct pinctrl *pinctrl;
	struct pinctrl_state *idle_pins;
	struct pwm_device *step;
	struct iio_channel *hall_up;
	struct iio_channel *hall_down;
	struct mutex calibration_lock;
	u16 calibration[POPUP_CALIBRATION_FIELDS];
};

static int guacamole_popup_idle(struct guacamole_popup *motor)
{
	struct pwm_state state;
	int sleep_ret, boost_ret, pwm_ret, pin_ret, mode_ret, dir_ret;

	/* Remove bridge drive and its supply even if pulse control fails. */
	sleep_ret = gpiod_set_value_cansleep(motor->sleep, 1);
	boost_ret = gpiod_set_value_cansleep(motor->boost, 0);

	pwm_init_state(motor->step, &state);
	state.enabled = false;
	pwm_ret = pwm_apply_might_sleep(motor->step, &state);
	pin_ret = pinctrl_select_state(motor->pinctrl, motor->idle_pins);

	mode_ret = gpiod_set_value_cansleep(motor->mode1, 0);
	dir_ret = gpiod_set_value_cansleep(motor->direction, 1);

	return sleep_ret ?: boost_ret ?: pwm_ret ?: pin_ret ?: mode_ret ?: dir_ret;
}

static void guacamole_popup_power_off(void *data)
{
	struct guacamole_popup *motor = data;
	int ret;

	ret = guacamole_popup_idle(motor);
	if (ret)
		dev_err(motor->dev, "failed to put the motor in standby: %d\n", ret);
}

static int guacamole_popup_read_halls(struct guacamole_popup *motor, int *down,
				      int *up)
{
	int ret;

	ret = iio_read_channel_raw(motor->hall_down, down);
	if (ret < 0)
		return ret;

	ret = iio_read_channel_raw(motor->hall_up, up);
	if (ret < 0)
		return ret;

	if (*down < -GUACAMOLE_POPUP_HALL_MAX || *down >= GUACAMOLE_POPUP_HALL_MAX ||
	    *up < -GUACAMOLE_POPUP_HALL_MAX || *up >= GUACAMOLE_POPUP_HALL_MAX)
		return -ERANGE;

	*down = abs(*down);
	*up = abs(*up);
	return 0;
}

static ssize_t hall_data_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);
	int down, up, ret;

	ret = guacamole_popup_read_halls(motor, &down, &up);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d,%d\n", down, up);
}
static DEVICE_ATTR_RO(hall_data);

static int guacamole_popup_parse_calibration(const char *buf, size_t count, u16 *cal)
{
	char data[POPUP_CALIBRATION_FIELDS * 6 + 1];
	char *cursor = data;
	unsigned int i;

	if (!count || count >= sizeof(data) || strnlen(buf, count) != count)
		return -EINVAL;

	memcpy(data, buf, count);
	data[count] = '\0';

	for (i = 0; i < POPUP_CALIBRATION_FIELDS; i++) {
		char *field = strsep(&cursor, ",");

		if (!field || kstrtou16(field, 10, &cal[i]))
			return -EINVAL;
		if (i < POPUP_TRAVEL && cal[i] > GUACAMOLE_POPUP_HALL_MAX)
			return -EINVAL;
	}

	if (cursor || !cal[POPUP_DOWN_LIMIT] || !cal[POPUP_UP_LIMIT] ||
	    !cal[POPUP_TRAVEL] || cal[POPUP_SENSITIVITY] != GUACAMOLE_POPUP_SENSITIVITY_0P034MT)
		return -EINVAL;

	if (cal[POPUP_CLOSED_HALL_DOWN] <= cal[POPUP_DOWN_LIMIT] ||
	    cal[POPUP_CLOSED_HALL_UP] > cal[POPUP_UP_LIMIT] ||
	    cal[POPUP_OPEN_HALL_DOWN] > cal[POPUP_DOWN_LIMIT] ||
	    cal[POPUP_OPEN_HALL_UP] <= cal[POPUP_UP_LIMIT])
		return -EINVAL;

	return 0;
}

static ssize_t hall_calibration_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);
	unsigned int i;
	ssize_t len = 0;

	mutex_lock(&motor->calibration_lock);
	if (motor->calibration[POPUP_TRAVEL]) {
		for (i = 0; i < POPUP_CALIBRATION_FIELDS; i++)
			len += sysfs_emit_at(buf, len, "%u%c", motor->calibration[i],
					     i == POPUP_CALIBRATION_FIELDS - 1 ? '\n' : ',');
	} else {
		len = -ENODATA;
	}
	mutex_unlock(&motor->calibration_lock);

	return len;
}

static ssize_t hall_calibration_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);
	u16 cal[POPUP_CALIBRATION_FIELDS];
	int ret;

	ret = guacamole_popup_parse_calibration(buf, count, cal);
	if (ret)
		return ret;

	mutex_lock(&motor->calibration_lock);
	memcpy(motor->calibration, cal, sizeof(cal));
	mutex_unlock(&motor->calibration_lock);

	return count;
}
static DEVICE_ATTR_RW(hall_calibration);

static ssize_t position_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);
	enum guacamole_popup_position position = POPUP_POSITION_BETWEEN;
	bool closed, opened;
	int down, up, ret;

	mutex_lock(&motor->calibration_lock);
	if (!motor->calibration[POPUP_TRAVEL]) {
		ret = -ENODATA;
		goto unlock;
	}

	ret = guacamole_popup_read_halls(motor, &down, &up);
	if (ret)
		goto unlock;

	closed = down > motor->calibration[POPUP_DOWN_LIMIT];
	opened = up > motor->calibration[POPUP_UP_LIMIT];
	if (closed && !opened)
		position = POPUP_POSITION_CLOSED;
	else if (opened && !closed)
		position = POPUP_POSITION_OPEN;

	ret = sysfs_emit(buf, "%u\n", position);

unlock:
	mutex_unlock(&motor->calibration_lock);
	return ret;
}
static DEVICE_ATTR_RO(position);

static struct attribute *guacamole_popup_attrs[] = {
	&dev_attr_hall_calibration.attr,
	&dev_attr_hall_data.attr,
	&dev_attr_position.attr,
	NULL,
};
ATTRIBUTE_GROUPS(guacamole_popup);

static int guacamole_popup_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct guacamole_popup *motor;
	struct pinctrl_state *step_pins;
	int ret;

	motor = devm_kzalloc(dev, sizeof(*motor), GFP_KERNEL);
	if (!motor)
		return -ENOMEM;

	motor->dev = dev;
	mutex_init(&motor->calibration_lock);
	motor->sleep = devm_gpiod_get(dev, "sleep", GPIOD_OUT_HIGH);
	if (IS_ERR(motor->sleep))
		return dev_err_probe(dev, PTR_ERR(motor->sleep), "failed to assert sleep\n");

	motor->boost = devm_gpiod_get(dev, "boost", GPIOD_OUT_LOW);
	if (IS_ERR(motor->boost))
		return dev_err_probe(dev, PTR_ERR(motor->boost), "failed to disable boost\n");

	motor->direction = devm_gpiod_get(dev, "direction", GPIOD_OUT_HIGH);
	if (IS_ERR(motor->direction))
		return dev_err_probe(dev, PTR_ERR(motor->direction), "failed to get direction\n");

	motor->mode1 = devm_gpiod_get(dev, "mode1", GPIOD_OUT_LOW);
	if (IS_ERR(motor->mode1))
		return dev_err_probe(dev, PTR_ERR(motor->mode1), "failed to get M1\n");

	motor->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(motor->pinctrl))
		return dev_err_probe(dev, PTR_ERR(motor->pinctrl), "failed to get pinctrl\n");

	motor->idle_pins = pinctrl_lookup_state(motor->pinctrl, PINCTRL_STATE_DEFAULT);
	if (IS_ERR(motor->idle_pins))
		return dev_err_probe(dev, PTR_ERR(motor->idle_pins), "missing standby pins\n");

	step_pins = pinctrl_lookup_state(motor->pinctrl, "step");
	if (IS_ERR(step_pins))
		return dev_err_probe(dev, PTR_ERR(step_pins), "missing STEP pins\n");

	motor->step = devm_pwm_get(dev, "step");
	if (IS_ERR(motor->step))
		return dev_err_probe(dev, PTR_ERR(motor->step), "failed to get STEP PWM\n");

	ret = devm_add_action_or_reset(dev, guacamole_popup_power_off, motor);
	if (ret)
		return ret;

	ret = guacamole_popup_idle(motor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to put the motor in standby\n");

	motor->hall_up = devm_iio_channel_get(dev, "hall-up");
	if (IS_ERR(motor->hall_up))
		return dev_err_probe(dev, PTR_ERR(motor->hall_up),
				     "failed to get upper Hall sensor\n");

	motor->hall_down = devm_iio_channel_get(dev, "hall-down");
	if (IS_ERR(motor->hall_down))
		return dev_err_probe(dev, PTR_ERR(motor->hall_down),
				     "failed to get lower Hall sensor\n");

	platform_set_drvdata(pdev, motor);

	return 0;
}

static void guacamole_popup_shutdown(struct platform_device *pdev)
{
	guacamole_popup_power_off(platform_get_drvdata(pdev));
}

static const struct of_device_id guacamole_popup_of_match[] = {
	{ .compatible = "oneplus,guacamole-camera-popup" },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, guacamole_popup_of_match);

static struct platform_driver guacamole_popup_driver = {
	.probe = guacamole_popup_probe,
	.shutdown = guacamole_popup_shutdown,
	.driver = {
		.name = "guacamole-camera-popup",
		.of_match_table = guacamole_popup_of_match,
		.dev_groups = guacamole_popup_groups,
	},
};
module_platform_driver(guacamole_popup_driver);

MODULE_DESCRIPTION("OnePlus 7 Pro pop-up camera motor and Hall feedback");
MODULE_LICENSE("GPL");
