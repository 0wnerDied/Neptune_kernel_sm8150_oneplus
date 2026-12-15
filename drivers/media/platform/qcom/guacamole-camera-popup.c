// SPDX-License-Identifier: GPL-2.0-only

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/iio/consumer.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/kstrtox.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/pwm.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#define GUACAMOLE_POPUP_HALL_MAX	512
#define GUACAMOLE_POPUP_SENSITIVITY_0P034MT	2
#define GUACAMOLE_POPUP_MICROSTEPS	32
#define GUACAMOLE_POPUP_TRAVEL_LIMIT	1380
#define GUACAMOLE_POPUP_RETRACT_EXTRA	20
#define GUACAMOLE_POPUP_RAMP_STEPS	30
/* Match the vendor LPG dividers of 2048 and 256 at 19.2 MHz. */
#define GUACAMOLE_POPUP_SLOW_NS		106667
#define GUACAMOLE_POPUP_FAST_NS		13334
/* Nominal OnePlus timer periods before LPG quantization. */
#define GUACAMOLE_POPUP_RAMP_TICK_NS	104166
#define GUACAMOLE_POPUP_STEP_TICK_NS	12000
#define GUACAMOLE_POPUP_BOOST_US		10000
#define GUACAMOLE_POPUP_WAKE_US		1000
#define GUACAMOLE_POPUP_STEP_MIN_NS	1900
#define GUACAMOLE_POPUP_PUSH_POLL_MS	100
#define GUACAMOLE_POPUP_WAKE_MS		1000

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

/* The OnePlus 7 Pro defaults have no per-module endpoint samples. */
static const u16 guacamole_popup_defaults[POPUP_CALIBRATION_FIELDS] = {
	[POPUP_DOWN_LIMIT] = 150,
	[POPUP_UP_LIMIT] = 150,
	[POPUP_BRAKE_DOWN_HALL_DOWN] = 500,
	[POPUP_BRAKE_UP_HALL_UP] = 500,
	[POPUP_TRAVEL] = GUACAMOLE_POPUP_TRAVEL_LIMIT,
	[POPUP_SENSITIVITY] = GUACAMOLE_POPUP_SENSITIVITY_0P034MT,
};

static bool guacamole_popup_is_preset(const u16 *cal)
{
	return !memcmp(cal, guacamole_popup_defaults, sizeof(guacamole_popup_defaults));
}

enum guacamole_popup_position {
	POPUP_POSITION_OPEN = 0,
	POPUP_POSITION_CLOSED = 1,
	POPUP_POSITION_BETWEEN = 2,
};

enum guacamole_popup_move_state {
	POPUP_IDLE,
	POPUP_EXTENDING,
	POPUP_RETRACTING,
	POPUP_EXTENSION_STOPPED,
	POPUP_RETRACTION_STOPPED,
};

struct guacamole_popup {
	struct device *dev;
	struct device *class_dev;
	struct gpio_desc *sleep;
	struct gpio_desc *boost;
	struct gpio_desc *direction;
	struct gpio_desc *mode1;
	struct pinctrl *pinctrl;
	struct pinctrl_state *idle_pins;
	struct pinctrl_state *step_pins;
	struct pwm_device *step;
	struct iio_channel *hall_up;
	struct iio_channel *hall_down;
	struct input_dev *input;
	struct mutex calibration_lock;
	u16 calibration[POPUP_CALIBRATION_FIELDS];
	struct mutex hardware_lock;
	struct work_struct move_work;
	struct work_struct cutoff_work;
	struct delayed_work free_fall_work;
	struct delayed_work push_down_work;
	struct hrtimer watchdog;
	atomic_t stop_error;
	atomic_t hardware_fault;
	atomic_t free_fall_edges;
	int free_fall_irq;
	u64 slow_period;
	u64 fast_period;
	bool period_measured;
	bool extend;
	bool extended;
	enum guacamole_popup_position position;
	enum guacamole_popup_move_state move_state;
	bool moving;
	bool blocked;
	bool recover;
	bool wake_armed;
	bool infrared_shutdown;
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

static int guacamole_popup_pwm(struct guacamole_popup *motor, unsigned int period,
			       bool enable)
{
	struct pwm_state state;

	pwm_init_state(motor->step, &state);
	if (enable) {
		state.period = period;
		state.duty_cycle = period / 2;
	}
	state.enabled = enable;

	return pwm_apply_might_sleep(motor->step, &state);
}

static int guacamole_popup_measure_period(struct guacamole_popup *motor,
					  unsigned int period, u64 *actual)
{
	struct pwm_state state;
	int ret, stop_ret;

	/* The bridge is asleep, the boost is off and STEP is isolated. */
	ret = guacamole_popup_pwm(motor, period, true);
	if (!ret)
		ret = pwm_get_state_hw(motor->step, &state);
	stop_ret = guacamole_popup_pwm(motor, 0, false);
	if (ret || stop_ret)
		return ret ?: stop_ret;

	if (!state.enabled || state.period > period || state.duty_cycle >= state.period ||
	    state.duty_cycle < GUACAMOLE_POPUP_STEP_MIN_NS ||
	    state.period - state.duty_cycle < GUACAMOLE_POPUP_STEP_MIN_NS)
		return -ERANGE;

	*actual = state.period;
	return 0;
}

static int guacamole_popup_stop_hardware(struct guacamole_popup *motor)
{
	int ret;

	mutex_lock(&motor->hardware_lock);
	ret = guacamole_popup_idle(motor);
	mutex_unlock(&motor->hardware_lock);
	if (ret) {
		atomic_set(&motor->hardware_fault, ret);
		dev_err(motor->dev, "failed to stop the motor: %d\n", ret);
	}
	return ret;
}

static void guacamole_popup_cutoff(struct work_struct *work)
{
	struct guacamole_popup *motor = container_of(work, struct guacamole_popup,
						     cutoff_work);

	guacamole_popup_stop_hardware(motor);
}

static void guacamole_popup_request_stop(struct guacamole_popup *motor, int error)
{
	/* Cancellation or a fall takes priority over a pending travel deadline. */
	if (!atomic_cmpxchg(&motor->stop_error, 0, error))
		queue_work(system_highpri_wq, &motor->cutoff_work);
	else if (error != -ETIMEDOUT)
		atomic_cmpxchg(&motor->stop_error, -ETIMEDOUT, error);
}

static void guacamole_popup_queue_motion(struct guacamole_popup *motor)
{
	cancel_delayed_work(&motor->push_down_work);
	if (!motor->extend)
		motor->extended = false;
	atomic_set(&motor->stop_error, 0);
	motor->moving = true;
	queue_work(system_wq, &motor->move_work);
}

static void guacamole_popup_free_fall_worker(struct work_struct *work)
{
	struct guacamole_popup *motor = container_of(to_delayed_work(work), struct guacamole_popup,
						     free_fall_work);
	int edges = atomic_xchg(&motor->free_fall_edges, 0);

	/* The shared detector reports a burst for an infrared event. */
	if (edges > 1)
		WRITE_ONCE(motor->infrared_shutdown, true);
	if (edges != 1)
		return;

	mutex_lock(&motor->calibration_lock);
	if (motor->blocked || !motor->calibration[POPUP_TRAVEL] ||
	    atomic_read(&motor->hardware_fault))
		goto unlock;

	if (!motor->moving) {
		WRITE_ONCE(motor->extend, false);
		guacamole_popup_queue_motion(motor);
	} else if (motor->extend) {
		motor->recover = true;
		guacamole_popup_request_stop(motor, -EINTR);
	}

unlock:
	mutex_unlock(&motor->calibration_lock);
}

static irqreturn_t guacamole_popup_free_fall_irq(int irq, void *data)
{
	struct guacamole_popup *motor = data;

	if (READ_ONCE(motor->wake_armed)) {
		pm_wakeup_event(motor->dev, GUACAMOLE_POPUP_WAKE_MS);
		atomic_inc(&motor->free_fall_edges);
		return IRQ_HANDLED;
	}

	if (!READ_ONCE(motor->blocked) && atomic_inc_return(&motor->free_fall_edges) == 1)
		queue_delayed_work(system_highpri_wq, &motor->free_fall_work, msecs_to_jiffies(1));
	return IRQ_HANDLED;
}

static enum hrtimer_restart guacamole_popup_watchdog(struct hrtimer *timer)
{
	struct guacamole_popup *motor = container_of(timer, struct guacamole_popup, watchdog);

	guacamole_popup_request_stop(motor, -ETIMEDOUT);
	return HRTIMER_NORESTART;
}

static int guacamole_popup_read_hall(struct iio_channel *chan, int *val)
{
	int ret;

	ret = iio_read_channel_raw(chan, val);
	if (ret < 0)
		return ret;

	if (*val < -GUACAMOLE_POPUP_HALL_MAX || *val >= GUACAMOLE_POPUP_HALL_MAX)
		return -ERANGE;

	*val = abs(*val);
	return 0;
}

static int guacamole_popup_read_halls(struct guacamole_popup *motor, int *down,
				      int *up)
{
	int ret;

	ret = guacamole_popup_read_hall(motor->hall_down, down);
	if (ret)
		return ret;

	return guacamole_popup_read_hall(motor->hall_up, up);
}

static enum guacamole_popup_position guacamole_popup_get_position(const u16 *cal,
								  int down, int up)
{
	bool closed = down > cal[POPUP_DOWN_LIMIT];
	bool opened = up > cal[POPUP_UP_LIMIT];

	if (closed && !opened)
		return POPUP_POSITION_CLOSED;
	if (opened && !closed)
		return POPUP_POSITION_OPEN;
	return POPUP_POSITION_BETWEEN;
}

static int guacamole_popup_prepare(struct guacamole_popup *motor, bool extend,
				   u64 duration)
{
	int ret;

	ret = pinctrl_select_state(motor->pinctrl, motor->step_pins);
	if (ret)
		return ret;
	ret = gpiod_set_value_cansleep(motor->direction, extend);
	if (ret)
		return ret;
	ret = gpiod_set_value_cansleep(motor->mode1, 1);
	if (ret)
		return ret;

	/* The whole powered interval is covered, including startup delays. */
	hrtimer_start(&motor->watchdog, ns_to_ktime(duration), HRTIMER_MODE_REL);
	return gpiod_set_value_cansleep(motor->boost, 1);
}

static int guacamole_popup_wait_endpoint(struct guacamole_popup *motor, const u16 *cal,
					 enum guacamole_popup_position target, u64 end,
					 bool timed)
{
	bool open = target == POPUP_POSITION_OPEN;
	struct iio_channel *chan = open ? motor->hall_up : motor->hall_down;
	u16 limit = cal[open ? POPUP_UP_LIMIT : POPUP_DOWN_LIMIT];
	int previous = 0;
	int val, ret;

	for (;;) {
		ret = atomic_read(&motor->stop_error);
		/* Only the final travel deadline can defer to the stopped Hall check. */
		if (!end && ret == -ETIMEDOUT)
			return 0;
		if (ret)
			return ret;
		if (end) {
			s64 left = ktime_us_delta(ns_to_ktime(end), ktime_get());

			if (left <= 0)
				return 0;

			/*
			 * Extension starts at the closed endpoint. A new MXM1120
			 * conversion can take 25 ms and delay the switch to fast
			 * steps. For a partial retraction keep checking the Hall
			 * sensor all the way through the ramp.
			 */
			if (open && left <= 25000 &&
			    cal[POPUP_TRAVEL] > GUACAMOLE_POPUP_RAMP_STEPS) {
				usleep_range(left, left + 100);
				continue;
			}
		}

		ret = guacamole_popup_read_hall(chan, &val);
		if (ret)
			return ret;

		/*
		 * The board preset uses a travel timer. Its Hall limits
		 * classify the stopped position well before full travel.
		 * Stop early if the field stops rising in the end zone.
		 */
		if ((!timed && val > limit) || (previous > limit && val <= previous))
			return 1;
		previous = val;
		usleep_range(2000, 3000);
	}
}

static void guacamole_popup_report_key(struct guacamole_popup *motor, unsigned int key)
{
	input_report_key(motor->input, key, 1);
	input_sync(motor->input);
	input_report_key(motor->input, key, 0);
	input_sync(motor->input);
}

static void guacamole_popup_push_down_worker(struct work_struct *work)
{
	struct guacamole_popup *motor = container_of(to_delayed_work(work),
						     struct guacamole_popup,
						     push_down_work);
	u16 cal[POPUP_CALIBRATION_FIELDS];
	int up, ret;

	mutex_lock(&motor->calibration_lock);
	if (motor->blocked || motor->moving || !motor->extended ||
	    !motor->calibration[POPUP_TRAVEL] || atomic_read(&motor->hardware_fault)) {
		mutex_unlock(&motor->calibration_lock);
		return;
	}
	memcpy(cal, motor->calibration, sizeof(cal));
	mutex_unlock(&motor->calibration_lock);

	ret = guacamole_popup_read_hall(motor->hall_up, &up);

	mutex_lock(&motor->calibration_lock);
	if (motor->blocked || motor->moving || !motor->extended ||
	    !motor->calibration[POPUP_TRAVEL] || atomic_read(&motor->hardware_fault)) {
		mutex_unlock(&motor->calibration_lock);
		return;
	}

	if (!ret && up <= cal[POPUP_UP_LIMIT]) {
		motor->extended = false;
		motor->position = POPUP_POSITION_BETWEEN;
		guacamole_popup_report_key(motor, KEY_F14);
		WRITE_ONCE(motor->extend, false);
		guacamole_popup_queue_motion(motor);
	} else {
		queue_delayed_work(system_freezable_power_efficient_wq,
				   &motor->push_down_work,
				   msecs_to_jiffies(GUACAMOLE_POPUP_PUSH_POLL_MS));
	}
	mutex_unlock(&motor->calibration_lock);
}

static int guacamole_popup_move(struct guacamole_popup *motor, const u16 *cal, bool extend,
				bool *started, enum guacamole_popup_position *position)
{
	enum guacamole_popup_position target = extend ? POPUP_POSITION_OPEN : POPUP_POSITION_CLOSED;
	bool timed = guacamole_popup_is_preset(cal);
	unsigned int travel, ramp;
	u64 slow, fast, duration, end;
	int down, up, ret;

	ret = guacamole_popup_read_halls(motor, &down, &up);
	if (ret)
		return ret;
	*position = guacamole_popup_get_position(cal, down, up);
	if (*position == target)
		return 0;
	if (down > cal[POPUP_DOWN_LIMIT] && up > cal[POPUP_UP_LIMIT])
		return -ERANGE;
	/* A stopped extension can leave the camera partway out. */
	if (extend && *position == POPUP_POSITION_BETWEEN)
		return -EAGAIN;

	travel = min_t(unsigned int, cal[POPUP_TRAVEL], GUACAMOLE_POPUP_TRAVEL_LIMIT);
	if (!extend)
		travel += GUACAMOLE_POPUP_RETRACT_EXTRA;
	travel *= GUACAMOLE_POPUP_MICROSTEPS;
	ramp = min(travel, GUACAMOLE_POPUP_RAMP_STEPS * GUACAMOLE_POPUP_MICROSTEPS);

	mutex_lock(&motor->hardware_lock);
	ret = atomic_read(&motor->stop_error);
	if (!ret && !motor->period_measured) {
		ret = guacamole_popup_measure_period(motor, GUACAMOLE_POPUP_SLOW_NS,
						     &motor->slow_period);
		if (!ret)
			ret = guacamole_popup_measure_period(motor, GUACAMOLE_POPUP_FAST_NS,
							     &motor->fast_period);
		if (!ret)
			motor->period_measured = true;
	}
	if (!ret)
		ret = atomic_read(&motor->stop_error);
	if (!ret) {
		slow = motor->slow_period;
		fast = motor->fast_period;
		if (timed) {
			slow = min_t(u64, slow, GUACAMOLE_POPUP_RAMP_TICK_NS);
			fast = min_t(u64, fast, GUACAMOLE_POPUP_STEP_TICK_NS);
		}
		duration = slow * ramp + fast * (travel - ramp);
		duration += (GUACAMOLE_POPUP_BOOST_US + GUACAMOLE_POPUP_WAKE_US) * NSEC_PER_USEC;
		ret = guacamole_popup_prepare(motor, extend, duration);
	}
	mutex_unlock(&motor->hardware_lock);
	if (ret)
		return ret;

	fsleep(GUACAMOLE_POPUP_BOOST_US);
	mutex_lock(&motor->hardware_lock);
	ret = atomic_read(&motor->stop_error);
	if (!ret)
		ret = gpiod_set_value_cansleep(motor->sleep, 0);
	mutex_unlock(&motor->hardware_lock);
	if (ret)
		return ret;

	fsleep(GUACAMOLE_POPUP_WAKE_US);
	mutex_lock(&motor->hardware_lock);
	ret = atomic_read(&motor->stop_error);
	end = ktime_get_ns() + slow * ramp;
	if (!ret)
		ret = guacamole_popup_pwm(motor, GUACAMOLE_POPUP_SLOW_NS, true);
	mutex_unlock(&motor->hardware_lock);
	if (ret)
		return ret;
	*started = true;
	WRITE_ONCE(motor->move_state, extend ? POPUP_EXTENDING : POPUP_RETRACTING);
	guacamole_popup_report_key(motor, extend ? KEY_F15 : KEY_F18);

	ret = guacamole_popup_wait_endpoint(motor, cal, target, end, false);
	if (ret || travel == ramp)
		return ret > 0 ? 0 : ret ?: -ETIMEDOUT;

	mutex_lock(&motor->hardware_lock);
	ret = atomic_read(&motor->stop_error);
	if (!ret)
		ret = guacamole_popup_pwm(motor, 0, false);
	if (!ret)
		ret = atomic_read(&motor->stop_error);
	if (!ret)
		ret = guacamole_popup_pwm(motor, GUACAMOLE_POPUP_FAST_NS, true);
	mutex_unlock(&motor->hardware_lock);
	if (ret)
		return ret;

	ret = guacamole_popup_wait_endpoint(motor, cal, target, 0,
					    timed && *position != POPUP_POSITION_BETWEEN);
	return ret > 0 ? 0 : ret;
}

static void guacamole_popup_move_worker(struct work_struct *work)
{
	struct guacamole_popup *motor = container_of(work, struct guacamole_popup, move_work);
	enum guacamole_popup_position position = POPUP_POSITION_BETWEEN;
	u16 cal[POPUP_CALIBRATION_FIELDS];
	bool extend, started = false;
	int ret, stop_ret, down, up;

	mutex_lock(&motor->calibration_lock);
	memcpy(cal, motor->calibration, sizeof(cal));
	extend = motor->extend;
	mutex_unlock(&motor->calibration_lock);

	ret = guacamole_popup_move(motor, cal, extend, &started, &position);
	stop_ret = guacamole_popup_stop_hardware(motor);
	if (started)
		WRITE_ONCE(motor->move_state, extend ? POPUP_EXTENSION_STOPPED :
			   POPUP_RETRACTION_STOPPED);
	hrtimer_cancel(&motor->watchdog);
	ret = ret ?: stop_ret;
	if (started && !ret) {
		bool expired = atomic_read(&motor->stop_error) == -ETIMEDOUT;

		/* Allow a fresh 80 Hz conversion with the bridge already off. */
		if (expired)
			usleep_range(13000, 14000);
		ret = guacamole_popup_read_halls(motor, &down, &up);
		if (!ret) {
			position = guacamole_popup_get_position(cal, down, up);
			if (position != (extend ? POPUP_POSITION_OPEN : POPUP_POSITION_CLOSED))
				ret = expired ? -ETIMEDOUT : -EIO;
		}
	}
	mutex_lock(&motor->calibration_lock);
	/* Drain cutoffs before another request can start a pulse train. */
	cancel_work_sync(&motor->cutoff_work);
	ret = ret ?: atomic_read(&motor->hardware_fault);
	if (!ret) {
		int reason = atomic_read(&motor->stop_error);

		if (reason != -ETIMEDOUT)
			ret = reason;
	}
	/* Publish only a verified endpoint, before the completion event. */
	motor->position = ret ? POPUP_POSITION_BETWEEN : position;
	motor->moving = false;
	if (motor->recover && !motor->blocked && !atomic_read(&motor->hardware_fault)) {
		motor->extended = false;
		WRITE_ONCE(motor->extend, false);
		guacamole_popup_queue_motion(motor);
	} else if (extend && !ret && !motor->blocked && !atomic_read(&motor->hardware_fault)) {
		motor->extended = true;
		queue_delayed_work(system_freezable_power_efficient_wq,
				   &motor->push_down_work,
				   msecs_to_jiffies(GUACAMOLE_POPUP_PUSH_POLL_MS));
	} else if (!extend) {
		motor->extended = false;
	}
	motor->recover = false;

	/* Userspace can issue the next command as soon as it sees completion. */
	if (started) {
		if (extend)
			guacamole_popup_report_key(motor, ret ? KEY_F16 : KEY_F17);
		else
			guacamole_popup_report_key(motor, ret ? KEY_F19 : KEY_F20);
	}
	mutex_unlock(&motor->calibration_lock);

	if (ret)
		dev_warn(motor->dev, "camera motion stopped: %d\n", ret);
}

static void guacamole_popup_unblock(struct guacamole_popup *motor)
{
	mutex_lock(&motor->calibration_lock);
	WRITE_ONCE(motor->blocked, false);
	if (motor->extended && !motor->moving && motor->calibration[POPUP_TRAVEL] &&
	    !atomic_read(&motor->hardware_fault))
		queue_delayed_work(system_freezable_power_efficient_wq,
				   &motor->push_down_work,
				   msecs_to_jiffies(GUACAMOLE_POPUP_PUSH_POLL_MS));
	mutex_unlock(&motor->calibration_lock);
}

static int guacamole_popup_quiesce(struct guacamole_popup *motor, bool suspending)
{
	bool moving;
	int ret;

	mutex_lock(&motor->calibration_lock);
	moving = motor->moving;
	if (suspending && moving) {
		mutex_unlock(&motor->calibration_lock);
		return -EBUSY;
	}
	WRITE_ONCE(motor->blocked, true);
	motor->recover = false;
	mutex_unlock(&motor->calibration_lock);
	synchronize_irq(motor->free_fall_irq);
	cancel_delayed_work_sync(&motor->free_fall_work);
	cancel_delayed_work_sync(&motor->push_down_work);
	atomic_set(&motor->free_fall_edges, 0);
	if (moving)
		guacamole_popup_request_stop(motor, -ECANCELED);
	cancel_work_sync(&motor->move_work);
	hrtimer_cancel(&motor->watchdog);
	cancel_work_sync(&motor->cutoff_work);

	mutex_lock(&motor->calibration_lock);
	motor->moving = false;
	mutex_unlock(&motor->calibration_lock);

	ret = guacamole_popup_stop_hardware(motor);
	if (ret && suspending)
		guacamole_popup_unblock(motor);
	return ret;
}

static void guacamole_popup_stop_all(void *data)
{
	guacamole_popup_quiesce(data, false);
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

	for (i = 0; i < POPUP_SENSITIVITY; i++) {
		char *field = strsep(&cursor, ",");

		if (!field || kstrtou16(field, 10, &cal[i]))
			return -EINVAL;
		if (i < POPUP_TRAVEL && cal[i] > GUACAMOLE_POPUP_HALL_MAX)
			return -EINVAL;
	}

	/* The vendor driver ignores incomplete CameraHelper records. */
	if (!cursor && of_machine_is_compatible("oneplus,guacamole"))
		return -ENODATA;

	cal[POPUP_SENSITIVITY] = GUACAMOLE_POPUP_SENSITIVITY_0P034MT;
	if (cursor && kstrtou16(cursor, 10, &cal[POPUP_SENSITIVITY]))
		return -EINVAL;

	if (!cal[POPUP_DOWN_LIMIT] || !cal[POPUP_UP_LIMIT] ||
	    !cal[POPUP_TRAVEL] || cal[POPUP_SENSITIVITY] != GUACAMOLE_POPUP_SENSITIVITY_0P034MT)
		return -EINVAL;

	/* Permit an exact readback of the uncalibrated board preset. */
	if (of_machine_is_compatible("oneplus,guacamole") &&
	    guacamole_popup_is_preset(cal))
		return 0;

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
	if (ret == -ENODATA)
		return count;
	if (ret)
		return ret;

	mutex_lock(&motor->calibration_lock);
	if (motor->moving)
		ret = -EBUSY;
	else
		memcpy(motor->calibration, cal, sizeof(cal));
	mutex_unlock(&motor->calibration_lock);

	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR_RW(hall_calibration);

static ssize_t move_state_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(motor->move_state));
}
static DEVICE_ATTR_RO(move_state);

static ssize_t position_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);

	/* The vendor ABI exposes the last settled position and live hall_data. */
	guard(mutex)(&motor->calibration_lock);
	if (atomic_read(&motor->hardware_fault))
		return -EIO;

	return sysfs_emit(buf, "%u\n", motor->position);
}
static DEVICE_ATTR_RO(position);

static int guacamole_popup_parse_command(const char *buf, size_t count)
{
	/* CamX sends a digit and a NUL byte. The ROM helper sends only the digit. */
	if (!count || count > 2 || (buf[0] != '0' && buf[0] != '1'))
		return -EINVAL;
	if (count == 2 && buf[1] != '\0' && buf[1] != '\n')
		return -EINVAL;
	return buf[0] - '0';
}

static ssize_t infrared_shut_down_state_show(struct device *dev,
					     struct device_attribute *attr, char *buf)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(motor->infrared_shutdown));
}

static ssize_t infrared_shut_down_state_store(struct device *dev,
					      struct device_attribute *attr,
					      const char *buf, size_t count)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);
	int state;

	state = guacamole_popup_parse_command(buf, count);
	if (state < 0)
		return state;

	WRITE_ONCE(motor->infrared_shutdown, state);
	return count;
}
static DEVICE_ATTR_RW(infrared_shut_down_state);

/* A write to the live edge count could suppress a retraction. */
static ssize_t free_fall_irq_times_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&motor->free_fall_edges));
}
static DEVICE_ATTR_RO(free_fall_irq_times);

static ssize_t direction_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(motor->extend));
}

static ssize_t direction_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);
	int direction, ret = 0;

	direction = guacamole_popup_parse_command(buf, count);
	if (direction < 0)
		return direction;

	mutex_lock(&motor->calibration_lock);
	if (motor->blocked)
		ret = -ESHUTDOWN;
	else if (motor->moving && motor->extend != direction)
		ret = -EBUSY;
	else
		WRITE_ONCE(motor->extend, direction);
	mutex_unlock(&motor->calibration_lock);

	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR_RW(direction);

static ssize_t enable_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);
	int enable, ret = 0;

	enable = guacamole_popup_parse_command(buf, count);
	if (enable < 0)
		return enable;

	mutex_lock(&motor->calibration_lock);
	if (motor->blocked) {
		ret = -ESHUTDOWN;
	} else if (!enable) {
		if (motor->moving)
			guacamole_popup_request_stop(motor, -ECANCELED);
	} else if (!motor->calibration[POPUP_TRAVEL]) {
		ret = -ENODATA;
	} else if (atomic_read(&motor->hardware_fault)) {
		ret = -EIO;
	} else if (!motor->moving) {
		guacamole_popup_queue_motion(motor);
	}
	mutex_unlock(&motor->calibration_lock);

	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR(enable, 0220, NULL, enable_store);

static struct attribute *guacamole_popup_attrs[] = {
	&dev_attr_direction.attr,
	&dev_attr_enable.attr,
	&dev_attr_free_fall_irq_times.attr,
	&dev_attr_hall_calibration.attr,
	&dev_attr_hall_data.attr,
	&dev_attr_infrared_shut_down_state.attr,
	&dev_attr_move_state.attr,
	&dev_attr_position.attr,
	NULL,
};
ATTRIBUTE_GROUPS(guacamole_popup);

static DEFINE_MUTEX(guacamole_popup_active_lock);
static struct guacamole_popup *guacamole_popup_active;
static bool guacamole_popup_fallback_extend = true;
static u16 guacamole_popup_fallback_cal[POPUP_CALIBRATION_FIELDS] = {
	[POPUP_DOWN_LIMIT] = 170,
	[POPUP_UP_LIMIT] = 170,
	[POPUP_BRAKE_DOWN_HALL_DOWN] = 480,
	[POPUP_BRAKE_DOWN_HALL_UP] = 0,
	[POPUP_BRAKE_UP_HALL_DOWN] = 0,
	[POPUP_BRAKE_UP_HALL_UP] = 480,
	[POPUP_CLOSED_HALL_DOWN] = 500,
	[POPUP_CLOSED_HALL_UP] = 0,
	[POPUP_OPEN_HALL_DOWN] = 0,
	[POPUP_OPEN_HALL_UP] = 500,
	[POPUP_TRAVEL] = 1500,
	[POPUP_SENSITIVITY] = GUACAMOLE_POPUP_SENSITIVITY_0P034MT,
};

static void guacamole_popup_unbind_active(void *data)
{
	struct guacamole_popup *motor = data;

	scoped_guard(mutex, &guacamole_popup_active_lock) {
		if (guacamole_popup_active == motor)
			guacamole_popup_active = NULL;
	}
}

static ssize_t direction_class_show(const struct class *class,
				    const struct class_attribute *attr,
				    char *buf)
{
	guard(mutex)(&guacamole_popup_active_lock);
	if (guacamole_popup_active)
		return direction_show(guacamole_popup_active->dev,
				      &dev_attr_direction, buf);

	return sysfs_emit(buf, "%u\n", guacamole_popup_fallback_extend);
}

static ssize_t direction_class_store(const struct class *class,
				     const struct class_attribute *attr,
				     const char *buf, size_t count)
{
	int direction;

	guard(mutex)(&guacamole_popup_active_lock);
	if (guacamole_popup_active)
		return direction_store(guacamole_popup_active->dev,
				       &dev_attr_direction, buf, count);

	direction = guacamole_popup_parse_command(buf, count);
	if (direction < 0)
		return direction;

	guacamole_popup_fallback_extend = direction;
	return count;
}

static ssize_t enable_class_store(const struct class *class,
				  const struct class_attribute *attr,
				  const char *buf, size_t count)
{
	guard(mutex)(&guacamole_popup_active_lock);
	if (guacamole_popup_active)
		return enable_store(guacamole_popup_active->dev,
				    &dev_attr_enable, buf, count);

	return -ENODEV;
}

static ssize_t hall_calibration_class_show(const struct class *class,
					   const struct class_attribute *attr,
					   char *buf)
{
	unsigned int i;
	ssize_t len = 0;

	guard(mutex)(&guacamole_popup_active_lock);
	if (guacamole_popup_active)
		return hall_calibration_show(guacamole_popup_active->dev,
					     &dev_attr_hall_calibration, buf);

	if (!guacamole_popup_fallback_cal[POPUP_TRAVEL])
		return -ENODATA;

	for (i = 0; i < POPUP_CALIBRATION_FIELDS; i++)
		len += sysfs_emit_at(buf, len, "%u%c",
				     guacamole_popup_fallback_cal[i],
				     i == POPUP_CALIBRATION_FIELDS - 1 ? '\n' : ',');

	return len;
}

static ssize_t hall_calibration_class_store(const struct class *class,
					    const struct class_attribute *attr,
					    const char *buf, size_t count)
{
	u16 cal[POPUP_CALIBRATION_FIELDS];
	int ret;

	guard(mutex)(&guacamole_popup_active_lock);
	if (guacamole_popup_active)
		return hall_calibration_store(guacamole_popup_active->dev,
					      &dev_attr_hall_calibration,
					      buf, count);

	ret = guacamole_popup_parse_calibration(buf, count, cal);
	if (ret == -ENODATA)
		return count;
	if (ret)
		return ret;

	memcpy(guacamole_popup_fallback_cal, cal, sizeof(cal));
	return count;
}

static ssize_t hall_data_class_show(const struct class *class,
				    const struct class_attribute *attr,
				    char *buf)
{
	guard(mutex)(&guacamole_popup_active_lock);
	if (guacamole_popup_active)
		return hall_data_show(guacamole_popup_active->dev,
				      &dev_attr_hall_data, buf);

	return sysfs_emit(buf, "0,0\n");
}

static ssize_t position_class_show(const struct class *class,
				   const struct class_attribute *attr,
				   char *buf)
{
	guard(mutex)(&guacamole_popup_active_lock);
	if (guacamole_popup_active)
		return position_show(guacamole_popup_active->dev,
				     &dev_attr_position, buf);

	if (of_machine_is_compatible("oneplus,guacamole"))
		return -ENODATA;

	return sysfs_emit(buf, "%u\n", POPUP_POSITION_CLOSED);
}

static struct class_attribute class_attr_direction =
	__ATTR(direction, 0644, direction_class_show, direction_class_store);
static struct class_attribute class_attr_enable =
	__ATTR(enable, 0220, NULL, enable_class_store);
static struct class_attribute class_attr_hall_calibration =
	__ATTR(hall_calibration, 0644, hall_calibration_class_show,
	       hall_calibration_class_store);
static struct class_attribute class_attr_hall_data =
	__ATTR(hall_data, 0444, hall_data_class_show, NULL);
static struct class_attribute class_attr_position =
	__ATTR(position, 0444, position_class_show, NULL);

static struct attribute *guacamole_popup_class_attrs[] = {
	&class_attr_direction.attr,
	&class_attr_enable.attr,
	&class_attr_hall_calibration.attr,
	&class_attr_hall_data.attr,
	&class_attr_position.attr,
	NULL,
};
ATTRIBUTE_GROUPS(guacamole_popup_class);

static const struct class guacamole_popup_class = {
	.name = "motor",
	.class_groups = guacamole_popup_class_groups,
};

static void guacamole_popup_unregister_class_dev(void *data)
{
	device_unregister(data);
}

static int guacamole_popup_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct guacamole_popup *motor;
	int ret;

	motor = devm_kzalloc(dev, sizeof(*motor), GFP_KERNEL);
	if (!motor)
		return -ENOMEM;

	motor->dev = dev;
	motor->infrared_shutdown = true;
	mutex_init(&motor->calibration_lock);
	mutex_init(&motor->hardware_lock);
	INIT_WORK(&motor->move_work, guacamole_popup_move_worker);
	INIT_WORK(&motor->cutoff_work, guacamole_popup_cutoff);
	INIT_DELAYED_WORK(&motor->free_fall_work, guacamole_popup_free_fall_worker);
	INIT_DELAYED_WORK(&motor->push_down_work, guacamole_popup_push_down_worker);
	hrtimer_setup(&motor->watchdog, guacamole_popup_watchdog, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	motor->extend = true;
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

	motor->step_pins = pinctrl_lookup_state(motor->pinctrl, "step");
	if (IS_ERR(motor->step_pins))
		return dev_err_probe(dev, PTR_ERR(motor->step_pins), "missing STEP pins\n");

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

	motor->input = devm_input_allocate_device(dev);
	if (!motor->input)
		return -ENOMEM;
	motor->input->name = "motor";
	motor->input->id.bustype = BUS_I2C;
	input_set_capability(motor->input, EV_KEY, KEY_F14);
	input_set_capability(motor->input, EV_KEY, KEY_F15);
	input_set_capability(motor->input, EV_KEY, KEY_F16);
	input_set_capability(motor->input, EV_KEY, KEY_F17);
	input_set_capability(motor->input, EV_KEY, KEY_F18);
	input_set_capability(motor->input, EV_KEY, KEY_F19);
	input_set_capability(motor->input, EV_KEY, KEY_F20);
	ret = input_register_device(motor->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register motor input device\n");

	motor->free_fall_irq = platform_get_irq(pdev, 0);
	if (motor->free_fall_irq < 0)
		return motor->free_fall_irq;
	ret = devm_request_irq(dev, motor->free_fall_irq, guacamole_popup_free_fall_irq, 0,
			       dev_name(dev), motor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request free-fall IRQ\n");

	ret = devm_add_action_or_reset(dev, guacamole_popup_stop_all, motor);
	if (ret)
		return ret;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize wakeup\n");

	platform_set_drvdata(pdev, motor);

	scoped_guard(mutex, &guacamole_popup_active_lock) {
		int down, up;

		mutex_lock(&motor->calibration_lock);
		memcpy(motor->calibration, guacamole_popup_fallback_cal,
		       sizeof(motor->calibration));
		ret = guacamole_popup_read_halls(motor, &down, &up);
		if (ret) {
			motor->position = POPUP_POSITION_BETWEEN;
			dev_warn(dev, "cannot determine initial camera position: %d\n", ret);
		} else {
			motor->position = guacamole_popup_get_position(motor->calibration,
								       down, up);
		}
		WRITE_ONCE(motor->extend, guacamole_popup_fallback_extend);
		mutex_unlock(&motor->calibration_lock);
		guacamole_popup_active = motor;
	}
	ret = devm_add_action_or_reset(dev, guacamole_popup_unbind_active, motor);
	if (ret)
		return ret;

	motor->class_dev = device_create_with_groups(&guacamole_popup_class, dev,
						     MKDEV(0, 0), motor,
						     guacamole_popup_groups,
						     "motor");
	if (IS_ERR(motor->class_dev))
		return dev_err_probe(dev, PTR_ERR(motor->class_dev),
				     "failed to register motor class device\n");

	ret = devm_add_action_or_reset(dev, guacamole_popup_unregister_class_dev,
				       motor->class_dev);
	if (ret)
		return ret;

	return 0;
}

static void guacamole_popup_shutdown(struct platform_device *pdev)
{
	struct guacamole_popup *motor = platform_get_drvdata(pdev);

	if (guacamole_popup_quiesce(motor, false))
		return;

	mutex_lock(&motor->calibration_lock);
	if (motor->calibration[POPUP_TRAVEL] &&
	    !atomic_read(&motor->hardware_fault)) {
		WRITE_ONCE(motor->extend, false);
		guacamole_popup_queue_motion(motor);
	}
	mutex_unlock(&motor->calibration_lock);

	flush_work(&motor->move_work);
}

static int guacamole_popup_suspend(struct device *dev)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);
	int ret;

	ret = guacamole_popup_quiesce(motor, true);
	if (ret)
		return ret;

	if (device_may_wakeup(dev)) {
		WRITE_ONCE(motor->wake_armed, true);
		ret = enable_irq_wake(motor->free_fall_irq);
		if (ret) {
			WRITE_ONCE(motor->wake_armed, false);
			synchronize_irq(motor->free_fall_irq);
			atomic_set(&motor->free_fall_edges, 0);
			guacamole_popup_unblock(motor);
			return ret;
		}
	}

	return 0;
}

static int guacamole_popup_resume(struct device *dev)
{
	struct guacamole_popup *motor = dev_get_drvdata(dev);
	bool wake_pending = false;

	if (READ_ONCE(motor->wake_armed)) {
		int ret;

		ret = disable_irq_wake(motor->free_fall_irq);
		if (ret)
			dev_err(dev, "failed to disable free-fall IRQ wake: %d\n", ret);
		WRITE_ONCE(motor->wake_armed, false);
		synchronize_irq(motor->free_fall_irq);
		wake_pending = atomic_read(&motor->free_fall_edges) > 0;
	}

	guacamole_popup_unblock(motor);
	if (wake_pending)
		queue_delayed_work(system_highpri_wq, &motor->free_fall_work,
				   msecs_to_jiffies(1));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(guacamole_popup_pm_ops, guacamole_popup_suspend,
			       guacamole_popup_resume);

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
		.pm = pm_sleep_ptr(&guacamole_popup_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
static int __init guacamole_popup_init(void)
{
	int ret;

	if (of_machine_is_compatible("oneplus,guacamole"))
		memcpy(guacamole_popup_fallback_cal, guacamole_popup_defaults,
		       sizeof(guacamole_popup_defaults));

	ret = class_register(&guacamole_popup_class);
	if (ret)
		return ret;

	ret = platform_driver_register(&guacamole_popup_driver);
	if (ret)
		class_unregister(&guacamole_popup_class);

	return ret;
}
module_init(guacamole_popup_init);

static void __exit guacamole_popup_exit(void)
{
	platform_driver_unregister(&guacamole_popup_driver);
	class_unregister(&guacamole_popup_class);
}
module_exit(guacamole_popup_exit);

MODULE_DESCRIPTION("OnePlus 7 Pro pop-up camera motor and Hall feedback");
MODULE_LICENSE("GPL");
