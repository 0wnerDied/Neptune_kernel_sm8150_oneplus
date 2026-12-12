// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PM8150B linear resonant actuator
 *
 * Based on the register definitions and force feedback ABI in qti-haptics.
 * Copyright (c) 2018-2021, The Linux Foundation. All rights reserved.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <linux/oneplus/sm8150.h>

#define HAP_STATUS		0x0a
#define HAP_STATUS_SHORT	BIT(3)
#define HAP_RESONANCE		0x0b
#define HAP_ENABLE		0x46
#define HAP_BRAKE_ENABLE	0x48
#define HAP_BRIDGE		0x4a
#define HAP_AUTO_RES		0x4b
#define HAP_ACTUATOR		0x4c
#define HAP_SHAPE		0x4d
#define HAP_SOURCE		0x4e
#define HAP_SOURCE_MASK		GENMASK(5, 4)
#define HAP_SOURCE_BUFFER	BIT(4)
#define HAP_RESONANCE_CFG	0x4f
#define HAP_VMAX		0x51
#define HAP_VMAX_MASK		GENMASK(5, 1)
#define HAP_ILIM		0x52
#define HAP_RATE		0x54
#define HAP_CLEAR_SHORT		0x59
#define HAP_ZERO_CROSSING	0x5a
#define HAP_BRAKE		0x5c
#define HAP_REPEAT		0x5e
#define HAP_SAMPLES		0x60
#define HAP_PLAY		0x70

#define HAP_SLOT_COUNT		32
#define HAP_MAX_SAMPLES		8
#define HAP_VMAX_STEP_UV	116000
#define HAP_MAX_VOLTAGE_UV	(31 * HAP_VMAX_STEP_UV)
#define HAP_RATE_STEP_US	5
#define HAP_MAX_PERIOD_US	(4095 * HAP_RATE_STEP_US)
#define HAP_GAIN_MAX		0x7fff
#define HAP_SHORT_LIMIT		5

struct hap_pattern {
	u8 samples[HAP_MAX_SAMPLES];
	u8 brake;
	u8 repeat;
	u32 period;
	u32 voltage;
	u32 length;
	u32 brake_time;
};

struct hap_effect {
	const struct hap_pattern *pattern;
	u32 length;
	u32 voltage;
};

struct pm8150b_haptics {
	struct device *dev;
	struct regulator *supply;
	struct regmap *map;
	u32 base;
	u32 nominal_period;
	u32 voltage;
	u32 rated_voltage;
	struct hap_pattern patterns[HAP_SLOT_COUNT];
	struct proc_dir_entry *test;
	struct proc_dir_entry *frequency;

	/* FF playback and gain callbacks run with input event_lock held. */
	spinlock_t lock;
	struct hap_effect slots[HAP_SLOT_COUNT];
	unsigned int generation;
	unsigned int timer_generation;
	int requested;
	u16 gain;
	bool blocked;
	bool fault;
	struct work_struct work;
	struct hrtimer timer;

	/* Serialize sleepable PMIC access with IRQ threads and teardown. */
	struct mutex io_lock;
	struct hap_effect active;
	unsigned int playing;
	ktime_t deadline;
	ktime_t last_short;
	unsigned int shorts;
	bool powered;
	bool testing;
};

static int hap_read_drive(struct fwnode_handle *node, u32 *period, u32 *voltage)
{
	int ret;

	ret = fwnode_property_read_u32(node, "qcom,lra-period-us", period);
	if (ret)
		return ret;
	ret = fwnode_property_read_u32(node, "qcom,vmax-microvolt", voltage);
	if (ret)
		return ret;

	if (*period < HAP_RATE_STEP_US || *period > HAP_MAX_PERIOD_US ||
	    *voltage < HAP_VMAX_STEP_UV || *voltage > HAP_MAX_VOLTAGE_UV)
		return -ERANGE;

	return 0;
}

static int hap_read_pattern(struct pm8150b_haptics *hap, struct fwnode_handle *node)
{
	struct hap_pattern *p;
	u32 id, repeat = 1;
	u8 brake[4];
	int count, ret, i;

	ret = fwnode_property_read_u32(node, "reg", &id);
	if (ret || id >= ARRAY_SIZE(hap->patterns))
		return -EINVAL;
	p = &hap->patterns[id];
	if (p->length)
		return -EEXIST;

	ret = hap_read_drive(node, &p->period, &p->voltage);
	if (ret)
		return ret;
	count = fwnode_property_count_u8(node, "qcom,waveform");
	if (count < 1 || count > HAP_MAX_SAMPLES)
		return -EINVAL;
	ret = fwnode_property_read_u8_array(node, "qcom,waveform", p->samples, count);
	if (ret)
		return ret;

	if (fwnode_property_present(node, "qcom,waveform-repeat")) {
		ret = fwnode_property_read_u32(node, "qcom,waveform-repeat", &repeat);
		if (ret || !is_power_of_2(repeat) || repeat > 128)
			return -EINVAL;
	}
	p->repeat = ilog2(repeat);
	p->length = count * p->period * repeat;
	if (!fwnode_property_present(node, "qcom,brake-pattern"))
		return 0;

	ret = fwnode_property_read_u8_array(node, "qcom,brake-pattern", brake, sizeof(brake));
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(brake); i++) {
		if (brake[i] > 3)
			return -EINVAL;
		p->brake |= brake[i] << (2 * i);
		if (brake[i])
			p->brake_time = (i + 1) * p->period;
	}
	return 0;
}

static int hap_read_resonance(struct pm8150b_haptics *hap, u32 *ticks)
{
	u8 raw[2];
	int ret;

	ret = regmap_bulk_read(hap->map, hap->base + HAP_RESONANCE, raw, sizeof(raw));
	if (ret)
		return ret;

	*ticks = raw[0] | ((raw[1] & 0xf0) << 4);
	return *ticks ? 0 : -ENODATA;
}

static int hap_hw_init(struct pm8150b_haptics *hap)
{
	struct regmap *map = hap->map;
	u32 base = hap->base;
	int ret;

	ret = regmap_write(map, base + HAP_ACTUATOR, 0);
	if (ret)
		return ret;
	ret = regmap_write(map, base + HAP_ILIM, BIT(1));
	if (ret)
		return ret;

	/* Enable both current limits, DAC, bridge and internal PWM. */
	ret = regmap_write(map, base + HAP_BRIDGE, GENMASK(7, 2) | BIT(0));
	if (ret)
		return ret;
	ret = regmap_update_bits(map, base + HAP_ZERO_CROSSING, GENMASK(2, 0), 3);
	if (ret)
		return ret;
	ret = regmap_write(map, base + HAP_SHAPE, 0);
	if (ret)
		return ret;

	/* Quarter-wave drive with end-of-pattern calibration. */
	ret = regmap_update_bits(map, base + HAP_RESONANCE_CFG,
				 BIT(7) | BIT(3) | GENMASK(2, 0), BIT(7) | BIT(3) | 2);
	if (ret)
		return ret;

	return regmap_write(map, base + HAP_AUTO_RES,
			    BIT(7) | BIT(6) | BIT(5) | BIT(3) | 4);
}

static int hap_set_voltage(struct pm8150b_haptics *hap, u32 voltage, u16 gain)
{
	u32 uv = hap->testing ? hap->rated_voltage : voltage;

	uv = mult_frac(uv, gain, HAP_GAIN_MAX);
	return regmap_update_bits(hap->map, hap->base + HAP_VMAX, HAP_VMAX_MASK,
				  FIELD_PREP(HAP_VMAX_MASK, uv / HAP_VMAX_STEP_UV));
}

static int hap_start(struct pm8150b_haptics *hap, struct hap_effect *effect, u16 gain)
{
	const struct hap_pattern *p = effect->pattern;
	struct regmap *map = hap->map;
	u32 base = hap->base;
	u32 ticks;
	u8 rate[2];
	int ret;

	if (!hap->powered && hap->supply) {
		ret = regulator_enable(hap->supply);
		if (ret)
			return ret;
	}
	hap->powered = true;

	ret = hap_set_voltage(hap, effect->voltage, gain);
	if (ret)
		return ret;

	/* Keep measured resonance for sustained output and nominal fallback. */
	if (p)
		ticks = p->period / HAP_RATE_STEP_US;
	else if (hap_read_resonance(hap, &ticks))
		ticks = hap->nominal_period / HAP_RATE_STEP_US;
	rate[0] = ticks;
	rate[1] = ticks >> 8;
	ret = regmap_bulk_write(map, base + HAP_RATE, rate, sizeof(rate));
	if (ret)
		return ret;
	ret = regmap_update_bits(map, base + HAP_AUTO_RES, BIT(7), p ? 0 : BIT(7));
	if (ret)
		return ret;
	ret = regmap_update_bits(map, base + HAP_BRAKE_ENABLE, BIT(0), p && p->brake);
	if (ret)
		return ret;
	if (p) {
		ret = regmap_write(map, base + HAP_BRAKE, p->brake);
		if (ret)
			return ret;
		ret = regmap_bulk_write(map, base + HAP_SAMPLES, p->samples, sizeof(p->samples));
		if (ret)
			return ret;
		ret = regmap_update_bits(map, base + HAP_REPEAT, GENMASK(6, 4) | GENMASK(1, 0),
					 FIELD_PREP(GENMASK(6, 4), p->repeat));
		if (ret)
			return ret;
	}
	ret = regmap_update_bits(map, base + HAP_SOURCE, HAP_SOURCE_MASK,
				 p ? HAP_SOURCE_BUFFER : 0);
	if (ret)
		return ret;
	ret = regmap_write(map, base + HAP_ENABLE, BIT(7));
	if (ret)
		return ret;

	return regmap_write(map, base + HAP_PLAY, BIT(7));
}

static void hap_stop(struct pm8150b_haptics *hap, bool brake)
{
	const struct hap_pattern *p = hap->active.pattern;
	int ret;

	if (!hap->powered)
		return;

	ret = regmap_write(hap->map, hap->base + HAP_PLAY, 0);
	if (ret)
		dev_err_ratelimited(hap->dev, "failed to stop playback: %d\n", ret);
	if (brake && p && p->brake_time)
		fsleep(p->brake_time);
	ret = regmap_write(hap->map, hap->base + HAP_ENABLE, 0);
	if (ret)
		dev_err_ratelimited(hap->dev, "failed to disable bridge: %d\n", ret);
	if (hap->supply) {
		ret = regulator_disable(hap->supply);
		if (ret)
			dev_err_ratelimited(hap->dev, "failed to disable boost: %d\n", ret);
	}
	if (!ret)
		hap->powered = false;
	hap->active = (struct hap_effect){};
}

static enum hrtimer_restart hap_timeout(struct hrtimer *timer)
{
	struct pm8150b_haptics *hap = container_of(timer, struct pm8150b_haptics, timer);

	guard(spinlock_irqsave)(&hap->lock);
	if (hap->timer_generation == hap->generation && !hap->blocked) {
		hap->requested = -1;
		hap->generation++;
		queue_work(system_highpri_wq, &hap->work);
	}
	return HRTIMER_NORESTART;
}

static void hap_apply(struct work_struct *work)
{
	struct pm8150b_haptics *hap = container_of(work, struct pm8150b_haptics, work);
	struct hap_effect effect = {};
	unsigned int generation;
	u16 gain;
	int ret;

	guard(mutex)(&hap->io_lock);
	scoped_guard(spinlock_irqsave, &hap->lock) {
		if (hap->blocked || hap->fault)
			return;
		generation = hap->generation;
		gain = hap->gain;
		if (hap->requested >= 0)
			effect = hap->slots[hap->requested];
	}

	if (hap->active.length && hap->playing == generation && gain) {
		ret = hap_set_voltage(hap, hap->active.voltage, gain);
		if (ret)
			hap_stop(hap, false);
		return;
	}

	hrtimer_cancel(&hap->timer);
	hap_stop(hap, true);
	if (!effect.length || !effect.voltage || !gain)
		return;

	ret = hap_start(hap, &effect, gain);
	if (ret) {
		hap_stop(hap, false);
		dev_err_ratelimited(hap->dev, "playback failed: %d\n", ret);
		return;
	}

	hap->active = effect;
	hap->playing = generation;
	hap->deadline = ktime_add_us(ktime_get(), effect.length);
	scoped_guard(spinlock_irqsave, &hap->lock)
		hap->timer_generation = generation;
	hrtimer_start(&hap->timer, hap->deadline, HRTIMER_MODE_ABS);
}

static irqreturn_t hap_irq(int irq, void *data)
{
	struct pm8150b_haptics *hap = data;

	guard(mutex)(&hap->io_lock);
	if (hap->active.pattern && ktime_compare(ktime_get(), hap->deadline) >= 0) {
		hrtimer_cancel(&hap->timer);
		hap_timeout(&hap->timer);
	}

	return IRQ_HANDLED;
}

static irqreturn_t hap_short_irq(int irq, void *data)
{
	struct pm8150b_haptics *hap = data;
	ktime_t now = ktime_get();
	unsigned int status;
	int ret;

	guard(mutex)(&hap->io_lock);
	ret = regmap_read(hap->map, hap->base + HAP_STATUS, &status);
	if (!ret && !(status & HAP_STATUS_SHORT))
		return IRQ_HANDLED;

	if (ktime_ms_delta(now, hap->last_short) > MSEC_PER_SEC)
		hap->shorts = 0;
	hap->last_short = now;
	hap->shorts++;
	scoped_guard(spinlock_irqsave, &hap->lock) {
		hap->requested = -1;
		hap->generation++;
		if (ret || hap->shorts >= HAP_SHORT_LIMIT)
			hap->fault = true;
	}
	hrtimer_cancel(&hap->timer);
	hap_stop(hap, false);
	regmap_write(hap->map, hap->base + HAP_CLEAR_SHORT, BIT(0));
	dev_err_ratelimited(hap->dev, "haptics short circuit, output stopped\n");

	return IRQ_HANDLED;
}

static int hap_upload(struct input_dev *input, struct ff_effect *effect, struct ff_effect *old)
{
	struct pm8150b_haptics *hap = input_get_drvdata(input);
	struct ff_periodic_effect *periodic = &effect->u.periodic;
	struct hap_effect slot = {};
	const struct hap_pattern *p;
	s16 params[3];
	u32 level, duration;

	switch (effect->type) {
	case FF_CONSTANT:
		level = min_t(u32, abs((int)effect->u.constant.level), HAP_GAIN_MAX);
		slot.voltage = mult_frac(hap->voltage, level, HAP_GAIN_MAX);
		slot.length = effect->replay.length * USEC_PER_MSEC;
		break;
	case FF_RUMBLE:
		level = max(effect->u.rumble.strong_magnitude, effect->u.rumble.weak_magnitude);
		slot.voltage = mult_frac(hap->voltage, level, U16_MAX);
		slot.length = effect->replay.length * USEC_PER_MSEC;
		break;
	case FF_PERIODIC:
		if (periodic->waveform != FF_CUSTOM || periodic->custom_len < ARRAY_SIZE(params))
			return -EINVAL;
		if (copy_from_user(params, periodic->custom_data, sizeof(params)))
			return -EFAULT;
		if (params[0] < 0 || params[0] >= ARRAY_SIZE(hap->patterns))
			return -EINVAL;

		p = &hap->patterns[params[0]];
		if (!p->length)
			return -EINVAL;
		level = min_t(u32, abs((int)periodic->magnitude), HAP_GAIN_MAX);
		slot.voltage = mult_frac(p->voltage, level, HAP_GAIN_MAX);
		slot.pattern = p;
		slot.length = p->length;
		duration = p->length + p->brake_time;
		params[1] = duration / USEC_PER_SEC;
		params[2] = duration % USEC_PER_SEC / USEC_PER_MSEC;
		if (copy_to_user(periodic->custom_data, params, sizeof(params)))
			return -EFAULT;
		break;
	default:
		return -EINVAL;
	}

	guard(spinlock_irqsave)(&hap->lock);
	hap->slots[effect->id] = slot;
	return 0;
}

static int hap_playback(struct input_dev *input, int id, int value)
{
	struct pm8150b_haptics *hap = input_get_drvdata(input);

	guard(spinlock_irqsave)(&hap->lock);
	if (hap->blocked || hap->fault)
		return -EIO;
	if (!value && id != hap->requested)
		return 0;
	hap->requested = value ? id : -1;
	hap->generation++;
	queue_work(system_highpri_wq, &hap->work);
	return 0;
}

static void hap_gain(struct input_dev *input, u16 gain)
{
	struct pm8150b_haptics *hap = input_get_drvdata(input);

	guard(spinlock_irqsave)(&hap->lock);
	hap->gain = min_t(u16, gain, HAP_GAIN_MAX);
	if (!hap->blocked && !hap->fault && hap->requested >= 0) {
		if (!hap->gain) {
			hap->requested = -1;
			hap->generation++;
		}
		queue_work(system_highpri_wq, &hap->work);
	}
}

static int hap_frequency_show(struct seq_file *m, void *v)
{
	struct pm8150b_haptics *hap = m->private;
	u32 ticks;
	int ret;

	guard(mutex)(&hap->io_lock);
	ret = hap_read_resonance(hap, &ticks);
	if (ret)
		return ret;
	seq_printf(m, "%u", 200000 / ticks);
	return 0;
}

static ssize_t hap_test_write(struct file *file, const char __user *buf,
			      size_t len, loff_t *pos)
{
	struct pm8150b_haptics *hap = pde_data(file_inode(file));
	bool value;
	int ret;

	ret = kstrtobool_from_user(buf, len, &value);
	if (ret)
		return ret;

	guard(mutex)(&hap->io_lock);
	hap->testing = value;
	return len;
}

static const struct proc_ops hap_test_ops = {
	.proc_write = hap_test_write,
};

static void hap_remove_proc(void *data)
{
	struct pm8150b_haptics *hap = data;

	proc_remove(hap->test);
	proc_remove(hap->frequency);
}

static void hap_quiesce(void *data)
{
	struct pm8150b_haptics *hap = data;

	scoped_guard(spinlock_irqsave, &hap->lock) {
		hap->blocked = true;
		hap->requested = -1;
		hap->generation++;
	}
	cancel_work_sync(&hap->work);
	hrtimer_cancel(&hap->timer);
	guard(mutex)(&hap->io_lock);
	hap_stop(hap, false);
}

static int hap_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pm8150b_haptics *hap;
	struct input_dev *input;
	int irq, ret;

	hap = devm_kzalloc(dev, sizeof(*hap), GFP_KERNEL);
	if (!hap)
		return -ENOMEM;

	hap->dev = dev;
	hap->requested = -1;
	hap->gain = HAP_GAIN_MAX;
	hap->map = dev_get_regmap(dev->parent, NULL);
	if (!hap->map)
		return -ENODEV;

	if (device_property_present(dev, "vdd-supply")) {
		hap->supply = devm_regulator_get(dev, "vdd");
		if (IS_ERR(hap->supply))
			return dev_err_probe(dev, PTR_ERR(hap->supply), "missing boost supply\n");
	}

	ret = device_property_read_u32(dev, "reg", &hap->base);
	if (ret)
		return ret;
	ret = hap_read_drive(dev_fwnode(dev), &hap->nominal_period, &hap->voltage);
	if (ret)
		return ret;
	ret = device_property_read_u32(dev, "qcom,motor-vmax-microvolt", &hap->rated_voltage);
	if (ret || hap->rated_voltage < HAP_VMAX_STEP_UV || hap->rated_voltage > hap->voltage)
		return -EINVAL;

	device_for_each_child_node_scoped(dev, node) {
		ret = hap_read_pattern(hap, node);
		if (ret)
			return dev_err_probe(dev, ret, "invalid waveform %pfw\n", node);
	}

	spin_lock_init(&hap->lock);
	mutex_init(&hap->io_lock);
	INIT_WORK(&hap->work, hap_apply);
	hrtimer_setup(&hap->timer, hap_timeout, CLOCK_MONOTONIC, HRTIMER_MODE_ABS);
	platform_set_drvdata(pdev, hap);
	ret = devm_add_action_or_reset(dev, hap_quiesce, hap);
	if (ret)
		return ret;

	ret = hap_hw_init(hap);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize LRA\n");

	irq = platform_get_irq_byname(pdev, "short-circuit");
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(dev, irq, NULL, hap_short_irq,
					IRQF_ONESHOT, "haptics-short", hap);
	if (ret)
		return ret;
	irq = platform_get_irq_byname(pdev, "play");
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(dev, irq, NULL, hap_irq,
					IRQF_ONESHOT, "haptics-play", hap);
	if (ret)
		return ret;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	input->name = "qti-haptics";
	if (!oneplus_op7_pro_machine())
		input->id.bustype = BUS_HOST;
	input_set_drvdata(input, hap);
	input_set_capability(input, EV_FF, FF_CONSTANT);
	input_set_capability(input, EV_FF, FF_GAIN);
	input_set_capability(input, EV_FF, FF_RUMBLE);
	input_set_capability(input, EV_FF, FF_PERIODIC);
	input_set_capability(input, EV_FF, FF_CUSTOM);
	ret = input_ff_create(input, ARRAY_SIZE(hap->slots));
	if (ret)
		return ret;
	input->ff->upload = hap_upload;
	input->ff->playback = hap_playback;
	input->ff->set_gain = hap_gain;
	ret = input_register_device(input);
	if (ret || !IS_ENABLED(CONFIG_PROC_FS))
		return ret;

	hap->test = proc_create_data("qti_haptic", 0200, NULL, &hap_test_ops, hap);
	hap->frequency = proc_create_single_data("qti_haptic_rf", 0444, NULL,
						 hap_frequency_show, hap);
	return devm_add_action_or_reset(dev, hap_remove_proc, hap);
}

static void hap_shutdown(struct platform_device *pdev)
{
	hap_quiesce(platform_get_drvdata(pdev));
}

static int hap_suspend(struct device *dev)
{
	hap_quiesce(dev_get_drvdata(dev));
	return 0;
}

static int hap_resume(struct device *dev)
{
	struct pm8150b_haptics *hap = dev_get_drvdata(dev);

	guard(spinlock_irqsave)(&hap->lock);
	hap->blocked = false;
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(hap_pm_ops, hap_suspend, hap_resume);

static const struct of_device_id hap_match[] = {
	{ .compatible = "qcom,pm8150b-haptics" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, hap_match);

static struct platform_driver hap_driver = {
	.probe = hap_probe,
	.shutdown = hap_shutdown,
	.driver = {
		.name = "pm8150b-haptics",
		.of_match_table = hap_match,
		.pm = pm_sleep_ptr(&hap_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_platform_driver(hap_driver);

MODULE_DESCRIPTION("Qualcomm PM8150B LRA haptics");
MODULE_LICENSE("GPL");
