// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm WCN3990 power control for the OnePlus SM8150 Android HAL. */
#include <linux/btqca_wcn3990_power.h>
#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rcupdate.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#define BT_CMD_PWR_CTRL		0xbfad
#define BT_CMD_CHIPSET_VERS	0xbfae
#define BT_CMD_CHECK_SW_CTRL	0xbfb0
#define BT_CMD_GETVAL_POWER_SRCS	0xbfb1

enum qca_btpower_request {
	BT_POWER_OFF,
	BT_POWER_ON,
	BT_POWER_RETENTION,
};

enum qca_btpower_source {
	BT_SW_CTRL_GPIO = 1,
	BT_VDD_PA_LDO = 8,
	BT_VDD_CORE_LDO = 9,
	BT_VDD_LDO = 11,
	BT_POWER_SOURCE_COUNT = 14,
};

#define BT_POWER_SOURCE_UNAVAILABLE	(-2)
#define BT_POWER_SOURCE_INACTIVE	(-1)
#define QCA_BTPOWER_VDD_CX_MX_UV	752000

/* The OnePlus 7 power driver enables and releases rails in this order. */
static const struct {
	const char *supply;
	int voltage;
	enum qca_btpower_source source;
} qca_btpower_supplies[] = {
	{ "vdd-core", 1800000, BT_VDD_CORE_LDO },
	{ "vdd-pa", 1304000, BT_VDD_PA_LDO },
	{ "vdd-ldo", 3312000, BT_VDD_LDO },
};

struct qca_btpower_rail {
	struct regulator *regulator;
	bool voltage_set;
	bool mode_set;
	bool enabled;
};

struct qca_btpower {
	struct miscdevice misc;
	struct device_node *of_node;
	struct kref ref;
	struct mutex lock;
	struct gpio_desc *sw_ctrl;
	struct qca_btpower_rail vdd_cx_mx;
	struct qca_btpower_rail rails[ARRAY_SIZE(qca_btpower_supplies)];
	s32 initial[BT_POWER_SOURCE_COUNT];
	u32 chipset_version;
	bool present;
	bool powered;
};

#define QCA_WCN3990_HPM_SLOTS		8
#define QCA_WCN3990_HPM_HOLDERS		4

struct qca_wcn3990_hpm_slot {
	struct regulator *holders[QCA_WCN3990_HPM_HOLDERS];
	unsigned int count;
};

static DEFINE_MUTEX(wcn3990_hpm_lock);
static struct qca_wcn3990_hpm_slot wcn3990_hpm_slots[QCA_WCN3990_HPM_SLOTS];
static struct qca_btpower *wcn3990_singleton;

int qca_wcn3990_rail_hpm_get(struct regulator *reg)
{
	struct qca_wcn3990_hpm_slot *slot = NULL;
	struct qca_wcn3990_hpm_slot *free_slot = NULL;
	unsigned int i, j;
	int ret;

	if (!reg)
		return 0;

	guard(mutex)(&wcn3990_hpm_lock);

	for (i = 0; i < ARRAY_SIZE(wcn3990_hpm_slots); i++) {
		struct qca_wcn3990_hpm_slot *cur = &wcn3990_hpm_slots[i];

		if (!cur->count) {
			if (!free_slot)
				free_slot = cur;
			continue;
		}

		for (j = 0; j < cur->count; j++) {
			if (cur->holders[j] == reg)
				return 0;
		}

		if (!slot && regulator_is_equal(cur->holders[0], reg))
			slot = cur;
	}

	if (!slot) {
		slot = free_slot;
		if (!slot)
			return -ENOSPC;
	}

	if (slot->count >= ARRAY_SIZE(slot->holders))
		return -ENOSPC;

	if (!slot->count) {
		ret = regulator_set_mode(reg, REGULATOR_MODE_NORMAL);
		if (ret)
			return ret;
	}

	slot->holders[slot->count++] = reg;
	return 0;
}
EXPORT_SYMBOL_GPL(qca_wcn3990_rail_hpm_get);

int qca_wcn3990_rail_hpm_put(struct regulator *reg)
{
	unsigned int i, j;
	int ret;

	if (!reg)
		return 0;

	guard(mutex)(&wcn3990_hpm_lock);

	for (i = 0; i < ARRAY_SIZE(wcn3990_hpm_slots); i++) {
		struct qca_wcn3990_hpm_slot *slot = &wcn3990_hpm_slots[i];

		for (j = 0; j < slot->count; j++) {
			if (slot->holders[j] != reg)
				continue;

			if (slot->count == 1) {
				ret = regulator_set_mode(reg, REGULATOR_MODE_IDLE);
				if (ret)
					return ret;
				slot->holders[0] = NULL;
				slot->count = 0;
				return 0;
			}

			slot->holders[j] = slot->holders[--slot->count];
			slot->holders[slot->count] = NULL;
			return 0;
		}
	}

	return 0;
}
EXPORT_SYMBOL_GPL(qca_wcn3990_rail_hpm_put);

bool qca_wcn3990_is_powered(struct device_node *np)
{
	struct qca_btpower *power;

	if (!np)
		return false;

	guard(rcu)();
	power = smp_load_acquire(&wcn3990_singleton);
	if (!power || power->of_node != np)
		return false;

	return READ_ONCE(power->powered);
}
EXPORT_SYMBOL_GPL(qca_wcn3990_is_powered);

static int qca_btpower_disable_rail(struct qca_btpower_rail *rail, int voltage)
{
	int first_error = 0;
	int ret;

	if (!rail->regulator)
		return 0;

	if (rail->mode_set) {
		ret = qca_wcn3990_rail_hpm_put(rail->regulator);
		if (!ret)
			rail->mode_set = false;
		else if (!first_error)
			first_error = ret;
	}
	if (rail->enabled) {
		ret = regulator_disable(rail->regulator);
		if (!ret)
			rail->enabled = false;
		else if (!first_error)
			first_error = ret;
	}
	if (!rail->enabled && rail->voltage_set) {
		ret = regulator_set_voltage(rail->regulator, 0, voltage);
		if (!ret)
			rail->voltage_set = false;
		else if (!first_error)
			first_error = ret;
	}
	return first_error;
}

static int qca_btpower_disable(struct qca_btpower *power)
{
	int first_error = 0;
	unsigned int i;
	int ret;

	WRITE_ONCE(power->powered, false);
	for (i = 0; i < ARRAY_SIZE(power->rails); i++) {
		ret = qca_btpower_disable_rail(&power->rails[i],
					       qca_btpower_supplies[i].voltage);
		if (ret && !first_error)
			first_error = ret;
	}
	ret = qca_btpower_disable_rail(&power->vdd_cx_mx,
				       QCA_BTPOWER_VDD_CX_MX_UV);
	if (ret && !first_error)
		first_error = ret;
	return first_error;
}

static int qca_btpower_enable_rail(struct qca_btpower_rail *rail, int voltage)
{
	int ret;

	if (!rail->regulator || rail->enabled)
		return 0;

	ret = regulator_set_voltage(rail->regulator, voltage, voltage);
	if (ret)
		return ret;
	rail->voltage_set = true;

	ret = qca_wcn3990_rail_hpm_get(rail->regulator);
	if (ret)
		return ret;
	rail->mode_set = true;

	ret = regulator_enable(rail->regulator);
	if (ret)
		return ret;
	rail->enabled = true;
	return 0;
}

static int qca_btpower_enable(struct qca_btpower *power)
{
	unsigned int i;
	int ret, rollback;

	ret = qca_btpower_enable_rail(&power->vdd_cx_mx,
				      QCA_BTPOWER_VDD_CX_MX_UV);
	if (ret)
		goto disable;

	for (i = 0; i < ARRAY_SIZE(power->rails); i++) {
		struct qca_btpower_rail *rail = &power->rails[i];
		int voltage = qca_btpower_supplies[i].voltage;
		enum qca_btpower_source source = qca_btpower_supplies[i].source;

		if (rail->enabled)
			continue;

		power->initial[source] = BT_POWER_SOURCE_INACTIVE;
		ret = qca_btpower_enable_rail(rail, voltage);
		if (ret)
			goto disable;
		power->initial[source] = regulator_get_voltage(rail->regulator);
	}
	WRITE_ONCE(power->powered, true);
	return 0;

disable:
	rollback = qca_btpower_disable(power);
	if (rollback)
		dev_warn(power->misc.parent, "power rollback failed: %pe\n", ERR_PTR(rollback));
	return ret;
}

/* Leave the shared WCN3990 pad untouched until the HAL samples it. */
static int qca_btpower_read_sw_ctrl(struct qca_btpower *power, bool set_input)
{
	struct gpio_desc *gpio = power->sw_ctrl;
	int ret;

	lockdep_assert_held(&power->lock);
	if (!gpio) {
		gpio = devm_gpiod_get(power->misc.parent, "sw-ctrl", GPIOD_ASIS);
		if (IS_ERR(gpio))
			return PTR_ERR(gpio);
		power->sw_ctrl = gpio;
	}

	if (set_input) {
		ret = gpiod_direction_input(gpio);
		if (ret)
			return ret;
	}

	return gpiod_get_raw_value_cansleep(gpio);
}

static void qca_btpower_read_sources(struct qca_btpower *power, s32 *values)
{
	s32 *live = values + BT_POWER_SOURCE_COUNT;
	unsigned int i;

	memcpy(values, power->initial, sizeof(power->initial));
	for (i = 0; i < BT_POWER_SOURCE_COUNT; i++)
		live[i] = BT_POWER_SOURCE_UNAVAILABLE;

	live[BT_SW_CTRL_GPIO] = qca_btpower_read_sw_ctrl(power, false);
	if (live[BT_SW_CTRL_GPIO] < 0)
		live[BT_SW_CTRL_GPIO] = BT_POWER_SOURCE_UNAVAILABLE;
	for (i = 0; i < ARRAY_SIZE(power->rails); i++) {
		struct qca_btpower_rail *rail = &power->rails[i];
		enum qca_btpower_source source = qca_btpower_supplies[i].source;

		live[source] = BT_POWER_SOURCE_INACTIVE;
		if (rail->enabled && regulator_is_enabled(rail->regulator) > 0)
			live[source] = regulator_get_voltage(rail->regulator);
	}
	dev_dbg(power->misc.parent, "chipset %#x power sources queried\n", power->chipset_version);
}

static long qca_btpower_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct qca_btpower *power = file->private_data;
	s32 values[2 * BT_POWER_SOURCE_COUNT];
	int level;

	scoped_guard(mutex, &power->lock) {
		if (!power->present)
			return -ENODEV;

		switch (cmd) {
		case BT_CMD_PWR_CTRL:
			switch (arg) {
			case BT_POWER_OFF:
				return qca_btpower_disable(power);
			case BT_POWER_ON:
			case BT_POWER_RETENTION:
				/* WCN3990 retains the same regulator votes. */
				return qca_btpower_enable(power);
			default:
				return -EINVAL;
			}
		case BT_CMD_CHIPSET_VERS:
			power->chipset_version = arg;
			return 0;
		case BT_CMD_CHECK_SW_CTRL:
			level = qca_btpower_read_sw_ctrl(power, true);
			power->initial[BT_SW_CTRL_GPIO] =
				level < 0 ? BT_POWER_SOURCE_INACTIVE : level;
			return level < 0 ? level : 0;
		case BT_CMD_GETVAL_POWER_SRCS:
			qca_btpower_read_sources(power, values);
			break;
		default:
			return -EINVAL;
		}
	}
	return copy_to_user((void __user *)arg, values, sizeof(values)) ? -EFAULT : 0;
}

#ifdef CONFIG_COMPAT
static long qca_btpower_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	if (cmd == BT_CMD_GETVAL_POWER_SRCS)
		arg = (unsigned long)compat_ptr(arg);

	return qca_btpower_ioctl(file, cmd, arg);
}
#endif

static void qca_btpower_free(struct kref *ref)
{
	struct qca_btpower *power = container_of(ref, struct qca_btpower, ref);

	kfree(power);
}

static void qca_btpower_put(void *data)
{
	struct qca_btpower *power = data;

	kref_put(&power->ref, qca_btpower_free);
}

static int qca_btpower_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct qca_btpower *power = container_of(misc, struct qca_btpower, misc);

	kref_get(&power->ref);
	file->private_data = power;
	return 0;
}

static int qca_btpower_release(struct inode *inode, struct file *file)
{
	qca_btpower_put(file->private_data);
	return 0;
}

static const struct file_operations qca_btpower_fops = {
	.owner = THIS_MODULE,
	.open = qca_btpower_open,
	.release = qca_btpower_release,
	.unlocked_ioctl = qca_btpower_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = qca_btpower_compat_ioctl,
#endif
};

static int qca_btpower_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *uart __free(device_node) =
		of_parse_phandle(dev->of_node, "oneplus,uart", 0);
	struct qca_btpower *power;
	struct regulator *vdd_cx_mx;
	unsigned int i;
	int ret;

	if (!of_device_is_available(uart))
		return -ENODEV;

	for_each_available_child_of_node_scoped(uart, child)
		return dev_err_probe(dev, -EBUSY, "UART has a serdev client\n");

	power = kzalloc_obj(*power);
	if (!power)
		return -ENOMEM;

	kref_init(&power->ref);
	ret = devm_add_action_or_reset(dev, qca_btpower_put, power);
	if (ret)
		return ret;
	mutex_init(&power->lock);

	vdd_cx_mx = devm_regulator_get_optional(dev, "vdd-cx-mx");
	if (IS_ERR(vdd_cx_mx)) {
		if (PTR_ERR(vdd_cx_mx) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(vdd_cx_mx),
					     "get vdd-cx-mx supply\n");
	} else {
		power->vdd_cx_mx.regulator = vdd_cx_mx;
	}

	for (i = 0; i < ARRAY_SIZE(power->rails); i++) {
		const char *name = qca_btpower_supplies[i].supply;
		struct regulator *regulator = devm_regulator_get_optional(dev, name);

		if (IS_ERR(regulator))
			return dev_err_probe(dev, PTR_ERR(regulator), "get %s supply\n", name);
		power->rails[i].regulator = regulator;
	}
	for (i = 0; i < BT_POWER_SOURCE_COUNT; i++)
		power->initial[i] = BT_POWER_SOURCE_UNAVAILABLE;

	power->misc.minor = MISC_DYNAMIC_MINOR;
	power->misc.name = "btpower";
	power->misc.fops = &qca_btpower_fops;
	power->misc.parent = dev;
	power->of_node = dev->of_node;
	power->present = true;
	platform_set_drvdata(pdev, power);
	ret = misc_register(&power->misc);
	if (ret)
		return ret;

	smp_store_release(&wcn3990_singleton, power);
	return 0;
}

static void qca_btpower_remove(struct platform_device *pdev)
{
	struct qca_btpower *power = platform_get_drvdata(pdev);
	int ret;

	if (READ_ONCE(wcn3990_singleton) == power) {
		WRITE_ONCE(wcn3990_singleton, NULL);
		synchronize_rcu();
	}
	misc_deregister(&power->misc);
	guard(mutex)(&power->lock);
	power->present = false;
	ret = qca_btpower_disable(power);
	if (ret)
		dev_warn(&pdev->dev, "power off during remove failed: %pe\n", ERR_PTR(ret));
}

static const struct of_device_id qca_btpower_of_match[] = {
	{ .compatible = "oneplus,sm8150-btpower" },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, qca_btpower_of_match);

static struct platform_driver qca_btpower_driver = {
	.probe = qca_btpower_probe,
	.remove = qca_btpower_remove,
	.driver = {
		.name = "qca-wcn3990-power",
		.of_match_table = qca_btpower_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_platform_driver(qca_btpower_driver);

MODULE_DESCRIPTION("OnePlus SM8150 WCN3990 Bluetooth power control");
MODULE_LICENSE("GPL");
