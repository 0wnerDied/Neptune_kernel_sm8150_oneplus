// SPDX-License-Identifier: GPL-2.0
// Samsung S6SY761 Touchscreen device driver
//
// Copyright (c) 2017 Samsung Electronics Co., Ltd.
// Copyright (c) 2017 Andi Shyti <andi@etezian.org>

#include <drm/drm_panel.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input/goodix-gf9508.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/proc_fs.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <linux/uaccess.h>

/* commands */
#define S6SY761_SENSE_ON		0x10
#define S6SY761_SENSE_OFF		0x11
#define S6SY761_SOFT_RESET		0x12
#define S6SY761_TOUCH_FUNCTION		0x30 /* R/W for get/set */
#define S6SY761_WAKEUP_GESTURE_MODE	0x39
#define S6SY761_TOUCH_HOLD_SWITCH	0x43
#define S6SY761_FIRMWARE_INTEGRITY	0x21
#define S6SY761_PANEL_INFO		0x23
#define S6SY761_DEVICE_ID		0x52
#define S6SY761_BOOT_STATUS		0x55
#define S6SY761_READ_ONE_EVENT		0x60
#define S6SY761_READ_ALL_EVENT		0x61
#define S6SY761_CLEAR_EVENT_STACK	0x62
#define S6SY761_APPLICATION_MODE	0xe4

/* events */
#define S6SY761_EVENT_ERROR		0x01
#define S6SY761_EVENT_INFO		0x02
#define S6SY761_EVENT_VENDOR_INFO	0x07

/* info */
#define S6SY761_INFO_BOOT_COMPLETE	0x00
#define S6SY761_ERROR_QUEUE_FULL	0x01
#define S6SY761_INFO_TOUCH_HOLD		0x6b
#define S6SY761_TOUCH_HOLD_ENABLE	BIT(0)

/* firmware status */
#define S6SY761_FW_OK			0x80

/*
 * the functionalities are put as a reference
 * as in the device I am using none of them
 * works therefore not used in this driver yet.
 */
/* touchscreen functionalities */
#define S6SY761_MASK_TOUCH		BIT(0)
#define S6SY761_MASK_HOVER		BIT(1)
#define S6SY761_MASK_COVER		BIT(2)
#define S6SY761_MASK_GLOVE		BIT(3)
#define S6SY761_MASK_STYLUS		BIT(4)
#define S6SY761_MASK_PALM		BIT(5)
#define S6SY761_MASK_WET		BIT(6)
#define S6SY761_MASK_PROXIMITY		BIT(7)

/* boot status (BS) */
#define S6SY761_BS_BOOT_LOADER		0x10
#define S6SY761_BS_APPLICATION		0x20

/* event id */
#define S6SY761_EVENT_ID_COORDINATE	0x00
#define S6SY761_EVENT_ID_STATUS		0x01

/* event register masks */
#define S6SY761_MASK_TOUCH_STATE	0xc0 /* byte 0 */
#define S6SY761_MASK_TID		0x3c
#define S6SY761_MASK_EID		0x03
#define S6SY761_MASK_STATUS_TYPE	GENMASK(5, 2)
#define S6SY761_MASK_X			0xf0 /* byte 3 */
#define S6SY761_MASK_Y			0x0f
#define S6SY761_MASK_Z			0x3f /* byte 6 */
#define S6SY761_MASK_LEFT_EVENTS	0x3f /* byte 7 */
#define S6SY761_MASK_TOUCH_TYPE		0xc0 /* MSB in byte 6, LSB in byte 7 */

/* event touch state values */
#define S6SY761_TS_NONE			0x00
#define S6SY761_TS_PRESS		0x01
#define S6SY761_TS_MOVE			0x02
#define S6SY761_TS_RELEASE		0x03

/* application modes */
#define S6SY761_APP_NORMAL		0x0
#define S6SY761_APP_LOW_POWER		0x1
#define S6SY761_APP_TEST		0x2
#define S6SY761_APP_FLASH		0x3
#define S6SY761_APP_SLEEP		0x4

#define S6SY761_EVENT_SIZE		8
#define S6SY761_EVENT_COUNT		32
#define S6SY761_DEVID_SIZE		3
#define S6SY761_PANEL_ID_SIZE		11
#define S6SY761_TS_STATUS_SIZE		5
#define S6SY761_MAX_FINGERS		10

#define S6SY761_DEV_NAME	"s6sy761"

enum s6sy761_regulators {
	S6SY761_REGULATOR_VDD,
	S6SY761_REGULATOR_AVDD,
};

enum s6sy761_hold_command {
	S6SY761_HOLD_DISABLE,
	S6SY761_HOLD_ENABLE,
	S6SY761_HOLD_SKIP_RESET,
};

struct s6sy761_data {
	struct i2c_client *client;
	struct regulator_bulk_data regulators[2];
	struct input_dev *input;
	struct touchscreen_properties prop;

	u8 data[S6SY761_EVENT_SIZE * S6SY761_EVENT_COUNT];

	u16 devid;
	u8 tx_channel;
	bool powered;
	bool suspended;
	struct gf9508 *fingerprint;
	struct drm_panel_follower panel_follower;
	bool panel_blanked;
	bool hold_enabled;
	bool hold_armed;
	bool skip_reset;
};

/*
 * We can't simply use i2c_smbus_read_i2c_block_data because we
 * need to read more than 255 bytes
 */
static int s6sy761_read_events(struct s6sy761_data *sdata, u16 n_events)
{
	u8 cmd = S6SY761_READ_ALL_EVENT;
	struct i2c_msg msgs[2] = {
		{
			.addr	= sdata->client->addr,
			.len	= 1,
			.buf	= &cmd,
		},
		{
			.addr	= sdata->client->addr,
			.flags	= I2C_M_RD,
			.len	= (n_events * S6SY761_EVENT_SIZE),
			.buf	= sdata->data + S6SY761_EVENT_SIZE,
		},
	};
	int ret;

	ret = i2c_transfer(sdata->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;

	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static void s6sy761_report_coordinates(struct s6sy761_data *sdata,
				       u8 *event, u8 tid)
{
	u8 major = event[4];
	u8 minor = event[5];
	u8 z = event[6] & S6SY761_MASK_Z;
	u16 x = (event[1] << 4) | ((event[3] & S6SY761_MASK_X) >> 4);
	u16 y = (event[2] << 4) | (event[3] & S6SY761_MASK_Y);

	input_mt_slot(sdata->input, tid);

	input_mt_report_slot_state(sdata->input, MT_TOOL_FINGER, true);
	input_report_abs(sdata->input, ABS_MT_POSITION_X, x);
	input_report_abs(sdata->input, ABS_MT_POSITION_Y, y);
	input_report_abs(sdata->input, ABS_MT_TOUCH_MAJOR, major);
	input_report_abs(sdata->input, ABS_MT_TOUCH_MINOR, minor);
	input_report_abs(sdata->input, ABS_MT_PRESSURE, z);

	input_mt_sync_frame(sdata->input);
	input_sync(sdata->input);
}

static void s6sy761_report_release(struct s6sy761_data *sdata,
				   u8 *event, u8 tid)
{
	input_mt_slot(sdata->input, tid);
	input_mt_report_slot_state(sdata->input, MT_TOOL_FINGER, false);

	input_mt_sync_frame(sdata->input);
	input_sync(sdata->input);
}

static void s6sy761_handle_coordinates(struct s6sy761_data *sdata, u8 *event)
{
	u8 tid;
	u8 touch_state;

	if (unlikely(!(event[0] & S6SY761_MASK_TID)))
		return;

	tid = ((event[0] & S6SY761_MASK_TID) >> 2) - 1;
	touch_state = (event[0] & S6SY761_MASK_TOUCH_STATE) >> 6;

	switch (touch_state) {

	case S6SY761_TS_NONE:
		break;
	case S6SY761_TS_RELEASE:
		s6sy761_report_release(sdata, event, tid);
		break;
	case S6SY761_TS_PRESS:
	case S6SY761_TS_MOVE:
		s6sy761_report_coordinates(sdata, event, tid);
		break;
	}
}

static void s6sy761_release_contacts(struct s6sy761_data *sdata)
{
	struct input_dev *input = sdata->input;

	for (int i = 0; i < input->mt->num_slots; i++) {
		input_mt_slot(input, i);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
	}
	input_mt_sync_frame(input);
	input_sync(input);
}

static void s6sy761_handle_events(struct s6sy761_data *sdata, u8 n_events)
{
	int i;

	for (i = 0; i < n_events; i++) {
		u8 *event = &sdata->data[i * S6SY761_EVENT_SIZE];
		u8 event_id = event[0] & S6SY761_MASK_EID;

		if (!event[0])
			return;

		switch (event_id) {

		case S6SY761_EVENT_ID_COORDINATE:
			if (!sdata->panel_blanked)
				s6sy761_handle_coordinates(sdata, event);
			break;

		case S6SY761_EVENT_ID_STATUS: {
			u8 type = FIELD_GET(S6SY761_MASK_STATUS_TYPE, event[0]);

			if (type == S6SY761_EVENT_ERROR &&
			    event[1] == S6SY761_ERROR_QUEUE_FULL) {
				s6sy761_release_contacts(sdata);
				if (sdata->fingerprint)
					gf9508_report_touch(sdata->fingerprint, false);
			}
			if (sdata->hold_armed && type == S6SY761_EVENT_VENDOR_INFO &&
			    event[1] == S6SY761_INFO_TOUCH_HOLD && event[2] <= 1)
				gf9508_report_touch(sdata->fingerprint, event[2]);
			break;
		}

		default:
			break;
		}
	}
}

static irqreturn_t s6sy761_irq_handler(int irq, void *dev)
{
	struct s6sy761_data *sdata = dev;
	int ret;
	u8 n_events;

	ret = i2c_smbus_read_i2c_block_data(sdata->client,
					    S6SY761_READ_ONE_EVENT,
					    S6SY761_EVENT_SIZE,
					    sdata->data);
	if (ret != S6SY761_EVENT_SIZE) {
		dev_err(&sdata->client->dev, "failed to read events\n");
		return IRQ_HANDLED;
	}

	if (!sdata->data[0])
		return IRQ_HANDLED;

	n_events = sdata->data[7] & S6SY761_MASK_LEFT_EVENTS;
	if (unlikely(n_events > S6SY761_EVENT_COUNT - 1))
		return IRQ_HANDLED;

	if (n_events) {
		ret = s6sy761_read_events(sdata, n_events);
		if (ret < 0) {
			dev_err(&sdata->client->dev, "failed to read events\n");
			return IRQ_HANDLED;
		}
	}

	s6sy761_handle_events(sdata, n_events +  1);

	return IRQ_HANDLED;
}

static int s6sy761_input_open(struct input_dev *dev)
{
	struct s6sy761_data *sdata = input_get_drvdata(dev);

	if (sdata->fingerprint && (sdata->suspended || sdata->panel_blanked))
		return 0;

	return i2c_smbus_write_byte(sdata->client, S6SY761_SENSE_ON);
}

static void s6sy761_input_close(struct input_dev *dev)
{
	struct s6sy761_data *sdata = input_get_drvdata(dev);
	int ret;

	if (sdata->fingerprint && (sdata->suspended || sdata->hold_armed))
		return;

	ret = i2c_smbus_write_byte(sdata->client, S6SY761_SENSE_OFF);
	if (ret)
		dev_err(&sdata->client->dev, "failed to turn off sensing\n");
}

static ssize_t s6sy761_sysfs_devid(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct s6sy761_data *sdata = dev_get_drvdata(dev);

	return sprintf(buf, "%#x\n", sdata->devid);
}

static DEVICE_ATTR(devid, 0444, s6sy761_sysfs_devid, NULL);

static struct attribute *s6sy761_sysfs_attrs[] = {
	&dev_attr_devid.attr,
	NULL
};
ATTRIBUTE_GROUPS(s6sy761_sysfs);

static int s6sy761_disable_supplies(struct s6sy761_data *sdata)
{
	int ret;

	if (!sdata->powered)
		return 0;

	ret = regulator_bulk_disable(ARRAY_SIZE(sdata->regulators),
				     sdata->regulators);
	if (!ret)
		sdata->powered = false;

	return ret;
}

static void s6sy761_power_off(void *data)
{
	struct s6sy761_data *sdata = data;
	int ret;

	ret = s6sy761_disable_supplies(sdata);
	if (ret)
		dev_err(&sdata->client->dev, "failed to disable supplies: %d\n",
			ret);
}

static int s6sy761_reinit(struct s6sy761_data *sdata)
{
	u8 buffer[S6SY761_EVENT_SIZE];
	u8 event;
	int ret;

	msleep(140);

	/* double check whether the touch is functional */
	ret = i2c_smbus_read_i2c_block_data(sdata->client,
					    S6SY761_READ_ONE_EVENT,
					    S6SY761_EVENT_SIZE,
					    buffer);
	if (ret < 0)
		return ret;
	if (ret != sizeof(buffer))
		return -EIO;

	event = FIELD_GET(S6SY761_MASK_STATUS_TYPE, buffer[0]);

	if ((event != S6SY761_EVENT_INFO &&
	     event != S6SY761_EVENT_VENDOR_INFO) ||
	    buffer[1] != S6SY761_INFO_BOOT_COMPLETE) {
		return -ENODEV;
	}

	ret = i2c_smbus_read_byte_data(sdata->client, S6SY761_BOOT_STATUS);
	if (ret < 0)
		return ret;

	/* for some reasons the device might be stuck in the bootloader */
	if (ret != S6SY761_BS_APPLICATION)
		return -ENODEV;

	/* enable touch functionality */
	ret = i2c_smbus_write_word_data(sdata->client,
					S6SY761_TOUCH_FUNCTION,
					S6SY761_MASK_TOUCH);
	if (ret)
		return ret;

	return 0;
}

static int s6sy761_power_on(struct s6sy761_data *sdata)
{
	int ret;

	ret = s6sy761_disable_supplies(sdata);
	if (ret)
		return ret;
	ret = regulator_bulk_enable(ARRAY_SIZE(sdata->regulators),
				    sdata->regulators);
	if (ret)
		return ret;
	sdata->powered = true;
	return s6sy761_reinit(sdata);
}

static int s6sy761_program_hold(struct s6sy761_data *sdata, bool enable)
{
	struct i2c_client *client = sdata->client;
	int ret, status;
	u8 val;

	ret = i2c_smbus_read_byte_data(client, S6SY761_TOUCH_HOLD_SWITCH);
	if (ret < 0)
		return ret;

	val = (ret & ~S6SY761_TOUCH_HOLD_ENABLE) |
	      FIELD_PREP(S6SY761_TOUCH_HOLD_ENABLE, enable);
	ret = i2c_smbus_write_byte_data(client, S6SY761_TOUCH_HOLD_SWITCH, val);
	if (ret)
		return ret;

	ret = read_poll_timeout(i2c_smbus_read_byte_data, status,
				status < 0 ||
				!!(status & S6SY761_TOUCH_HOLD_ENABLE) == enable,
				10000, 100000, true, client,
				S6SY761_TOUCH_HOLD_SWITCH);
	if (ret)
		return ret;
	if (status < 0)
		return status;

	sdata->hold_armed = enable;
	if (!enable)
		gf9508_report_touch(sdata->fingerprint, false);
	return 0;
}

static int s6sy761_gesture_mode(struct s6sy761_data *sdata, bool enable)
{
	struct i2c_client *client = sdata->client;
	u8 mode = enable ? S6SY761_APP_LOW_POWER : S6SY761_APP_NORMAL;
	int ret, status;

	ret = i2c_smbus_write_word_data(client, S6SY761_WAKEUP_GESTURE_MODE,
					enable ? 0xffff : 0);
	if (ret)
		return ret;
	ret = i2c_smbus_write_byte_data(client, S6SY761_APPLICATION_MODE, mode);
	if (ret)
		return ret;

	ret = read_poll_timeout(i2c_smbus_read_byte_data, status,
				status < 0 || status == mode, 10000, 100000,
				true, client, S6SY761_APPLICATION_MODE);
	return ret ?: min(status, 0);
}

static int s6sy761_panel_enabled(struct drm_panel_follower *follower)
{
	struct s6sy761_data *sdata = container_of(follower, struct s6sy761_data,
						 panel_follower);
	struct i2c_client *client = sdata->client;
	int ret = 0;

	guard(mutex)(&sdata->input->mutex);
	if (!sdata->panel_blanked)
		return 0;

	if (sdata->suspended) {
		sdata->skip_reset = false;
		sdata->panel_blanked = false;
		return 0;
	}

	disable_irq(client->irq);
	if (!sdata->skip_reset) {
		sdata->hold_armed = false;
		gf9508_report_touch(sdata->fingerprint, false);
		ret = i2c_smbus_write_byte(client, S6SY761_SOFT_RESET);
		if (!ret)
			ret = s6sy761_reinit(sdata);
	} else if (sdata->hold_armed) {
		ret = s6sy761_gesture_mode(sdata, false);
	}

	if (!ret && sdata->hold_armed != sdata->hold_enabled)
		ret = s6sy761_program_hold(sdata, sdata->hold_enabled);
	if (!ret && (sdata->hold_armed || input_device_enabled(sdata->input)))
		ret = i2c_smbus_write_byte(client, S6SY761_SENSE_ON);

	sdata->skip_reset = false;
	sdata->panel_blanked = false;
	enable_irq(client->irq);
	return ret;
}

static int s6sy761_panel_disabling(struct drm_panel_follower *follower)
{
	struct s6sy761_data *sdata = container_of(follower, struct s6sy761_data,
						 panel_follower);
	struct i2c_client *client = sdata->client;
	int ret;

	guard(mutex)(&sdata->input->mutex);
	if (sdata->suspended) {
		sdata->panel_blanked = true;
		return 0;
	}

	disable_irq(client->irq);
	sdata->panel_blanked = true;
	s6sy761_release_contacts(sdata);
	if (sdata->hold_armed)
		ret = s6sy761_gesture_mode(sdata, true);
	else
		ret = i2c_smbus_write_byte(client, S6SY761_SENSE_OFF);
	enable_irq(client->irq);
	return ret;
}

static const struct drm_panel_follower_funcs s6sy761_panel_funcs = {
	.panel_enabled = s6sy761_panel_enabled,
	.panel_disabling = s6sy761_panel_disabling,
};

static ssize_t s6sy761_hold_read(struct file *file, char __user *buf,
				 size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	char state[2];

	scoped_guard(mutex, &sdata->input->mutex)
		state[0] = sdata->hold_enabled ? '1' : '0';
	state[1] = '\n';
	return simple_read_from_buffer(buf, len, pos, state, sizeof(state));
}

static ssize_t s6sy761_hold_write(struct file *file, const char __user *buf,
				  size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	struct i2c_client *client = sdata->client;
	unsigned int command;
	int ret;

	if (len > 2)
		return -EINVAL;
	ret = kstrtouint_from_user(buf, len, 10, &command);
	if (ret)
		return ret;
	if (command > S6SY761_HOLD_SKIP_RESET)
		return -EINVAL;

	guard(mutex)(&sdata->input->mutex);
	if (command == S6SY761_HOLD_SKIP_RESET) {
		sdata->skip_reset = true;
		return len;
	}
	if (sdata->suspended || (sdata->panel_blanked && !sdata->hold_armed)) {
		sdata->hold_enabled = command == S6SY761_HOLD_ENABLE;
		return len;
	}

	disable_irq(client->irq);
	ret = s6sy761_program_hold(sdata, command == S6SY761_HOLD_ENABLE);
	if (!ret) {
		sdata->hold_enabled = sdata->hold_armed;
		if (sdata->panel_blanked && !sdata->hold_armed) {
			ret = s6sy761_gesture_mode(sdata, false);
			if (!ret)
				ret = i2c_smbus_write_byte(client, S6SY761_SENSE_OFF);
		} else if (!sdata->panel_blanked &&
			   !input_device_enabled(sdata->input)) {
			ret = i2c_smbus_write_byte(client, sdata->hold_armed ?
						   S6SY761_SENSE_ON :
						   S6SY761_SENSE_OFF);
		}
	}
	enable_irq(client->irq);
	if (ret)
		return ret;
	return len;
}

static const struct proc_ops s6sy761_hold_ops = {
	.proc_read = s6sy761_hold_read,
	.proc_write = s6sy761_hold_write,
};

static void s6sy761_hold_proc_remove(void *data)
{
	proc_remove(data);
}

static int s6sy761_add_hold(struct s6sy761_data *sdata)
{
	struct device *dev = &sdata->client->dev;
	struct proc_dir_entry *dir;
	int ret;

	sdata->panel_follower.funcs = &s6sy761_panel_funcs;
	ret = devm_drm_panel_add_follower(dev, &sdata->panel_follower);
	if (ret)
		return dev_err_probe(dev, ret, "failed to follow touch panel\n");

	dir = proc_mkdir("touchpanel", NULL);
	if (!dir)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, s6sy761_hold_proc_remove, dir);
	if (ret)
		return ret;

	if (!proc_create_data("touch_hold", 0644, dir, &s6sy761_hold_ops, sdata))
		return -ENOMEM;
	return 0;
}

static void s6sy761_release_hold(void *data)
{
	struct s6sy761_data *sdata = data;

	gf9508_report_touch(sdata->fingerprint, false);
}

static int s6sy761_hw_init(struct s6sy761_data *sdata,
			   unsigned int *max_x, unsigned int *max_y)
{
	u8 buffer[S6SY761_PANEL_ID_SIZE]; /* larger read size */
	int ret;

	ret = s6sy761_power_on(sdata);
	if (ret)
		return ret;

	ret = i2c_smbus_read_i2c_block_data(sdata->client,
					    S6SY761_DEVICE_ID,
					    S6SY761_DEVID_SIZE,
					    buffer);
	if (ret < 0)
		return ret;

	sdata->devid = get_unaligned_be16(buffer + 1);

	ret = i2c_smbus_read_i2c_block_data(sdata->client,
					    S6SY761_PANEL_INFO,
					    S6SY761_PANEL_ID_SIZE,
					    buffer);
	if (ret < 0)
		return ret;

	*max_x = get_unaligned_be16(buffer);
	*max_y = get_unaligned_be16(buffer + 2);

	/* if no tx channels defined, at least keep one */
	sdata->tx_channel = max_t(u8, buffer[8], 1);

	ret = i2c_smbus_read_byte_data(sdata->client,
				       S6SY761_FIRMWARE_INTEGRITY);
	if (ret < 0)
		return ret;
	else if (ret != S6SY761_FW_OK)
		return -ENODEV;

	return 0;
}

static int s6sy761_probe(struct i2c_client *client)
{
	struct s6sy761_data *sdata;
	unsigned int max_x, max_y;
	int err;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C |
						I2C_FUNC_SMBUS_BYTE_DATA |
						I2C_FUNC_SMBUS_I2C_BLOCK))
		return -ENODEV;

	sdata = devm_kzalloc(&client->dev, sizeof(*sdata), GFP_KERNEL);
	if (!sdata)
		return -ENOMEM;

	i2c_set_clientdata(client, sdata);
	sdata->client = client;

	if (device_property_present(&client->dev, "oneplus,fingerprint")) {
		if (!IS_ENABLED(CONFIG_PROC_FS))
			return -EOPNOTSUPP;
		sdata->fingerprint = devm_gf9508_get(&client->dev);
		if (IS_ERR(sdata->fingerprint))
			return dev_err_probe(&client->dev, PTR_ERR(sdata->fingerprint),
					     "failed to link fingerprint sensor\n");
		err = devm_add_action_or_reset(&client->dev, s6sy761_release_hold,
					      sdata);
		if (err)
			return err;
	}

	sdata->regulators[S6SY761_REGULATOR_VDD].supply = "vdd";
	sdata->regulators[S6SY761_REGULATOR_AVDD].supply = "avdd";
	err = devm_regulator_bulk_get(&client->dev,
				      ARRAY_SIZE(sdata->regulators),
				      sdata->regulators);
	if (err)
		return err;

	err = devm_add_action_or_reset(&client->dev, s6sy761_power_off, sdata);
	if (err)
		return err;

	err = s6sy761_hw_init(sdata, &max_x, &max_y);
	if (err)
		return err;

	sdata->input = devm_input_allocate_device(&client->dev);
	if (!sdata->input)
		return -ENOMEM;

	sdata->input->name = S6SY761_DEV_NAME;
	sdata->input->id.bustype = BUS_I2C;
	sdata->input->open = s6sy761_input_open;
	sdata->input->close = s6sy761_input_close;

	input_set_abs_params(sdata->input, ABS_MT_POSITION_X, 0, max_x, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_POSITION_Y, 0, max_y, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_PRESSURE, 0, 255, 0, 0);

	touchscreen_parse_properties(sdata->input, true, &sdata->prop);

	if (!input_abs_get_max(sdata->input, ABS_MT_POSITION_X) ||
	    !input_abs_get_max(sdata->input, ABS_MT_POSITION_Y)) {
		dev_warn(&client->dev, "missing multitouch position limits\n");
	}

	err = input_mt_init_slots(sdata->input, sdata->tx_channel,
				  INPUT_MT_DIRECT);
	if (err)
		return err;

	input_set_drvdata(sdata->input, sdata);

	err = input_register_device(sdata->input);
	if (err)
		return err;

	err = devm_request_threaded_irq(&client->dev, client->irq, NULL,
					s6sy761_irq_handler,
					IRQF_TRIGGER_LOW | IRQF_ONESHOT,
					"s6sy761_irq", sdata);
	if (err)
		return err;

	if (sdata->fingerprint) {
		err = s6sy761_add_hold(sdata);
		if (err)
			return err;
	}

	pm_runtime_enable(&client->dev);

	return 0;
}

static void s6sy761_remove(struct i2c_client *client)
{
	pm_runtime_disable(&client->dev);
}

static int s6sy761_runtime_suspend(struct device *dev)
{
	struct s6sy761_data *sdata = dev_get_drvdata(dev);

	return i2c_smbus_write_byte_data(sdata->client,
				S6SY761_APPLICATION_MODE, S6SY761_APP_SLEEP);
}

static int s6sy761_runtime_resume(struct device *dev)
{
	struct s6sy761_data *sdata = dev_get_drvdata(dev);

	return i2c_smbus_write_byte_data(sdata->client,
				S6SY761_APPLICATION_MODE, S6SY761_APP_NORMAL);
}

static int s6sy761_suspend(struct device *dev)
{
	struct s6sy761_data *sdata = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&sdata->input->mutex);

	if (sdata->suspended)
		return s6sy761_disable_supplies(sdata);

	disable_irq(sdata->client->irq);
	s6sy761_release_contacts(sdata);
	ret = s6sy761_disable_supplies(sdata);
	if (ret) {
		enable_irq(sdata->client->irq);
		return ret;
	}
	sdata->hold_armed = false;
	if (sdata->fingerprint)
		gf9508_report_touch(sdata->fingerprint, false);
	sdata->suspended = true;

	return 0;
}

static int s6sy761_resume(struct device *dev)
{
	struct s6sy761_data *sdata = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&sdata->input->mutex);

	if (!sdata->suspended)
		return 0;

	ret = s6sy761_power_on(sdata);
	if (!ret && sdata->hold_enabled)
		ret = s6sy761_program_hold(sdata, true);
	if (!ret && sdata->panel_blanked && sdata->hold_armed)
		ret = s6sy761_gesture_mode(sdata, true);
	if (!ret && (sdata->hold_armed || (!sdata->panel_blanked &&
		     input_device_enabled(sdata->input))))
		ret = i2c_smbus_write_byte(sdata->client, S6SY761_SENSE_ON);

	if (ret) {
		s6sy761_power_off(sdata);
		sdata->hold_armed = false;
		return ret;
	}

	sdata->suspended = false;
	enable_irq(sdata->client->irq);

	return 0;
}

static const struct dev_pm_ops s6sy761_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(s6sy761_suspend, s6sy761_resume)
	RUNTIME_PM_OPS(s6sy761_runtime_suspend, s6sy761_runtime_resume, NULL)
};

#ifdef CONFIG_OF
static const struct of_device_id s6sy761_of_match[] = {
	{ .compatible = "samsung,s6sy761", },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, s6sy761_of_match);
#endif

static const struct i2c_device_id s6sy761_id[] = {
	{ .name = "s6sy761" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s6sy761_id);

static struct i2c_driver s6sy761_driver = {
	.driver = {
		.name = S6SY761_DEV_NAME,
		.dev_groups = s6sy761_sysfs_groups,
		.of_match_table = of_match_ptr(s6sy761_of_match),
		.pm = pm_ptr(&s6sy761_pm_ops),
	},
	.probe = s6sy761_probe,
	.remove = s6sy761_remove,
	.id_table = s6sy761_id,
};

module_i2c_driver(s6sy761_driver);

MODULE_AUTHOR("Andi Shyti <andi.shyti@samsung.com>");
MODULE_DESCRIPTION("Samsung S6SY761 Touch Screen");
MODULE_LICENSE("GPL v2");
