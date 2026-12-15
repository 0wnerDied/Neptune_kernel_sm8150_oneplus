// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 Synaptics S3706B controls
 *
 * The boot scripts request a firmware check before asynchronous bus
 * enumeration has necessarily finished. Keep a pending check until the
 * RMI function descriptors and controller are available.
 */

#include <drm/oplus_display.h>
#include <drm/panel-samsung-oneplus.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/input.h>
#include <linux/input/goodix-gf9508.h>
#include <linux/input/mt.h>
#include <linux/iopoll.h>
#include <linux/pm_wakeup.h>
#include <linux/seq_file.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/proc_fs.h>
#include <linux/property.h>
#include <linux/rmi.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include "rmi_driver.h"
#include "rmi_f34.h"

#define S3706_F01_BUILD_ID	18
#define S3706_F01_FLASH_PROG	BIT(6)
#define S3706_F01_UNCONFIGURED	BIT(7)

enum s3706_proximity_mode {
	S3706_PROXIMITY_OFF,
	S3706_PROXIMITY_ON,
	S3706_PROXIMITY_STANDBY,
};

struct rmi_s3706 {
	struct rmi_transport_dev *xport;
	struct gf9508 *fingerprint;
	struct input_dev *input;
	struct input_dev *proximity;
	enum s3706_proximity_mode proximity_mode;
	struct notifier_block panel;
	u16 f01_control;
	u16 f12_control;
	u16 f12_data;
	u16 f51_data;
	u16 f54_command;
	bool update_pending;
	u8 corner_mask;
	bool game_enabled;
	u8 default_noise;
	bool blanked;
	bool gesture_mode;
	bool hold_armed;
	bool down;
	u16 fp_x;
	u16 fp_y;
	bool restore;
	char coordinate[128];
	u16 f01_query;
	u16 f01_status;
	u16 f34_control;
	bool suspended;
};

struct s3706_image {
	u32 build;
	const u8 *config;
};

/* The Android ABI addresses a single touch panel by its global path. */
static DEFINE_MUTEX(s3706_lock);
static struct rmi_s3706 *s3706_active;
static struct proc_dir_entry *s3706_proc;
static bool s3706_check_pending;

static bool s3706_valid_checksum(const struct firmware *fw)
{
	u32 sum1 = 0xffff, sum2 = 0xffff;
	size_t i;

	for (i = sizeof(u32); i < fw->size; i += sizeof(u16)) {
		sum1 += get_unaligned_le16(fw->data + i);
		sum2 += sum1;
		sum1 = (sum1 & 0xffff) + (sum1 >> 16);
		sum2 = (sum2 & 0xffff) + (sum2 >> 16);
	}

	return get_unaligned_le32(fw->data) == ((sum2 << 16) | sum1);
}

static const u8 *s3706_container(const struct firmware *fw, u32 offset, u16 *id, u32 *len)
{
	const struct container_descriptor *desc;
	u32 start;

	if (offset > fw->size || fw->size - offset < sizeof(*desc))
		return NULL;
	desc = (const void *)(fw->data + offset);

	start = le32_to_cpu(desc->content_address);
	*id = le16_to_cpu(desc->container_id);
	*len = le32_to_cpu(desc->content_length);
	if (start > fw->size || *len > fw->size - start)
		return NULL;

	return fw->data + start;
}

static int s3706_parse_image(const struct firmware *fw, struct s3706_image *image)
{
	const struct image_header_10 *header = (const void *)fw->data;
	const u8 *table, *content;
	u32 bytes, len, offset;
	size_t i;
	u16 id;

	if (fw->size < sizeof(*header) || fw->size % 2 ||
	    header->major_header_version != 0x10 || !s3706_valid_checksum(fw))
		return -EBADMSG;

	offset = le32_to_cpu(header->top_level_container_start_addr);
	table = s3706_container(fw, offset, &id, &bytes);
	if (!table || id != TOP_LEVEL_CONTAINER || bytes % sizeof(u32))
		return -EBADMSG;

	for (i = 0; i < bytes; i += sizeof(u32)) {
		offset = get_unaligned_le32(table + i);
		content = s3706_container(fw, offset, &id, &len);
		if (!content)
			return -EBADMSG;
		switch (id) {
		case GENERAL_INFORMATION_CONTAINER:
			if (len < 30 || memcmp(content + 24, "S3706B", 6))
				return -EINVAL;
			image->build = get_unaligned_le32(content + 4);
			break;
		case UI_CONFIG_CONTAINER:
		case CORE_CONFIG_CONTAINER:
			if (len < CONFIG_ID_SIZE)
				return -EBADMSG;
			image->config = content;
			break;
		}
	}

	return image->config && image->build ? 0 : -EBADMSG;
}

static int s3706_check_firmware(struct rmi_s3706 *ts)
{
	struct rmi_device *rmi_dev = ts->xport->rmi_dev;
	struct device *dev = ts->xport->dev;
	struct s3706_image image = {};
	const struct firmware *fw;
	const char *name;
	u8 status, build[3], config[CONFIG_ID_SIZE];
	int ret;

	lockdep_assert_held(&s3706_lock);
	if (ts->suspended || !ts->f34_control)
		return -EAGAIN;

	ret = rmi_read(rmi_dev, ts->f01_status, &status);
	if (ret)
		return ret;
	if (status & S3706_F01_UNCONFIGURED)
		return -EAGAIN;
	if ((status & S3706_F01_FLASH_PROG) || (status & 0x0f) > 1)
		return -EIO;

	ret = rmi_read_block(rmi_dev, ts->f01_query + S3706_F01_BUILD_ID,
			     build, sizeof(build));
	if (ret)
		return ret;
	ret = rmi_read_block(rmi_dev, ts->f34_control, config, sizeof(config));
	if (ret)
		return ret;

	ret = device_property_read_string(dev, "firmware-name", &name);
	if (ret)
		return ret;
	ret = request_firmware_direct(&fw, name, dev);
	if (ret)
		return ret;
	ret = s3706_parse_image(fw, &image);
	if (!ret && (image.build != get_unaligned_le24(build) ||
		     memcmp(image.config, config, sizeof(config))))
		ret = -EOPNOTSUPP;
	release_firmware(fw);
	return ret;
}

static ssize_t s3706_fw_request(unsigned int mode, size_t len)
{
	int ret;

	if (mode)
		return -EOPNOTSUPP;

	guard(mutex)(&s3706_lock);
	if (!s3706_active) {
		s3706_check_pending = true;
		return -EAGAIN;
	}

	ret = s3706_check_firmware(s3706_active);
	if (ret)
		return ret;
	return len;
}

static ssize_t tp_fw_update_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t len)
{
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 10, &mode);
	if (ret)
		return ret;
	return s3706_fw_request(mode, len);
}
static DEVICE_ATTR_WO(tp_fw_update);

static struct attribute *s3706_attrs[] = {
	&dev_attr_tp_fw_update.attr,
	NULL
};

static const struct attribute_group s3706_group = {
	.attrs = s3706_attrs,
};

static ssize_t s3706_fw_write(struct file *file, const char __user *buf,
			      size_t len, loff_t *pos)
{
	unsigned int mode;
	int ret;

	ret = kstrtouint_from_user(buf, len, 10, &mode);
	if (ret)
		return ret;
	return s3706_fw_request(mode, len);
}

static const struct proc_ops s3706_fw_ops = {
	.proc_write = s3706_fw_write,
};

#define S3706_F12_CTRL11	0x03
#define S3706_F12_CTRL20	0x06
#define S3706_F12_CTRL27	0x09
#define S3706_F12_DATA4		0x02
#define S3706_F51_PAGE		0x0400
#define S3706_F51_HOLD		0x0429
#define S3706_F51_GRIP_MODE	0x040c
#define S3706_F51_CORNER_SIZE	0x040f
#define S3706_F51_EDGE_SIZE	0x0410
#define S3706_F51_CORNERS	0x0412
#define S3706_F51_FACE_STATE	0x05
#define S3706_F51_PROXIMITY	0x29
#define S3706_F54_FORCE_UPDATE	BIT(2)
#define S3706_HOLD_DOWN		0x0f
#define S3706_HOLD_UP		0x1f

/* OPlus gesture numbers also index the independent gesture bitmask. */
enum s3706_gesture {
	S3706_DOUBLE_TAP = 1,
	S3706_V_UP,
	S3706_V_DOWN,
	S3706_V_LEFT,
	S3706_V_RIGHT,
	S3706_CIRCLE,
	S3706_DOUBLE_SWIPE,
	S3706_SWIPE_RIGHT,
	S3706_SWIPE_LEFT,
	S3706_SWIPE_DOWN,
	S3706_SWIPE_UP,
	S3706_M,
	S3706_W,
	S3706_SINGLE_TAP = 16,
	S3706_S = 18,
};

static const unsigned short s3706_keycodes[] = {
	[S3706_DOUBLE_TAP] = KEY_WAKEUP,
	[S3706_V_UP] = 248,
	[S3706_V_DOWN] = 249,
	[S3706_V_LEFT] = 250,
	[S3706_V_RIGHT] = 251,
	[S3706_CIRCLE] = 252,
	[S3706_DOUBLE_SWIPE] = 253,
	[S3706_SWIPE_RIGHT] = 254,
	[S3706_SWIPE_LEFT] = 255,
	[S3706_SWIPE_DOWN] = 256,
	[S3706_SWIPE_UP] = 257,
	[S3706_M] = 258,
	[S3706_W] = 259,
	[S3706_SINGLE_TAP] = 262,
	[S3706_S] = 264,
};

static const u8 s3706_corner_masks[] = { 0x03, 0x05, 0x0a };

struct s3706_settings {
	u32 gestures;
	bool enabled;
	bool pocket;
	u8 hold;
	bool charging;
	enum s3706_proximity_mode proximity;
	u8 game_noise;
	u8 direction;
	u8 edge;
};

static struct s3706_settings s3706_settings = {
	.enabled = true,
};

static void s3706_report_hold(struct rmi_s3706 *ts, bool down)
{
	if (ts->down == down)
		return;

	if (down)
		pm_wakeup_event(ts->xport->dev, 500);
	ts->down = down;
	gf9508_report_touch(ts->fingerprint, down);
	oplus_display_notify_fp_state(ts->fp_x, ts->fp_y, down);
}

static void s3706_hold_irq(struct rmi_s3706 *ts, bool down)
{
	u8 report[8];

	if (ts->down == down)
		return;

	/* Guacamoleb reports a gesture ID alone while the panel is off. */
	if (down) {
		ts->fp_x = 540;
		ts->fp_y = 2062;
	}
	if (!ts->blanked && !ts->gesture_mode &&
	    !rmi_read_block(ts->xport->rmi_dev, ts->f51_data, report, sizeof(report))) {
		u16 x = get_unaligned_le16(report);
		u16 y = get_unaligned_le16(report + 2);

		if ((x || y) &&
		    x <= input_abs_get_max(ts->input, ABS_MT_POSITION_X) &&
		    y <= input_abs_get_max(ts->input, ABS_MT_POSITION_Y)) {
			ts->fp_x = x;
			ts->fp_y = y;
		}
	}
	s3706_report_hold(ts, down);
}

static int s3706_update_bit(struct rmi_device *rmi_dev, u16 address, u8 bit, bool enable)
{
	u8 value;
	int ret;

	ret = rmi_read(rmi_dev, address, &value);
	if (ret || !!(value & bit) == enable)
		return ret;

	return rmi_write(rmi_dev, address, enable ? value | bit : value & ~bit);
}

static int s3706_update_hold(struct rmi_s3706 *ts, bool enable)
{
	struct rmi_device *rmi_dev = ts->xport->rmi_dev;
	int ret, i;
	u8 value;

	for (i = 0; i < 10; i++) {
		ret = s3706_update_bit(rmi_dev, S3706_F51_HOLD, BIT(0), enable);
		if (ret)
			return ret;
		if (enable)
			usleep_range(10000, 11000);
		ret = rmi_read(rmi_dev, S3706_F51_HOLD, &value);
		if (ret)
			return ret;
		if (!!(value & BIT(0)) == enable) {
			if (!enable)
				s3706_report_hold(ts, false);
			ts->hold_armed = enable;
			return 0;
		}
	}
	return -EIO;
}

static int s3706_set_gesture_mode(struct rmi_s3706 *ts, bool enable)
{
	struct rmi_device *rmi_dev = ts->xport->rmi_dev;
	u16 addr = ts->f12_control + S3706_F12_CTRL20;
	u8 mode[3];
	int ret;

	ret = rmi_read_block(rmi_dev, addr, mode, sizeof(mode));
	if (ret)
		return ret;
	if (enable)
		mode[2] |= BIT(1);
	else
		mode[2] &= ~BIT(1);

	/* The OnePlus S3706B uses 30 ms doze and 10 ms active scanning. */
	ret = rmi_write(rmi_dev, ts->f01_control + 2, enable ? 3 : 1);
	if (ret)
		return ret;
	ret = rmi_write_block(rmi_dev, addr, mode, sizeof(mode));
	if (ret)
		return ret;

	/* Enable the OxygenOS 12 wake gestures except triangle. */
	ret = rmi_write(rmi_dev, ts->f12_control + S3706_F12_CTRL27, 0xef);
	if (ret)
		return ret;

	ts->gesture_mode = enable;
	return 0;
}

static void s3706_report_proximity(struct rmi_s3706 *ts, unsigned int value)
{
	input_event(ts->proximity, EV_MSC, MSC_RAW, value);
	input_sync(ts->proximity);
}

static void s3706_proximity_release(void *data)
{
	struct rmi_s3706 *ts = data;

	guard(mutex)(&s3706_lock);
	ts->proximity = NULL;
	ts->proximity_mode = S3706_PROXIMITY_OFF;
}

static int s3706_f51_probe(struct rmi_function *fn)
{
	struct rmi_s3706 *ts = fn->rmi_dev->xport->s3706;
	struct input_dev *input;
	int ret;

	if (!ts || !fn->num_of_irqs || (fn->fd.data_base_addr & 0xff00) != S3706_F51_PAGE)
		return -ENODEV;

	input = devm_input_allocate_device(&fn->dev);
	if (!input)
		return -ENOMEM;
	input->name = "touchpanel_ps";
	input->id.bustype = BUS_I2C;
	input_set_capability(input, EV_MSC, MSC_RAW);
	ret = input_register_device(input);
	if (ret)
		return ret;

	scoped_guard(mutex, &s3706_lock)
		ts->proximity = input;
	return devm_add_action_or_reset(&fn->dev, s3706_proximity_release, ts);
}

static int s3706_f51_config(struct rmi_function *fn)
{
	return fn->rmi_dev->driver->set_irq_bits(fn->rmi_dev, fn->irq_mask);
}

static irqreturn_t s3706_f51_attention(int irq, void *data)
{
	struct rmi_function *fn = data;
	struct rmi_s3706 *ts = fn->rmi_dev->xport->s3706;
	u8 state;

	guard(mutex)(&s3706_lock);
	if (ts != s3706_active || ts->proximity_mode != S3706_PROXIMITY_ON || ts->suspended ||
	    rmi_read(fn->rmi_dev, ts->f51_data + S3706_F51_FACE_STATE, &state))
		return IRQ_HANDLED;

	switch (state) {
	case 0x80:
	case 0x81:
		s3706_report_proximity(ts, state & BIT(0));
		break;
	case 0x83:
	case 0x85:
		s3706_report_proximity(ts, 0x11);
		break;
	}

	return IRQ_HANDLED;
}

struct rmi_function_handler rmi_s3706_f51_handler = {
	.driver.name = "rmi4_s3706_f51",
	.func = 0x51,
	.probe = s3706_f51_probe,
	.config = s3706_f51_config,
	.attention = s3706_f51_attention,
};

static int s3706_event_show(struct seq_file *m, void *data)
{
	struct input_handle *handle;
	struct input_dev *input;

	guard(mutex)(&s3706_lock);
	if (!s3706_active || !s3706_active->proximity)
		return -EAGAIN;

	input = s3706_active->proximity;
	guard(mutex)(&input->mutex);
	list_for_each_entry(handle, &input->h_list, d_node) {
		if (handle->name && strstarts(handle->name, "event")) {
			seq_puts(m, handle->name);
			break;
		}
	}
	return 0;
}

static int s3706_touch_count_show(struct seq_file *m, void *data)
{
	struct input_dev *input;
	int count = 0;

	guard(mutex)(&s3706_lock);
	if (!s3706_active)
		return -EAGAIN;

	input = s3706_active->input;
	if (s3706_active->proximity_mode && input->mt) {
		int max_x = input_abs_get_max(input, ABS_MT_POSITION_X);
		int max_y = input_abs_get_max(input, ABS_MT_POSITION_Y);
		int i;

		/* The face detector counts contacts inside the upper half. */
		guard(spinlock_irqsave)(&input->event_lock);
		for (i = 0; i < input->mt->num_slots; i++) {
			struct input_mt_slot *slot = &input->mt->slots[i];
			int x = input_mt_get_value(slot, ABS_MT_POSITION_X);

			if (input_mt_is_active(slot) && x > 30 && x < max_x - 30 &&
			    input_mt_get_value(slot, ABS_MT_POSITION_Y) < max_y / 2)
				count++;
		}
	}
	seq_printf(m, "%d\n", count);
	return 0;
}

static int s3706_proximity_mode(struct rmi_s3706 *ts, enum s3706_proximity_mode mode)
{
	int ret;

	if (!ts->proximity || (!ts->restore && ts->proximity_mode == mode))
		return 0;

	/* Let F01 settle after changing NoSleep. */
	usleep_range(5000, 6000);
	ret = rmi_write(ts->xport->rmi_dev, ts->f51_data + S3706_F51_PROXIMITY,
			mode == S3706_PROXIMITY_ON);
	if (ret)
		return ret;

	ts->proximity_mode = mode;
	if (mode)
		s3706_report_proximity(ts, 0);
	return 0;
}

static int s3706_force_update(struct rmi_s3706 *ts)
{
	struct rmi_device *rmi_dev = ts->xport->rmi_dev;
	int ret, err;
	u8 status;

	ret = rmi_write(rmi_dev, ts->f54_command, S3706_F54_FORCE_UPDATE);
	if (ret)
		return ret;

	ret = read_poll_timeout(rmi_read, err, err || !(status & GENMASK(2, 0)),
				10000, 900000, true, rmi_dev, ts->f54_command, &status);
	if (!ret && !err)
		ts->update_pending = false;
	return ret ?: err;
}

static int s3706_set_game_noise(struct rmi_s3706 *ts, u8 level)
{
	struct rmi_device *rmi_dev = ts->xport->rmi_dev;
	u16 addr = ts->f12_control + S3706_F12_CTRL11;
	u8 ctrl[13], noise;
	int ret;

	if (!level && !ts->game_enabled)
		return 0;
	if (!ts->f54_command)
		return -EOPNOTSUPP;

	/* Control 11 is a single packet. Keep its factory filter setting. */
	ret = rmi_read_block(rmi_dev, addr, ctrl, sizeof(ctrl));
	if (ret)
		return ret;
	if (!ts->game_enabled)
		ts->default_noise = ctrl[12];
	noise = level ?: ts->default_noise;
	if (ctrl[12] != noise) {
		ctrl[12] = noise;
		ret = rmi_write_block(rmi_dev, addr, ctrl, sizeof(ctrl));
		if (ret)
			return ret;
		ts->update_pending = true;
	}
	ts->game_enabled = !!level;
	return 0;
}

static int s3706_set_direction(struct rmi_s3706 *ts, u8 direction)
{
	struct rmi_device *rmi_dev = ts->xport->rmi_dev;
	u8 mask = s3706_corner_masks[direction];
	u8 size;
	int ret;

	if (ts->corner_mask == mask && !ts->restore)
		return 0;

	/* Clear the old corners before selecting the new orientation. */
	ts->corner_mask = 0;
	ret = rmi_write(rmi_dev, S3706_F51_CORNERS, 0);
	if (ret)
		return ret;
	ret = rmi_write(rmi_dev, S3706_F51_CORNERS, mask);
	if (ret)
		return ret;
	ret = rmi_write(rmi_dev, S3706_F51_GRIP_MODE, mask == 0x03 ? 0x67 : 0x6f);
	if (ret)
		return ret;
	ret = rmi_read(rmi_dev, S3706_F51_CORNER_SIZE, &size);
	if (ret)
		return ret;
	if (ts->f54_command && size != 0x28) {
		ret = rmi_write(rmi_dev, S3706_F51_EDGE_SIZE, 0x0f);
		if (ret)
			return ret;
		ret = rmi_write(rmi_dev, S3706_F51_CORNER_SIZE, 0x28);
		if (ret)
			return ret;
		ts->update_pending = true;
	}

	ts->corner_mask = mask;
	return 0;
}

static int s3706_sync(struct rmi_s3706 *ts, bool suspend)
{
	const struct s3706_settings *cfg = &s3706_settings;
	struct rmi_device *rmi_dev = ts->xport->rmi_dev;
	bool idle = ts->blanked || suspend;
	bool wake = !suspend || device_may_wakeup(ts->xport->dev);
	enum s3706_proximity_mode proximity = ts->proximity && !idle ?
					      cfg->proximity : S3706_PROXIMITY_OFF;
	bool hold = cfg->hold && wake && !cfg->pocket;
	bool gestures = idle && wake && !cfg->pocket &&
			(hold || (cfg->enabled && cfg->gestures));
	u8 ctrl;
	int ret;

	lockdep_assert_held(&s3706_lock);
	ret = rmi_read(rmi_dev, ts->f01_control, &ctrl);
	if (ret)
		return ret;

	/* Leave F01 awake while programming F12 and the custom page. */
	ctrl &= ~(GENMASK(2, 0) | BIT(5));
	ctrl |= BIT(7) | (cfg->charging ? BIT(5) : 0) |
		(proximity == S3706_PROXIMITY_ON ? BIT(2) : 0);
	ret = rmi_write(rmi_dev, ts->f01_control, ctrl);
	if (ret)
		return ret;

	if (ts->f51_data) {
		ret = s3706_proximity_mode(ts, proximity);
		if (ret)
			return ret;
		if (ts->hold_armed != hold || ts->restore || (hold && !idle && ts->gesture_mode)) {
			ret = s3706_update_hold(ts, hold);
			if (ret)
				return ret;
			if (hold && !idle && !ts->down && ts->f54_command)
				ts->update_pending = true;
		}
		if (ts->gesture_mode != gestures || ts->restore) {
			ret = s3706_set_gesture_mode(ts, gestures);
			if (ret)
				return ret;
		}
		if (idle) {
			ts->corner_mask = 0;
		} else {
			ret = s3706_set_direction(ts, cfg->direction);
			if (ret)
				return ret;
		}
	}

	if (!idle) {
		ret = s3706_set_game_noise(ts, cfg->game_noise);
		if (ret)
			return ret;
		if (ts->update_pending) {
			ret = s3706_force_update(ts);
			if (ret)
				return ret;
		}
	}

	if (idle && !ts->gesture_mode)
		ret = rmi_write(rmi_dev, ts->f01_control, ctrl | BIT(0));
	if (!ret)
		ts->restore = false;
	return ret;
}

static int s3706_panel_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	struct rmi_s3706 *ts = container_of(nb, struct rmi_s3706, panel);
	int ret;

	guard(mutex)(&s3706_lock);
	if (ts != s3706_active)
		return NOTIFY_DONE;
	ts->blanked = event != MSM_DPU_PANEL_ON;
	if (!ts->suspended) {
		ret = s3706_sync(ts, false);
		if (ret)
			dev_warn_ratelimited(ts->xport->dev, "panel mode failed: %d\n", ret);
	}
	return NOTIFY_OK;
}

static void s3706_panel_unregister(void *data)
{
	struct rmi_s3706 *ts = data;

	samsung_oneplus_panel_unregister_notifier(&ts->panel);
}

static unsigned int s3706_gesture_id(const u8 *event, u8 swipe)
{
	switch (event[0]) {
	case 0x03:
		return S3706_DOUBLE_TAP;
	case 0x07:
		switch (swipe) {
		case 0x41:
			return S3706_SWIPE_RIGHT;
		case 0x42:
			return S3706_SWIPE_LEFT;
		case 0x44:
			return S3706_SWIPE_DOWN;
		case 0x48:
			return S3706_SWIPE_UP;
		case 0x80:
			return S3706_DOUBLE_SWIPE;
		}
		break;
	case 0x08:
		return S3706_CIRCLE;
	case 0x0a:
		switch (event[2]) {
		case 1:
			return S3706_V_DOWN;
		case 2:
			return S3706_V_UP;
		case 4:
			return S3706_V_RIGHT;
		case 8:
			return S3706_V_LEFT;
		}
		break;
	case 0x0b:
		switch (get_unaligned_le16(event + 2)) {
		case 'm':
			return S3706_M;
		case 's':
			return S3706_S;
		case 'w':
			return S3706_W;
		}
		break;
	case 0x10:
		return S3706_SINGLE_TAP;
	}

	return 0;
}

static void s3706_emit_key(struct input_dev *input, unsigned int key)
{
	input_report_key(input, key, 1);
	input_sync(input);
	input_report_key(input, key, 0);
	input_sync(input);
}

static void s3706_report_gesture(struct rmi_s3706 *ts, const u8 *event)
{
	struct rmi_device *rmi_dev = ts->xport->rmi_dev;
	unsigned int id, i, clockwise;
	u8 points[25];
	u16 xy[12];

	if (!s3706_settings.enabled || s3706_settings.pocket ||
	    rmi_read_block(rmi_dev, ts->f51_data, points, sizeof(points)))
		return;

	id = s3706_gesture_id(event, points[24]);
	if (!id || !s3706_keycodes[id] || !(s3706_settings.gestures & BIT(id)))
		return;

	for (i = 0; i < ARRAY_SIZE(xy); i++)
		xy[i] = get_unaligned_le16(points + 2 * i);
	clockwise = (points[24] & BIT(4)) ? 1 : (points[24] & BIT(5)) ? 0 : 2;
	scnprintf(ts->coordinate, sizeof(ts->coordinate),
		  "%u,%u:%u,%u:%u,%u:%u,%u:%u,%u:%u,%u:%u,%u\n",
		  id, xy[0], xy[1], xy[2], xy[3], xy[4], xy[5],
		  xy[6], xy[7], xy[8], xy[9], xy[10], xy[11], clockwise);

	pm_wakeup_event(ts->xport->dev, 500);
	s3706_emit_key(ts->input, s3706_keycodes[id]);
}

bool rmi_s3706_attention(struct rmi_device *rmi_dev)
{
	struct rmi_s3706 *ts = rmi_dev->xport->s3706;
	u8 event[5];

	if (!ts)
		return false;

	guard(mutex)(&s3706_lock);
	if (s3706_active != ts || !ts->f51_data)
		return false;
	if (!ts->gesture_mode && !ts->hold_armed)
		return ts->blanked;

	if (!rmi_read_block(rmi_dev, ts->f12_data + S3706_F12_DATA4, event, sizeof(event))) {
		if (ts->hold_armed && (event[0] == S3706_HOLD_DOWN || event[0] == S3706_HOLD_UP))
			s3706_hold_irq(ts, event[0] == S3706_HOLD_DOWN);
		else if (ts->gesture_mode)
			s3706_report_gesture(ts, event);
	}
	return ts->gesture_mode || ts->blanked;
}

enum s3706_control {
	S3706_CONTROL_MASTER,
	S3706_CONTROL_MASK,
	S3706_CONTROL_SWITCH,
	S3706_CONTROL_HOLD,
	S3706_CONTROL_DIRECTION,
	S3706_CONTROL_EDGE,
	S3706_CONTROL_GAME,
	S3706_CONTROL_CHARGING,
	S3706_CONTROL_PROXIMITY,
	S3706_CONTROL_GESTURE,
};

struct s3706_node {
	const char *name;
	enum s3706_control control;
	unsigned int gesture;
};

static const struct s3706_node s3706_nodes[] = {
	{ "gesture_enable", S3706_CONTROL_MASTER },
	{ "double_tap_enable_indep", S3706_CONTROL_MASK },
	{ "gesture_switch", S3706_CONTROL_SWITCH },
	{ "touch_hold", S3706_CONTROL_HOLD },
	{ "fp_enable", S3706_CONTROL_HOLD },
	{ "charge_detect", S3706_CONTROL_CHARGING },
	{ "fd_enable", S3706_CONTROL_PROXIMITY },
	{ "game_switch_enable", S3706_CONTROL_GAME },
	{ "tpedge_limit_enable", S3706_CONTROL_EDGE },
	{ "oppo_tp_limit_enable", S3706_CONTROL_EDGE },
	{ "oplus_tp_limit_enable", S3706_CONTROL_EDGE },
	{ "oppo_tp_direction", S3706_CONTROL_DIRECTION },
	{ "oplus_tp_direction", S3706_CONTROL_DIRECTION },
	{ "double_tap_enable", S3706_CONTROL_GESTURE, S3706_DOUBLE_TAP },
	{ "single_tap_enable", S3706_CONTROL_GESTURE, S3706_SINGLE_TAP },
	{ "double_swipe_enable", S3706_CONTROL_GESTURE, S3706_DOUBLE_SWIPE },
	{ "down_arrow_enable", S3706_CONTROL_GESTURE, S3706_V_UP },
	{ "left_arrow_enable", S3706_CONTROL_GESTURE, S3706_V_RIGHT },
	{ "right_arrow_enable", S3706_CONTROL_GESTURE, S3706_V_LEFT },
	{ "letter_m_enable", S3706_CONTROL_GESTURE, S3706_M },
	{ "letter_o_enable", S3706_CONTROL_GESTURE, S3706_CIRCLE },
	{ "letter_s_enable", S3706_CONTROL_GESTURE, S3706_S },
	{ "letter_w_enable", S3706_CONTROL_GESTURE, S3706_W },
};

static int s3706_coordinate_show(struct seq_file *m, void *data)
{
	guard(mutex)(&s3706_lock);
	if (s3706_active)
		seq_puts(m, s3706_active->coordinate);
	return 0;
}

static ssize_t s3706_control_read(struct file *file, char __user *buf,
				  size_t len, loff_t *pos)
{
	const struct s3706_node *node = pde_data(file_inode(file));
	const struct s3706_settings *cfg = &s3706_settings;
	unsigned int v;
	char text[16];
	int n;

	scoped_guard(mutex, &s3706_lock) {
		switch (node->control) {
		case S3706_CONTROL_MASTER:
			v = cfg->enabled;
			break;
		case S3706_CONTROL_MASK:
			v = cfg->gestures;
			break;
		case S3706_CONTROL_SWITCH:
			v = cfg->pocket;
			break;
		case S3706_CONTROL_HOLD:
			v = cfg->hold;
			break;
		case S3706_CONTROL_DIRECTION:
			v = cfg->direction;
			break;
		case S3706_CONTROL_EDGE:
			v = cfg->edge;
			break;
		case S3706_CONTROL_GAME:
			v = cfg->game_noise;
			break;
		case S3706_CONTROL_PROXIMITY:
			v = cfg->proximity;
			break;
		case S3706_CONTROL_CHARGING:
			v = cfg->charging;
			break;
		case S3706_CONTROL_GESTURE:
			v = !!(cfg->gestures & BIT(node->gesture));
			break;
		default:
			return -EINVAL;
		}
	}

	n = scnprintf(text, sizeof(text), node->control == S3706_CONTROL_MASK ? "%x\n" : "%u\n", v);
	return simple_read_from_buffer(buf, len, pos, text, n);
}

static u32 s3706_legacy_mask(const u8 *value)
{
	static const u8 mapping[] = {
		S3706_V_UP, S3706_DOUBLE_SWIPE, 0, S3706_V_LEFT,
		S3706_V_RIGHT, 0, S3706_CIRCLE, S3706_DOUBLE_TAP,
		S3706_S, S3706_M, S3706_W, S3706_SINGLE_TAP,
	};
	u32 raw = get_unaligned_le16(value);
	u32 mask = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(mapping); i++)
		if (mapping[i] && (raw & BIT(i)))
			mask |= BIT(mapping[i]);

	return mask;
}

static ssize_t s3706_control_write(struct file *file, const char __user *buf,
				   size_t len, loff_t *pos)
{
	const struct s3706_node *node = pde_data(file_inode(file));
	struct s3706_settings *cfg = &s3706_settings;
	struct s3706_settings previous;
	char text[16] = {};
	bool legacy;
	bool hex = node->control == S3706_CONTROL_GAME || node->control == S3706_CONTROL_EDGE;
	u32 v;
	int ret;

	if (!len || len >= sizeof(text))
		return -EINVAL;
	if (copy_from_user(text, buf, len))
		return -EFAULT;
	legacy = node->control == S3706_CONTROL_MASTER && len == 2 &&
		 !((text[0] == '0' || text[0] == '1') && text[1] == '\n') &&
		 !(text[1] & 0x70) && (text[1] != '\n' || !isdigit(text[0]));
	if (legacy)
		v = s3706_legacy_mask(text);
	else if (kstrtou32(text, hex ? 16 : 0, &v))
		return -EINVAL;

	guard(mutex)(&s3706_lock);
	previous = *cfg;
	switch (node->control) {
	case S3706_CONTROL_MASTER:
		if ((legacy && v) || v > 1)
			cfg->gestures = v;
		cfg->enabled = v || (legacy && (text[1] & BIT(7)));
		break;
	case S3706_CONTROL_MASK:
		cfg->gestures = v;
		cfg->enabled = !!v;
		break;
	case S3706_CONTROL_SWITCH:
		cfg->pocket = v >= 2;
		break;
	case S3706_CONTROL_HOLD:
		if (v > 2)
			return -EINVAL;
		cfg->hold = v;
		break;
	case S3706_CONTROL_DIRECTION:
		if (v >= ARRAY_SIZE(s3706_corner_masks))
			return -EINVAL;
		cfg->direction = v;
		break;
	case S3706_CONTROL_EDGE:
		if (v > 0x1f)
			return -EINVAL;
		/* The 18857 firmware selects its grip profile by direction. */
		cfg->edge = v;
		if (s3706_active)
			s3706_active->corner_mask = 0;
		break;
	case S3706_CONTROL_GAME:
		if (v > U8_MAX)
			return -EINVAL;
		if (v && s3706_active && !s3706_active->f54_command)
			return -EOPNOTSUPP;
		cfg->game_noise = v;
		break;
	case S3706_CONTROL_PROXIMITY:
		if (v > S3706_PROXIMITY_STANDBY)
			return -EINVAL;
		if (s3706_active && !s3706_active->proximity)
			return -ENODEV;
		cfg->proximity = v;
		break;
	case S3706_CONTROL_CHARGING:
		cfg->charging = !!v;
		break;
	case S3706_CONTROL_GESTURE:
		if (v) {
			cfg->gestures |= BIT(node->gesture);
			cfg->enabled = true;
		} else {
			cfg->gestures &= ~BIT(node->gesture);
		}
		break;
	}

	if (s3706_active && !s3706_active->suspended) {
		if (!s3706_active->f51_data && node->control != S3706_CONTROL_CHARGING)
			ret = -ENODEV;
		else
			ret = s3706_sync(s3706_active, false);
		if (ret) {
			*cfg = previous;
			s3706_active->restore = true;
			return ret;
		}
	}
	return len;
}

static const struct proc_ops s3706_control_ops = {
	.proc_read = s3706_control_read,
	.proc_write = s3706_control_write,
	.proc_lseek = default_llseek,
};

static void s3706_create_controls(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(s3706_nodes); i++)
		proc_create_data(s3706_nodes[i].name, 0664, s3706_proc,
				 &s3706_control_ops, (void *)&s3706_nodes[i]);
	proc_create_single("event_num", 0444, s3706_proc, s3706_event_show);
	proc_create_single("fd_touch_count", 0444, s3706_proc, s3706_touch_count_show);
	proc_create_single("coordinate", 0444, s3706_proc, s3706_coordinate_show);
}

void rmi_s3706_init(void)
{
	if (!IS_ENABLED(CONFIG_PROC_FS) || !of_machine_is_compatible("oneplus,guacamoleb"))
		return;

	s3706_proc = proc_mkdir("touchpanel", NULL);
	if (!s3706_proc)
		return;
	proc_set_user(s3706_proc, GLOBAL_ROOT_UID, KGIDT_INIT(1000));
	proc_create("tp_fw_update", 0200, s3706_proc, &s3706_fw_ops);
	s3706_create_controls();
}

void rmi_s3706_exit(void)
{
	proc_remove(s3706_proc);
}

int rmi_s3706_prepare(struct rmi_transport_dev *xport)
{
	struct device *dev = xport->dev;
	struct rmi_s3706 *ts;

	if (!of_device_is_compatible(dev->of_node, "syna,rmi4-s3706b") ||
	    !of_machine_is_compatible("oneplus,guacamoleb"))
		return 0;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->fingerprint = devm_gf9508_get(dev);
	if (IS_ERR(ts->fingerprint))
		return dev_err_probe(dev, PTR_ERR(ts->fingerprint),
				     "failed to get optical fingerprint sensor\n");

	ts->xport = xport;
	xport->s3706 = ts;
	return devm_device_add_group(dev, &s3706_group);
}

static void s3706_unbind(void *data)
{
	guard(mutex)(&s3706_lock);
	if (s3706_active == data) {
		s3706_report_hold(s3706_active, false);
		s3706_active = NULL;
	}
}

int rmi_s3706_bind(struct rmi_device *rmi_dev, struct input_dev *input)
{
	struct rmi_s3706 *ts = rmi_dev->xport->s3706;
	struct rmi_driver_data *data = dev_get_drvdata(&rmi_dev->dev);
	struct rmi_function *f12, *f51, *f54;
	int ret, i;

	if (!ts)
		return 0;
	f12 = rmi_find_function(rmi_dev, 0x12);
	if (!f12 || !f12->dev.driver)
		return dev_err_probe(&rmi_dev->dev, -ENODEV, "missing S3706B touch function\n");

	f51 = rmi_find_function(rmi_dev, 0x51);
	if (f51 && (f51->fd.data_base_addr & 0xff00) == S3706_F51_PAGE)
		ts->f51_data = f51->fd.data_base_addr;

	f54 = rmi_find_function(rmi_dev, 0x54);
	ts->f54_command = f54 && !f54->dev.driver ? f54->fd.command_base_addr : 0;
	ts->game_enabled = false;
	ts->update_pending = false;

	ts->panel.notifier_call = s3706_panel_notify;
	ret = samsung_oneplus_panel_register_notifier(&ts->panel);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(&rmi_dev->dev, s3706_panel_unregister, ts);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(&rmi_dev->dev, s3706_unbind, ts);
	if (ret)
		return ret;

	guard(mutex)(&s3706_lock);
	ts->input = input;
	ts->f01_control = data->f01_container->fd.control_base_addr;
	ts->f12_control = f12->fd.control_base_addr;
	ts->f12_data = f12->fd.data_base_addr;
	ts->f01_query = data->f01_container->fd.query_base_addr;
	ts->f01_status = data->f01_container->fd.data_base_addr;
	if (data->f34_container)
		ts->f34_control = data->f34_container->fd.control_base_addr;
	ts->suspended = false;
	s3706_active = ts;
	input->name = "touchpanel";
	for (i = 0; i < ARRAY_SIZE(s3706_keycodes); i++)
		if (s3706_keycodes[i])
			input_set_capability(input, EV_KEY, s3706_keycodes[i]);

	if (s3706_check_pending) {
		s3706_check_pending = false;
		ret = s3706_check_firmware(ts);
		if (ret)
			dev_warn(ts->xport->dev, "firmware check failed: %d\n", ret);
	}

	ts->blanked = samsung_oneplus_panel_get_power_state() != MSM_DPU_PANEL_ON;
	return 0;
}

void rmi_s3706_restore(struct rmi_device *rmi_dev)
{
	struct rmi_s3706 *ts = rmi_dev->xport->s3706;
	int ret;

	if (!ts)
		return;
	guard(mutex)(&s3706_lock);
	if (ts != s3706_active)
		return;

	/* F01 configuration restores defaults at probe and after reset. */
	s3706_report_hold(ts, false);
	ts->restore = true;
	ret = s3706_sync(ts, ts->suspended);
	if (ret)
		dev_warn(ts->xport->dev, "restore mode failed: %d\n", ret);
}

int rmi_s3706_pm(struct rmi_device *rmi_dev, bool suspend)
{
	struct rmi_s3706 *ts = rmi_dev->xport->s3706;
	int ret;

	guard(mutex)(&s3706_lock);
	if (!suspend)
		ts->restore = true;
	ret = s3706_sync(ts, suspend);
	if (!ret || !suspend)
		ts->suspended = suspend;
	return ret;
}
