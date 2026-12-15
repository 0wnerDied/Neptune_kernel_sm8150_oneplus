// SPDX-License-Identifier: GPL-2.0
// Samsung S6SY761 Touchscreen device driver
//
// Copyright (c) 2017 Samsung Electronics Co., Ltd.
// Copyright (c) 2017 Andi Shyti <andi@etezian.org>

#include <drm/drm_panel.h>
#include <drm/oplus_display.h>
#include <drm/panel-samsung-oneplus.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/cache.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input/goodix-gf9508.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/oneplus/guacamole.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/proc_fs.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/uaccess.h>
#include <linux/uidgid.h>
#include <linux/workqueue.h>

/* commands */
#define S6SY761_SENSE_ON		0x10
#define S6SY761_SENSE_OFF		0x11
#define S6SY761_SOFT_RESET		0x12
#define S6SY761_TOUCH_FUNCTION		0x30 /* R/W for get/set */
#define S6SY761_CHARGER_MODE		0x32
#define S6SY761_WAKEUP_GESTURE_MODE	0x39
#define S6SY761_SENSITIVITY_CTRL	0x3f
#define S6SY761_CMD_REFRESH_RATE_SWITCH	0x40
#define S6SY761_TOUCH_HOLD_SWITCH	0x43
#define S6SY761_PROXIMITY_CALIBRATE	0x44
#define S6SY761_GAME_MODE		0x45
#define S6SY761_CMD_WET_SWITCH		0x4b
#define S6SY761_FIRMWARE_INTEGRITY	0x21
#define S6SY761_PANEL_INFO		0x23
#define S6SY761_DEVICE_ID		0x52
#define S6SY761_BOOT_STATUS		0x55
#define S6SY761_READ_ONE_EVENT		0x60
#define S6SY761_READ_ALL_EVENT		0x61
#define S6SY761_CLEAR_EVENT_STACK	0x62
#define S6SY761_READ_GESTURE_EVENT	0x63
#define S6SY761_CMD_DISABLE_GESTURE	0x65
#define S6SY761_IMAGE_VERSION		0xa5
#define S6SY761_CMD_GRIP_ZONE		0xaa
#define S6SY761_CMD_PORTRAIT_CORNER	0xab
#define S6SY761_CMD_LANDSCAPE_CORNER	0xac
#define S6SY761_CMD_GRIPMODE_SWITCH	0xad
#define S6SY761_CMD_EDGE_SCREEN		0xbe
#define S6SY761_CMD_ELIMINATION		0xbf
#define S6SY761_APPLICATION_MODE	0xe4
#define S6SY761_PROXIMITY_ENABLE	0xee

/* events */
#define S6SY761_EVENT_ERROR		0x01
#define S6SY761_EVENT_INFO		0x02
#define S6SY761_EVENT_VENDOR_INFO	0x07

/* info */
#define S6SY761_INFO_BOOT_COMPLETE	0x00
#define S6SY761_ERROR_QUEUE_FULL	0x01
#define S6SY761_ERROR_ESD		0x02
#define S6SY761_INFO_PROXIMITY		0x6a
#define S6SY761_INFO_TOUCH_HOLD		0x6b
#define S6SY761_TOUCH_HOLD_ENABLE	BIT(0)
#define S6SY761_PROXIMITY_STATUS_NEAR	0x00
#define S6SY761_PROXIMITY_STATUS_FAR	0x2e

/* firmware status */
#define S6SY761_FW_OK			BIT(7)
#define S6SY761_FW_HEADER_SIZE		64
#define S6SY761_FW_SIZE_OFFSET		8
#define S6SY761_FW_VERSION_OFFSET	16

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
#define S6SY761_EVENT_ID_GESTURE	0x02

/* firmware gesture ids */
#define S6SY761_GESTURE_ID_DOUBLECLICK	0x00
#define S6SY761_GESTURE_ID_UP_V		0x01
#define S6SY761_GESTURE_ID_DOWN_V	0x02
#define S6SY761_GESTURE_ID_LEFT_V	0x03
#define S6SY761_GESTURE_ID_RIGHT_V	0x04
#define S6SY761_GESTURE_ID_O		0x05
#define S6SY761_GESTURE_ID_UP		0x06
#define S6SY761_GESTURE_ID_DOWN		0x07
#define S6SY761_GESTURE_ID_LEFT		0x08
#define S6SY761_GESTURE_ID_RIGHT	0x09
#define S6SY761_GESTURE_ID_M		0x0a
#define S6SY761_GESTURE_ID_W		0x0b
#define S6SY761_GESTURE_ID_DOUBLE_LINE	0x0c
#define S6SY761_GESTURE_ID_SINGLE_TAP	0x0e
#define S6SY761_GESTURE_ID_S		0x0f

/* coordinate report gesture types */
#define S6SY761_GESTURE_TYPE_UNKNOWN		0
#define S6SY761_GESTURE_TYPE_DOUBLE_TAP		1
#define S6SY761_GESTURE_TYPE_UP_VEE		2
#define S6SY761_GESTURE_TYPE_DOWN_VEE		3
#define S6SY761_GESTURE_TYPE_LEFT_VEE		4
#define S6SY761_GESTURE_TYPE_RIGHT_VEE		5
#define S6SY761_GESTURE_TYPE_CIRCLE		6
#define S6SY761_GESTURE_TYPE_DOUBLE_SWIPE	7
#define S6SY761_GESTURE_TYPE_L2R_SWIPE		8
#define S6SY761_GESTURE_TYPE_R2L_SWIPE		9
#define S6SY761_GESTURE_TYPE_U2D_SWIPE		10
#define S6SY761_GESTURE_TYPE_D2U_SWIPE		11
#define S6SY761_GESTURE_TYPE_M			12
#define S6SY761_GESTURE_TYPE_W			13
#define S6SY761_GESTURE_TYPE_S			14
#define S6SY761_GESTURE_TYPE_SINGLE_TAP		15

/* OOS 12 / LineageOS 24.0 TouchscreenGesture keycodes (kGestureStartKey = 246) */
#define S6SY761_KEY_GESTURE_START	246
#define S6SY761_KEY_GESTURE_DOUBLE_TAP	(S6SY761_KEY_GESTURE_START + 1)
#define S6SY761_KEY_GESTURE_UP_VEE	(S6SY761_KEY_GESTURE_START + 2)
#define S6SY761_KEY_GESTURE_DOWN_VEE	(S6SY761_KEY_GESTURE_START + 3)
#define S6SY761_KEY_GESTURE_LEFT_VEE	(S6SY761_KEY_GESTURE_START + 4)
#define S6SY761_KEY_GESTURE_RIGHT_VEE	(S6SY761_KEY_GESTURE_START + 5)
#define S6SY761_KEY_GESTURE_CIRCLE	(S6SY761_KEY_GESTURE_START + 6)
#define S6SY761_KEY_GESTURE_TWO_SWIPE	(S6SY761_KEY_GESTURE_START + 7)
#define S6SY761_KEY_GESTURE_L2R_SWIPE	(S6SY761_KEY_GESTURE_START + 8)
#define S6SY761_KEY_GESTURE_R2L_SWIPE	(S6SY761_KEY_GESTURE_START + 9)
#define S6SY761_KEY_GESTURE_U2D_SWIPE	(S6SY761_KEY_GESTURE_START + 10)
#define S6SY761_KEY_GESTURE_D2U_SWIPE	(S6SY761_KEY_GESTURE_START + 11)
#define S6SY761_KEY_GESTURE_M		(S6SY761_KEY_GESTURE_START + 12)
#define S6SY761_KEY_GESTURE_W		(S6SY761_KEY_GESTURE_START + 13)
#define S6SY761_KEY_GESTURE_FP_DOWN	(S6SY761_KEY_GESTURE_START + 14)
#define S6SY761_KEY_GESTURE_FP_UP	(S6SY761_KEY_GESTURE_START + 15)
#define S6SY761_KEY_GESTURE_SINGLE_TAP	(S6SY761_KEY_GESTURE_START + 16)
#define S6SY761_KEY_GESTURE_S		(S6SY761_KEY_GESTURE_START + 18)

#define S6SY761_GESTURE_COORD_LEN	18
#define S6SY761_WAKEUP_MS		500
#define S6SY761_SINGLE_TAP_DELAY_MS	220
#define S6SY761_SINGLE_TAP_WAKEUP_MS	350
#define S6SY761_DOUBLE_TAP_US		500000
#define S6SY761_TAP_SLOP_X		220
#define S6SY761_TAP_SLOP_Y		260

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
#define S6SY761_AVDD_ACTIVE_LOAD_UA	30000
#define S6SY761_AVDD_LPWG_LOAD_UA	0

enum s6sy761_regulators {
	S6SY761_REGULATOR_VDD,
	S6SY761_REGULATOR_AVDD,
};

enum s6sy761_hold_command {
	S6SY761_HOLD_DISABLE,
	S6SY761_HOLD_ENABLE,
	S6SY761_HOLD_SKIP_RESET,
};

enum s6sy761_proximity_mode {
	S6SY761_PROXIMITY_OFF,
	S6SY761_PROXIMITY_ON,
	S6SY761_PROXIMITY_STANDBY,
};

enum s6sy761_proximity_event {
	S6SY761_PROXIMITY_FAR,
	S6SY761_PROXIMITY_NEAR,
	S6SY761_PROXIMITY_INACTIVE,
};

enum s6sy761_gesture_bit {
	S6SY761_GESTURE_DOUBLE_TAP,
	S6SY761_GESTURE_SINGLE_TAP,
	S6SY761_GESTURE_DOUBLE_SWIPE,
	S6SY761_GESTURE_UP_VEE,
	S6SY761_GESTURE_DOWN_VEE,
	S6SY761_GESTURE_RIGHT_VEE,
	S6SY761_GESTURE_LEFT_VEE,
	S6SY761_GESTURE_L2R_SWIPE,
	S6SY761_GESTURE_R2L_SWIPE,
	S6SY761_GESTURE_U2D_SWIPE,
	S6SY761_GESTURE_D2U_SWIPE,
	S6SY761_GESTURE_M,
	S6SY761_GESTURE_CIRCLE,
	S6SY761_GESTURE_S,
	S6SY761_GESTURE_W,
	S6SY761_GESTURE_COUNT,
};

#define S6SY761_GESTURE_ALL_MASK	GENMASK(S6SY761_GESTURE_COUNT - 1, 0)
#define S6SY761_GESTURE_NODE_COUNT	10

struct s6sy761_data;

struct s6sy761_gesture_node {
	struct s6sy761_data *sdata;
	enum s6sy761_gesture_bit bit;
};

enum s6sy761_grip_control {
	S6SY761_ROTATION,
	S6SY761_DIRECTION,
	S6SY761_LIMIT_ENABLE,
	S6SY761_GRIP_CONTROLS,
};

struct s6sy761_grip_node {
	struct s6sy761_data *sdata;
	enum s6sy761_grip_control control;
};

struct s6sy761_point {
	u16 x;
	u16 y;
};

struct s6sy761_gesture_info {
	u8 type;
	u8 clockwise;
	struct s6sy761_point start;
	struct s6sy761_point end;
	struct s6sy761_point p1;
	struct s6sy761_point p2;
	struct s6sy761_point p3;
	struct s6sy761_point p4;
};

enum s6sy761_fault {
	S6SY761_FAULT_NONE,
	S6SY761_FAULT_WATCHDOG,
	S6SY761_FAULT_ESD,
};

struct s6sy761_data {
	struct i2c_client *client;
	struct regulator_bulk_data regulators[2];
	struct gpio_desc *reset_gpio;
	struct input_dev *input;
	struct input_dev *proximity_input;
	struct touchscreen_properties prop;

	u16 devid;
	u8 tx_channel;
	bool guacamole;
	bool powered;
	bool vdd_enabled;
	int avdd_load_uA;
	bool suspended;
	bool resume_pending;
	bool lpwg_active;
	bool sleep_active;
	bool irq_wake_enabled;
	bool panel_nb_registered;
	struct mutex adapter_rpm_lock; /* Serialize parent adapter RPM ref. */
	bool adapter_rpm_held;
	u32 active_slots;
	enum s6sy761_fault fault;
	struct work_struct recovery_work;
	struct gf9508 *fingerprint;
	struct drm_panel_follower panel_follower;
	struct notifier_block panel_notifier;
	struct workqueue_struct *panel_wq;
	struct work_struct panel_work;
	atomic_t target_panel_state;
	struct notifier_block vrefresh_notifier;
	struct work_struct vrefresh_work;
	atomic_t target_vrefresh;
	bool vrefresh_nb_registered;
	struct notifier_block charger_notifier;
	struct work_struct charger_work;
	bool charger_nb_registered;
	enum msm_dpu_panel_power_state panel_state;
	bool panel_blanked;
	bool hold_enabled;
	bool hold_armed;
	enum s6sy761_proximity_mode proximity_mode;
	u8 proximity_calibration;
	bool skip_reset;
	bool gesture_master;
	u32 gesture_mask;
	u32 gesture_indep_mask;
	bool gesture_switch;
	bool gesture_switch_pending;
	bool glove_mode;
	bool fp_enable;
	u16 fp_x;
	u16 fp_y;
	struct s6sy761_grip_node grip_nodes[S6SY761_GRIP_CONTROLS];
	u8 rotation;
	u8 limit_enable;
	unsigned int reject_point;
	unsigned int game_mode;
	bool charge_detect;
	bool charge_detect_manual;
	spinlock_t coord_lock; /* Protect gesture coordinate string. */
	char coord_buf[128];
	spinlock_t single_tap_lock; /* Protect deferred single-tap gesture state. */
	struct delayed_work single_tap_work;
	struct s6sy761_gesture_info single_tap_info;
	bool single_tap_pending;
	ktime_t last_tap_time;
	u16 last_tap_x;
	u16 last_tap_y;
	bool has_last_tap;
	u32 doze_active_slots;
	ktime_t doze_tap_time;
	u16 doze_tap_start_x;
	u16 doze_tap_start_y;
	u8 doze_tap_tid;
	bool doze_tap_valid;
	struct s6sy761_gesture_node gesture_nodes[S6SY761_GESTURE_NODE_COUNT];

	/* DMA-safe buffers strictly isolated on separate cachelines. */
	u8 i2c_cmd ____cacheline_aligned;
	u8 irq_cmd ____cacheline_aligned;
	u8 first_event[S6SY761_EVENT_SIZE] ____cacheline_aligned;
	u8 rem_events[S6SY761_EVENT_SIZE * (S6SY761_EVENT_COUNT - 1)] ____cacheline_aligned;
	u8 gesture_buf[S6SY761_GESTURE_COORD_LEN] ____cacheline_aligned;
	u8 tx_buf[8] ____cacheline_aligned;
};

/*
 * Direct i2c_transfer into strictly cacheline-isolated DMA-safe buffers
 * avoids SMBus block length limits (>255 bytes) and per-IRQ bounce allocs.
 */
static int s6sy761_read_block(struct s6sy761_data *sdata, u8 reg,
			      u8 *buf, u16 len)
{
	struct i2c_msg msgs[2] = {
		{
			.addr	= sdata->client->addr,
			.flags	= I2C_M_DMA_SAFE,
			.len	= 1,
			.buf	= &sdata->i2c_cmd,
		},
		{
			.addr	= sdata->client->addr,
			.flags	= I2C_M_RD | I2C_M_DMA_SAFE,
			.len	= len,
			.buf	= buf,
		},
	};
	int ret;

	sdata->i2c_cmd = reg;
	ret = i2c_transfer(sdata->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;

	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static int s6sy761_write_tx(struct s6sy761_data *sdata, u16 len)
{
	struct i2c_msg msg = {
		.addr	= sdata->client->addr,
		.flags	= I2C_M_DMA_SAFE,
		.len	= len,
		.buf	= sdata->tx_buf,
	};
	int ret;

	ret = i2c_transfer(sdata->client->adapter, &msg, 1);
	if (ret < 0)
		return ret;

	return ret == 1 ? 0 : -EIO;
}

static int s6sy761_write_cmd(struct s6sy761_data *sdata, u8 reg)
{
	sdata->tx_buf[0] = reg;
	return s6sy761_write_tx(sdata, 1);
}

static int s6sy761_write_irq_cmd(struct s6sy761_data *sdata, u8 reg)
{
	struct i2c_msg msg = {
		.addr	= sdata->client->addr,
		.flags	= I2C_M_DMA_SAFE,
		.len	= 1,
		.buf	= &sdata->irq_cmd,
	};
	int ret;

	sdata->irq_cmd = reg;
	ret = i2c_transfer(sdata->client->adapter, &msg, 1);
	if (ret < 0)
		return ret;

	return ret == 1 ? 0 : -EIO;
}

static int s6sy761_write_u8(struct s6sy761_data *sdata, u8 reg, u8 val)
{
	sdata->tx_buf[0] = reg;
	sdata->tx_buf[1] = val;
	return s6sy761_write_tx(sdata, 2);
}

static int s6sy761_write_u16(struct s6sy761_data *sdata, u8 reg, u16 val)
{
	sdata->tx_buf[0] = reg;
	sdata->tx_buf[1] = val & 0xff;
	sdata->tx_buf[2] = val >> 8;
	return s6sy761_write_tx(sdata, 3);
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
	if (sdata->guacamole) {
		input_report_abs(sdata->input, ABS_MT_WIDTH_MAJOR, major);
	} else {
		input_report_abs(sdata->input, ABS_MT_TOUCH_MINOR, minor);
		input_report_abs(sdata->input, ABS_MT_PRESSURE, z);
	}
}

static void s6sy761_report_release(struct s6sy761_data *sdata,
				   u8 *event, u8 tid)
{
	input_mt_slot(sdata->input, tid);
	input_mt_report_slot_state(sdata->input, MT_TOOL_FINGER, false);
}

static bool s6sy761_handle_coordinates(struct s6sy761_data *sdata, u8 *event)
{
	u8 tid;
	u8 touch_state;

	if (unlikely(!(event[0] & S6SY761_MASK_TID)))
		return false;

	tid = ((event[0] & S6SY761_MASK_TID) >> 2) - 1;
	if (tid >= sdata->input->mt->num_slots)
		return false;

	touch_state = (event[0] & S6SY761_MASK_TOUCH_STATE) >> 6;

	switch (touch_state) {

	case S6SY761_TS_NONE:
		return false;
	case S6SY761_TS_RELEASE:
		if (tid < BITS_PER_TYPE(sdata->active_slots))
			sdata->active_slots &= ~BIT(tid);
		s6sy761_report_release(sdata, event, tid);
		return true;
	case S6SY761_TS_PRESS:
	case S6SY761_TS_MOVE:
		if (tid < BITS_PER_TYPE(sdata->active_slots))
			sdata->active_slots |= BIT(tid);
		s6sy761_report_coordinates(sdata, event, tid);
		return true;
	}

	return false;
}

static bool s6sy761_panel_is_doze(enum msm_dpu_panel_power_state state)
{
	return state == MSM_DPU_PANEL_DOZE_LP1 ||
	       state == MSM_DPU_PANEL_DOZE_LP2;
}

static void s6sy761_reset_doze_tap(struct s6sy761_data *sdata)
{
	sdata->doze_active_slots = 0;
	sdata->doze_tap_valid = false;
}

static void s6sy761_adapter_rpm_get(struct s6sy761_data *sdata)
{
	struct device *parent = sdata->client->adapter->dev.parent;

	if (!parent)
		return;

	guard(mutex)(&sdata->adapter_rpm_lock);
	if (sdata->adapter_rpm_held || READ_ONCE(sdata->panel_blanked))
		return;

	if (!pm_runtime_resume_and_get(parent))
		sdata->adapter_rpm_held = true;
}

static void s6sy761_adapter_rpm_put(struct s6sy761_data *sdata)
{
	struct device *parent = sdata->client->adapter->dev.parent;

	if (!parent)
		return;

	guard(mutex)(&sdata->adapter_rpm_lock);
	if (!sdata->adapter_rpm_held)
		return;

	sdata->adapter_rpm_held = false;
	pm_runtime_mark_last_busy(parent);
	pm_runtime_put_autosuspend(parent);
}

static void s6sy761_release_contacts(struct s6sy761_data *sdata)
{
	struct input_dev *input = sdata->input;

	sdata->active_slots = 0;
	s6sy761_reset_doze_tap(sdata);
	for (int i = 0; i < input->mt->num_slots; i++) {
		input_mt_slot(input, i);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
	}
	input_mt_sync_frame(input);
	input_sync(input);
	s6sy761_adapter_rpm_put(sdata);
}

static void s6sy761_decode_gesture_point(const u8 *buf,
					 struct s6sy761_point *pt)
{
	pt->x = ((u16)buf[0] << 4) | ((buf[2] >> 4) & 0x0f);
	pt->y = ((u16)buf[1] << 4) | (buf[2] & 0x0f);
}

static void s6sy761_order_circle_corners(struct s6sy761_point *pts)
{
	struct s6sy761_point top = pts[0], left = pts[0];
	struct s6sy761_point bottom = pts[0], right = pts[0];

	for (unsigned int i = 1; i < 4; i++) {
		if (pts[i].x > right.x)
			right = pts[i];
		if (pts[i].x < left.x)
			left = pts[i];
		if (pts[i].y > bottom.y)
			bottom = pts[i];
		if (pts[i].y < top.y)
			top = pts[i];
	}

	pts[0] = top;
	pts[1] = left;
	pts[2] = bottom;
	pts[3] = right;
}

static void s6sy761_emit_gesture_key(struct input_dev *input, unsigned int code)
{
	input_report_key(input, code, 1);
	input_sync(input);
	input_report_key(input, code, 0);
	input_sync(input);
}

static void s6sy761_report_gesture_info(struct s6sy761_data *sdata,
					const struct s6sy761_gesture_info *info)
{
	u32 mask = READ_ONCE(sdata->gesture_mask);
	enum s6sy761_gesture_bit bit;
	unsigned int keycode;

	switch (info->type) {
	case S6SY761_GESTURE_TYPE_DOUBLE_TAP:
		bit = S6SY761_GESTURE_DOUBLE_TAP;
		keycode = KEY_WAKEUP;
		break;
	case S6SY761_GESTURE_TYPE_SINGLE_TAP:
		bit = S6SY761_GESTURE_SINGLE_TAP;
		keycode = S6SY761_KEY_GESTURE_SINGLE_TAP;
		break;
	case S6SY761_GESTURE_TYPE_UP_VEE:
		bit = S6SY761_GESTURE_UP_VEE;
		keycode = S6SY761_KEY_GESTURE_UP_VEE;
		break;
	case S6SY761_GESTURE_TYPE_DOWN_VEE:
		bit = S6SY761_GESTURE_DOWN_VEE;
		keycode = S6SY761_KEY_GESTURE_DOWN_VEE;
		break;
	case S6SY761_GESTURE_TYPE_LEFT_VEE:
		bit = S6SY761_GESTURE_LEFT_VEE;
		keycode = S6SY761_KEY_GESTURE_LEFT_VEE;
		break;
	case S6SY761_GESTURE_TYPE_RIGHT_VEE:
		bit = S6SY761_GESTURE_RIGHT_VEE;
		keycode = S6SY761_KEY_GESTURE_RIGHT_VEE;
		break;
	case S6SY761_GESTURE_TYPE_CIRCLE:
		bit = S6SY761_GESTURE_CIRCLE;
		keycode = S6SY761_KEY_GESTURE_CIRCLE;
		break;
	case S6SY761_GESTURE_TYPE_DOUBLE_SWIPE:
		bit = S6SY761_GESTURE_DOUBLE_SWIPE;
		keycode = S6SY761_KEY_GESTURE_TWO_SWIPE;
		break;
	case S6SY761_GESTURE_TYPE_L2R_SWIPE:
		bit = S6SY761_GESTURE_L2R_SWIPE;
		keycode = S6SY761_KEY_GESTURE_L2R_SWIPE;
		break;
	case S6SY761_GESTURE_TYPE_R2L_SWIPE:
		bit = S6SY761_GESTURE_R2L_SWIPE;
		keycode = S6SY761_KEY_GESTURE_R2L_SWIPE;
		break;
	case S6SY761_GESTURE_TYPE_U2D_SWIPE:
		bit = S6SY761_GESTURE_U2D_SWIPE;
		keycode = S6SY761_KEY_GESTURE_U2D_SWIPE;
		break;
	case S6SY761_GESTURE_TYPE_D2U_SWIPE:
		bit = S6SY761_GESTURE_D2U_SWIPE;
		keycode = S6SY761_KEY_GESTURE_D2U_SWIPE;
		break;
	case S6SY761_GESTURE_TYPE_M:
		bit = S6SY761_GESTURE_M;
		keycode = S6SY761_KEY_GESTURE_M;
		break;
	case S6SY761_GESTURE_TYPE_S:
		bit = S6SY761_GESTURE_S;
		keycode = S6SY761_KEY_GESTURE_S;
		break;
	case S6SY761_GESTURE_TYPE_W:
		bit = S6SY761_GESTURE_W;
		keycode = S6SY761_KEY_GESTURE_W;
		break;
	default:
		return;
	}

	if (!(mask & BIT(bit)))
		return;

	scoped_guard(spinlock, &sdata->coord_lock)
		scnprintf(sdata->coord_buf, sizeof(sdata->coord_buf),
			  "%u,%u:%u,%u:%u,%u:%u,%u:%u,%u:%u,%u:%u,%u\n",
			  info->type,
			  info->start.x, info->start.y,
			  info->end.x, info->end.y,
			  info->p1.x, info->p1.y,
			  info->p2.x, info->p2.y,
			  info->p3.x, info->p3.y,
			  info->p4.x, info->p4.y,
			  info->clockwise);

	pm_wakeup_event(&sdata->client->dev, S6SY761_WAKEUP_MS);
	s6sy761_emit_gesture_key(sdata->input, keycode);
}

static void s6sy761_cancel_single_tap(struct s6sy761_data *sdata)
{
	scoped_guard(spinlock, &sdata->single_tap_lock)
		sdata->single_tap_pending = false;
	cancel_delayed_work(&sdata->single_tap_work);
}

static void s6sy761_schedule_single_tap(struct s6sy761_data *sdata,
					const struct s6sy761_gesture_info *info)
{
	scoped_guard(spinlock, &sdata->single_tap_lock) {
		sdata->single_tap_info = *info;
		sdata->single_tap_pending = true;
	}
	pm_wakeup_event(&sdata->client->dev, S6SY761_SINGLE_TAP_WAKEUP_MS);
	mod_delayed_work(system_wq, &sdata->single_tap_work,
			 msecs_to_jiffies(S6SY761_SINGLE_TAP_DELAY_MS));
}

static void s6sy761_single_tap_work_fn(struct work_struct *work)
{
	struct s6sy761_data *sdata =
		container_of(to_delayed_work(work), struct s6sy761_data,
			     single_tap_work);
	struct s6sy761_gesture_info info;
	bool emit;

	scoped_guard(spinlock, &sdata->single_tap_lock) {
		emit = sdata->single_tap_pending;
		if (emit) {
			info = sdata->single_tap_info;
			sdata->single_tap_pending = false;
		}
	}
	if (!emit || !READ_ONCE(sdata->panel_blanked) ||
	    !READ_ONCE(sdata->gesture_master) ||
	    READ_ONCE(sdata->gesture_switch))
		return;

	s6sy761_report_gesture_info(sdata, &info);
}

static void s6sy761_handle_doze_tap(struct s6sy761_data *sdata, const u8 *event)
{
	u32 tap_mask = BIT(S6SY761_GESTURE_SINGLE_TAP) |
		       BIT(S6SY761_GESTURE_DOUBLE_TAP);
	u32 mask = READ_ONCE(sdata->gesture_mask);
	u8 tid, touch_state;
	u16 x, y;

	if (unlikely(!(event[0] & S6SY761_MASK_TID)))
		return;

	tid = ((event[0] & S6SY761_MASK_TID) >> 2) - 1;
	if (tid >= sdata->input->mt->num_slots ||
	    tid >= BITS_PER_TYPE(sdata->doze_active_slots))
		return;

	touch_state = (event[0] & S6SY761_MASK_TOUCH_STATE) >> 6;
	x = (event[1] << 4) | ((event[3] & S6SY761_MASK_X) >> 4);
	y = (event[2] << 4) | (event[3] & S6SY761_MASK_Y);

	switch (touch_state) {
	case S6SY761_TS_PRESS:
		if (!sdata->doze_active_slots) {
			ktime_t now = ktime_get_boottime();
			bool gesture_on = READ_ONCE(sdata->gesture_master) &&
					  !READ_ONCE(sdata->gesture_switch);

			if (gesture_on && (mask & BIT(S6SY761_GESTURE_DOUBLE_TAP)) &&
			    sdata->has_last_tap) {
				s64 delta_us = ktime_us_delta(now, sdata->last_tap_time);

				if (delta_us >= 0 && delta_us < S6SY761_DOUBLE_TAP_US &&
				    abs((int)x - (int)sdata->last_tap_x) < S6SY761_TAP_SLOP_X &&
				    abs((int)y - (int)sdata->last_tap_y) < S6SY761_TAP_SLOP_Y) {
					struct s6sy761_gesture_info info = {
						.type = S6SY761_GESTURE_TYPE_DOUBLE_TAP,
						.start = { .x = x, .y = y },
						.end = { .x = x, .y = y },
					};

					s6sy761_cancel_single_tap(sdata);
					sdata->has_last_tap = false;
					sdata->doze_tap_valid = false;
					sdata->doze_active_slots |= BIT(tid);
					s6sy761_report_gesture_info(sdata, &info);
					break;
				}
			}

			sdata->doze_tap_tid = tid;
			sdata->doze_tap_start_x = x;
			sdata->doze_tap_start_y = y;
			sdata->doze_tap_time = now;
			sdata->doze_tap_valid = true;
			if (gesture_on && (mask & tap_mask))
				pm_wakeup_event(&sdata->client->dev,
						S6SY761_WAKEUP_MS);
		} else {
			sdata->doze_tap_valid = false;
		}
		sdata->doze_active_slots |= BIT(tid);
		break;

	case S6SY761_TS_MOVE:
		if (sdata->doze_tap_valid && tid == sdata->doze_tap_tid &&
		    (abs((int)x - (int)sdata->doze_tap_start_x) >= S6SY761_TAP_SLOP_X ||
		     abs((int)y - (int)sdata->doze_tap_start_y) >= S6SY761_TAP_SLOP_Y))
			sdata->doze_tap_valid = false;
		break;

	case S6SY761_TS_RELEASE: {
		struct s6sy761_gesture_info info = {};
		ktime_t now;
		s64 held_us;

		sdata->doze_active_slots &= ~BIT(tid);
		if (!sdata->doze_tap_valid || tid != sdata->doze_tap_tid ||
		    sdata->doze_active_slots) {
			if (!sdata->doze_active_slots)
				sdata->doze_tap_valid = false;
			break;
		}
		sdata->doze_tap_valid = false;

		if (!READ_ONCE(sdata->gesture_master) ||
		    READ_ONCE(sdata->gesture_switch) || !(mask & tap_mask))
			break;

		now = ktime_get_boottime();
		held_us = ktime_us_delta(now, sdata->doze_tap_time);
		if (held_us < 0 || held_us >= 400000 ||
		    abs((int)x - (int)sdata->doze_tap_start_x) >= S6SY761_TAP_SLOP_X ||
		    abs((int)y - (int)sdata->doze_tap_start_y) >= S6SY761_TAP_SLOP_Y)
			break;

		info.type = S6SY761_GESTURE_TYPE_SINGLE_TAP;
		info.start.x = x;
		info.start.y = y;
		info.end = info.start;

		if (mask & BIT(S6SY761_GESTURE_DOUBLE_TAP)) {
			s64 delta_us = ktime_us_delta(now, sdata->last_tap_time);

			if (sdata->has_last_tap && delta_us >= 0 &&
			    delta_us < S6SY761_DOUBLE_TAP_US &&
			    abs((int)x - (int)sdata->last_tap_x) < S6SY761_TAP_SLOP_X &&
			    abs((int)y - (int)sdata->last_tap_y) < S6SY761_TAP_SLOP_Y) {
				s6sy761_cancel_single_tap(sdata);
				info.type = S6SY761_GESTURE_TYPE_DOUBLE_TAP;
				sdata->has_last_tap = false;
			} else {
				sdata->last_tap_time = now;
				sdata->last_tap_x = x;
				sdata->last_tap_y = y;
				sdata->has_last_tap = true;
				if (mask & BIT(S6SY761_GESTURE_SINGLE_TAP)) {
					s6sy761_schedule_single_tap(sdata, &info);
					break;
				}
			}
		}

		s6sy761_report_gesture_info(sdata, &info);
		break;
	}

	default:
		break;
	}
}

static void s6sy761_handle_gesture(struct s6sy761_data *sdata, const u8 *event)
{
	struct s6sy761_gesture_info info = {};
	struct s6sy761_point corners[4];
	u8 *coord = sdata->gesture_buf;
	u8 coord_len = min_t(u8, event[2], S6SY761_GESTURE_COORD_LEN);
	u32 mask = READ_ONCE(sdata->gesture_mask);

	if (!READ_ONCE(sdata->gesture_master) || !mask ||
	    READ_ONCE(sdata->gesture_switch))
		return;

	memset(coord, 0, S6SY761_GESTURE_COORD_LEN);
	if (coord_len) {
		int ret = s6sy761_read_block(sdata, S6SY761_READ_GESTURE_EVENT,
					     coord, coord_len);
		if (ret < 0) {
			dev_warn(&sdata->client->dev,
				 "failed to read gesture coordinates: %d\n", ret);
			coord_len = 0;
		}
	}

	switch (event[1]) {
	case S6SY761_GESTURE_ID_DOUBLECLICK:
		sdata->has_last_tap = false;
		info.type = S6SY761_GESTURE_TYPE_DOUBLE_TAP;
		s6sy761_decode_gesture_point(&coord[0], &info.start);
		info.end = info.start;
		break;
	case S6SY761_GESTURE_ID_SINGLE_TAP:
		info.type = S6SY761_GESTURE_TYPE_SINGLE_TAP;
		s6sy761_decode_gesture_point(&coord[0], &info.start);
		break;
	case S6SY761_GESTURE_ID_RIGHT:
		info.type = S6SY761_GESTURE_TYPE_L2R_SWIPE;
		s6sy761_decode_gesture_point(&coord[0], &info.start);
		s6sy761_decode_gesture_point(&coord[3], &info.end);
		break;
	case S6SY761_GESTURE_ID_LEFT:
		info.type = S6SY761_GESTURE_TYPE_R2L_SWIPE;
		s6sy761_decode_gesture_point(&coord[0], &info.start);
		s6sy761_decode_gesture_point(&coord[3], &info.end);
		break;
	case S6SY761_GESTURE_ID_DOWN:
		info.type = S6SY761_GESTURE_TYPE_U2D_SWIPE;
		s6sy761_decode_gesture_point(&coord[0], &info.start);
		s6sy761_decode_gesture_point(&coord[3], &info.end);
		break;
	case S6SY761_GESTURE_ID_UP:
		info.type = S6SY761_GESTURE_TYPE_D2U_SWIPE;
		s6sy761_decode_gesture_point(&coord[0], &info.start);
		s6sy761_decode_gesture_point(&coord[3], &info.end);
		break;
	case S6SY761_GESTURE_ID_UP_V:
	case S6SY761_GESTURE_ID_DOWN_V:
	case S6SY761_GESTURE_ID_LEFT_V:
	case S6SY761_GESTURE_ID_RIGHT_V:
		if (event[1] == S6SY761_GESTURE_ID_UP_V)
			info.type = S6SY761_GESTURE_TYPE_UP_VEE;
		else if (event[1] == S6SY761_GESTURE_ID_DOWN_V)
			info.type = S6SY761_GESTURE_TYPE_DOWN_VEE;
		else if (event[1] == S6SY761_GESTURE_ID_LEFT_V)
			info.type = S6SY761_GESTURE_TYPE_LEFT_VEE;
		else
			info.type = S6SY761_GESTURE_TYPE_RIGHT_VEE;
		s6sy761_decode_gesture_point(&coord[0], &info.start);
		s6sy761_decode_gesture_point(&coord[3], &info.p1);
		s6sy761_decode_gesture_point(&coord[6], &info.end);
		break;
	case S6SY761_GESTURE_ID_O:
		info.type = S6SY761_GESTURE_TYPE_CIRCLE;
		info.clockwise = event[3] == 0 ? 1 : 0;
		s6sy761_decode_gesture_point(&coord[0], &info.start);
		s6sy761_decode_gesture_point(&coord[3], &corners[0]);
		s6sy761_decode_gesture_point(&coord[6], &corners[1]);
		s6sy761_decode_gesture_point(&coord[9], &corners[2]);
		s6sy761_decode_gesture_point(&coord[12], &corners[3]);
		s6sy761_decode_gesture_point(&coord[15], &info.end);
		s6sy761_order_circle_corners(corners);
		info.p1 = corners[0];
		info.p2 = corners[1];
		info.p3 = corners[2];
		info.p4 = corners[3];
		break;
	case S6SY761_GESTURE_ID_DOUBLE_LINE:
		info.type = S6SY761_GESTURE_TYPE_DOUBLE_SWIPE;
		s6sy761_decode_gesture_point(&coord[0], &info.start);
		s6sy761_decode_gesture_point(&coord[3], &info.end);
		s6sy761_decode_gesture_point(&coord[6], &info.p1);
		s6sy761_decode_gesture_point(&coord[9], &info.p2);
		break;
	case S6SY761_GESTURE_ID_M:
	case S6SY761_GESTURE_ID_W:
		info.type = event[1] == S6SY761_GESTURE_ID_M ?
			    S6SY761_GESTURE_TYPE_M : S6SY761_GESTURE_TYPE_W;
		s6sy761_decode_gesture_point(&coord[0], &info.start);
		s6sy761_decode_gesture_point(&coord[3], &info.p1);
		s6sy761_decode_gesture_point(&coord[6], &info.p2);
		s6sy761_decode_gesture_point(&coord[9], &info.p3);
		s6sy761_decode_gesture_point(&coord[12], &info.end);
		break;
	case S6SY761_GESTURE_ID_S:
		info.type = S6SY761_GESTURE_TYPE_S;
		s6sy761_decode_gesture_point(&coord[0], &info.start);
		s6sy761_decode_gesture_point(&coord[3], &info.p1);
		s6sy761_decode_gesture_point(&coord[6], &info.p2);
		s6sy761_decode_gesture_point(&coord[9], &info.end);
		break;
	default:
		info.type = S6SY761_GESTURE_TYPE_UNKNOWN;
		break;
	}

	if (info.type == S6SY761_GESTURE_TYPE_SINGLE_TAP && coord_len >= 3 &&
	    (mask & BIT(S6SY761_GESTURE_DOUBLE_TAP))) {
		ktime_t now = ktime_get_boottime();
		s64 delta_us = ktime_us_delta(now, sdata->last_tap_time);

		if (sdata->has_last_tap && delta_us >= 0 &&
		    delta_us < S6SY761_DOUBLE_TAP_US &&
		    abs((int)info.start.x - (int)sdata->last_tap_x) < S6SY761_TAP_SLOP_X &&
		    abs((int)info.start.y - (int)sdata->last_tap_y) < S6SY761_TAP_SLOP_Y) {
			s6sy761_cancel_single_tap(sdata);
			info.type = S6SY761_GESTURE_TYPE_DOUBLE_TAP;
			sdata->has_last_tap = false;
		} else {
			sdata->last_tap_time = now;
			sdata->last_tap_x = info.start.x;
			sdata->last_tap_y = info.start.y;
			sdata->has_last_tap = true;
			if (mask & BIT(S6SY761_GESTURE_SINGLE_TAP)) {
				s6sy761_schedule_single_tap(sdata, &info);
				return;
			}
		}
	} else if (info.type != S6SY761_GESTURE_TYPE_UNKNOWN) {
		s6sy761_cancel_single_tap(sdata);
	}

	s6sy761_report_gesture_info(sdata, &info);
}

static void s6sy761_report_proximity(struct s6sy761_data *sdata,
				     enum s6sy761_proximity_event event)
{
	input_event(sdata->proximity_input, EV_MSC, MSC_RAW, event);
	input_sync(sdata->proximity_input);
}

static bool s6sy761_queue_fault(struct s6sy761_data *sdata, const u8 *event)
{
	enum s6sy761_fault fault, pending;
	u8 type;

	if ((event[0] & S6SY761_MASK_EID) != S6SY761_EVENT_ID_STATUS)
		return false;
	type = FIELD_GET(S6SY761_MASK_STATUS_TYPE, event[0]);
	if (type == S6SY761_EVENT_INFO && event[1] == S6SY761_INFO_BOOT_COMPLETE &&
	    event[2] == S6SY761_BS_APPLICATION)
		fault = S6SY761_FAULT_WATCHDOG;
	else if (type == S6SY761_EVENT_ERROR && event[1] == S6SY761_ERROR_ESD)
		fault = S6SY761_FAULT_ESD;
	else
		return false;

	pending = READ_ONCE(sdata->fault);
	if (fault > pending)
		WRITE_ONCE(sdata->fault, fault);
	if (!pending)
		schedule_work(&sdata->recovery_work);
	return true;
}

static void s6sy761_process_event(struct s6sy761_data *sdata, u8 *event,
				  bool *sync_mt)
{
	u8 event_id = event[0] & S6SY761_MASK_EID;
	u8 type = FIELD_GET(S6SY761_MASK_STATUS_TYPE, event[0]);

	if (s6sy761_queue_fault(sdata, event)) {
		s6sy761_release_contacts(sdata);
		*sync_mt = false;
		if (sdata->fingerprint)
			gf9508_report_touch(sdata->fingerprint, false);
		oplus_display_notify_fp_state(sdata->fp_x ?: 720,
					      sdata->fp_y ?: 2728, 0);
		return;
	}
	if (READ_ONCE(sdata->fault))
		return;

	switch (event_id) {

	case S6SY761_EVENT_ID_COORDINATE:
		if (!READ_ONCE(sdata->reject_point)) {
			if (!READ_ONCE(sdata->panel_blanked)) {
				if (s6sy761_handle_coordinates(sdata, event))
					*sync_mt = true;
			} else if (s6sy761_panel_is_doze(READ_ONCE(sdata->panel_state))) {
				s6sy761_handle_doze_tap(sdata, event);
			}
		}
		break;

	case S6SY761_EVENT_ID_STATUS:
		if (type == S6SY761_EVENT_ERROR &&
		    event[1] == S6SY761_ERROR_QUEUE_FULL) {
			s6sy761_release_contacts(sdata);
			*sync_mt = false;
			if (sdata->fingerprint)
				gf9508_report_touch(sdata->fingerprint, false);
			oplus_display_notify_fp_state(sdata->fp_x ?: 720,
						      sdata->fp_y ?: 2728, 0);
		}
		if (type == S6SY761_EVENT_VENDOR_INFO &&
		    event[1] == S6SY761_INFO_PROXIMITY &&
		    READ_ONCE(sdata->proximity_mode) == S6SY761_PROXIMITY_ON &&
		    !READ_ONCE(sdata->panel_blanked)) {
			if (event[2] == S6SY761_PROXIMITY_STATUS_NEAR)
				s6sy761_report_proximity(sdata, S6SY761_PROXIMITY_NEAR);
			else if (event[2] == S6SY761_PROXIMITY_STATUS_FAR)
				s6sy761_report_proximity(sdata, S6SY761_PROXIMITY_FAR);
		}
		if (READ_ONCE(sdata->hold_armed) &&
		    type == S6SY761_EVENT_VENDOR_INFO &&
		    event[1] == S6SY761_INFO_TOUCH_HOLD &&
		    event[2] <= 1) {
			u16 fp_x = ((u16)event[3] << 4) |
				   ((event[5] >> 4) & 0x0f);
			u16 fp_y = ((u16)event[4] << 4) | (event[5] & 0x0f);

			if (!fp_x && !fp_y) {
				fp_x = sdata->fp_x ?: 720;
				fp_y = sdata->fp_y ?: 2728;
			} else {
				sdata->fp_x = fp_x;
				sdata->fp_y = fp_y;
			}
			if (event[2]) {
				s6sy761_cancel_single_tap(sdata);
				sdata->doze_tap_valid = false;
				sdata->has_last_tap = false;
				if (READ_ONCE(sdata->panel_blanked))
					pm_wakeup_event(&sdata->client->dev,
							S6SY761_WAKEUP_MS);
			}
			if (sdata->fingerprint)
				gf9508_report_touch(sdata->fingerprint,
						    event[2]);
			oplus_display_notify_fp_state(fp_x, fp_y, event[2]);
		}
		break;

	case S6SY761_EVENT_ID_GESTURE:
		s6sy761_handle_gesture(sdata, event);
		break;

	default:
		break;
	}
}

static void s6sy761_handle_events(struct s6sy761_data *sdata, u8 n_rem)
{
	bool sync_mt = false;
	u8 i;

	if (sdata->first_event[0])
		s6sy761_process_event(sdata, sdata->first_event, &sync_mt);

	for (i = 0; i < n_rem; i++) {
		u8 *event = &sdata->rem_events[i * S6SY761_EVENT_SIZE];

		if (!event[0])
			break;
		s6sy761_process_event(sdata, event, &sync_mt);
	}

	if (sync_mt) {
		input_mt_sync_frame(sdata->input);
		input_sync(sdata->input);
	}

	if (!READ_ONCE(sdata->panel_blanked) && sdata->active_slots)
		s6sy761_adapter_rpm_get(sdata);
	else
		s6sy761_adapter_rpm_put(sdata);
}

static irqreturn_t s6sy761_irq_handler(int irq, void *dev)
{
	struct s6sy761_data *sdata = dev;
	int ret;
	u8 n_events;

	ret = s6sy761_read_block(sdata, S6SY761_READ_ONE_EVENT,
				 sdata->first_event, S6SY761_EVENT_SIZE);
	if (ret)
		goto read_error;

	if (!sdata->first_event[0])
		return IRQ_HANDLED;
	if (s6sy761_queue_fault(sdata, sdata->first_event))
		goto clear_events;

	n_events = sdata->first_event[7] & S6SY761_MASK_LEFT_EVENTS;
	if (unlikely(n_events > S6SY761_EVENT_COUNT - 1))
		goto clear_events;

	if (n_events) {
		ret = s6sy761_read_block(sdata, S6SY761_READ_ALL_EVENT,
					 sdata->rem_events,
					 n_events * S6SY761_EVENT_SIZE);
		if (ret)
			goto read_error;
	}

	s6sy761_handle_events(sdata, n_events);

	return IRQ_HANDLED;

read_error:
	dev_err_ratelimited(&sdata->client->dev, "failed to read events: %d\n",
			    ret);
clear_events:
	ret = s6sy761_write_irq_cmd(sdata, S6SY761_CLEAR_EVENT_STACK);
	if (ret)
		dev_err_ratelimited(&sdata->client->dev,
				    "failed to clear event stack: %d\n", ret);

	s6sy761_release_contacts(sdata);
	if (sdata->fingerprint)
		gf9508_report_touch(sdata->fingerprint, false);
	oplus_display_notify_fp_state(sdata->fp_x ?: 720,
				      sdata->fp_y ?: 2728, 0);

	return IRQ_HANDLED;
}

static int s6sy761_input_open(struct input_dev *dev)
{
	struct s6sy761_data *sdata = input_get_drvdata(dev);

	if (sdata->suspended || READ_ONCE(sdata->panel_blanked))
		return 0;

	return s6sy761_write_cmd(sdata, S6SY761_SENSE_ON);
}

static bool s6sy761_need_lpwg(const struct s6sy761_data *sdata);

static void s6sy761_input_close(struct input_dev *dev)
{
	struct s6sy761_data *sdata = input_get_drvdata(dev);
	int ret;

	if (sdata->suspended || READ_ONCE(sdata->hold_armed) ||
	    READ_ONCE(sdata->lpwg_active) ||
	    (s6sy761_panel_is_doze(sdata->panel_state) &&
	     s6sy761_need_lpwg(sdata)) ||
	    sdata->proximity_mode == S6SY761_PROXIMITY_ON)
		return;

	ret = s6sy761_write_cmd(sdata, S6SY761_SENSE_OFF);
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

static void s6sy761_set_avdd_load(struct s6sy761_data *sdata, int load_uA)
{
	struct regulator *avdd = sdata->regulators[S6SY761_REGULATOR_AVDD].consumer;
	int ret;

	if (!sdata->powered || sdata->avdd_load_uA == load_uA)
		return;

	ret = regulator_set_load(avdd, load_uA);
	if (ret) {
		dev_warn_ratelimited(&sdata->client->dev,
				     "failed to set AVDD load %d uA: %d\n",
				     load_uA, ret);
		return;
	}

	sdata->avdd_load_uA = load_uA;
}

static int s6sy761_disable_supplies(struct s6sy761_data *sdata)
{
	struct regulator *avdd = sdata->regulators[S6SY761_REGULATOR_AVDD].consumer;
	int ret;

	if (!sdata->powered && !sdata->vdd_enabled)
		return 0;

	if (sdata->vdd_enabled) {
		if (sdata->powered) {
			ret = regulator_disable(avdd);
			if (ret)
				return ret;
			/* The OnePlus panel needs VDD for 5 ms after AVDD falls. */
			fsleep(5000);
		}

		ret = regulator_disable(sdata->regulators[S6SY761_REGULATOR_VDD].consumer);
		if (ret) {
			if (sdata->powered && regulator_enable(avdd)) {
				sdata->avdd_load_uA = -1;
				sdata->powered = false;
				dev_err(&sdata->client->dev, "failed to restore AVDD\n");
			}
			return ret;
		}
		sdata->vdd_enabled = false;
	} else {
		ret = regulator_bulk_disable(ARRAY_SIZE(sdata->regulators), sdata->regulators);
		if (ret)
			return ret;
	}

	sdata->avdd_load_uA = -1;
	sdata->powered = false;
	if (sdata->reset_gpio) {
		ret = gpiod_direction_output(sdata->reset_gpio, 1);
		if (ret)
			dev_warn(&sdata->client->dev, "failed to assert reset: %d\n",
				 ret);
	}

	return 0;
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

static int s6sy761_program_refresh_rate(struct s6sy761_data *sdata,
					unsigned int hz)
{
	return s6sy761_write_u8(sdata, S6SY761_CMD_REFRESH_RATE_SWITCH,
				hz >= 90 ? 90 : 60);
}

static int s6sy761_program_game(struct s6sy761_data *sdata, bool enable)
{
	u8 sensitivity[4] = { [3] = enable ? 0x12 : 0x18 };
	int ret;

	ret = i2c_smbus_write_i2c_block_data(sdata->client, S6SY761_SENSITIVITY_CTRL,
					     sizeof(sensitivity), sensitivity);
	if (ret)
		return ret;

	return s6sy761_write_u8(sdata, S6SY761_GAME_MODE, enable);
}

/* Android uses quarter turns, OxygenOS 12 numbers the two landscape modes. */
static const u8 s6sy761_directions[] = { 0, 1, 0, 2 };

static int s6sy761_apply_edge_limit(struct s6sy761_data *sdata, u8 rotation)
{
	u8 direction = s6sy761_directions[rotation];
	const struct {
		u8 cmd;
		u8 len;
		u8 data[4];
	} grip[] = {
		{ S6SY761_CMD_PORTRAIT_CORNER, 4, { 0x00, 0x3c, 0x01, 0xf4 } },
		{ S6SY761_CMD_LANDSCAPE_CORNER, 4, { 0x00, 0x64, 0x00, 0xc8 } },
		{ S6SY761_CMD_GRIP_ZONE, 2, { 0x00, 0x0a } },
		{ S6SY761_CMD_ELIMINATION, 4, { 0x00, 0x78, 0x02, 0x58 } },
		{ S6SY761_CMD_GRIPMODE_SWITCH, 3, { direction, 0x00, 0x0a } },
		{ S6SY761_CMD_EDGE_SCREEN, 4, { 0x25, 0x83, 0x84, 0x00 } },
	};
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(grip); i++) {
		sdata->tx_buf[0] = grip[i].cmd;
		memcpy(&sdata->tx_buf[1], grip[i].data, grip[i].len);
		ret = s6sy761_write_tx(sdata, 1 + grip[i].len);
		if (ret)
			return ret;
	}

	return s6sy761_write_u8(sdata, S6SY761_CMD_WET_SWITCH, !direction);
}

static int s6sy761_wait_boot_complete(struct s6sy761_data *sdata)
{
	u8 *buf = sdata->first_event;
	ktime_t timeout;
	int ret;

	msleep(70);
	timeout = ktime_add_ms(ktime_get(), 2000);
	for (;;) {
		ret = s6sy761_read_block(sdata, S6SY761_READ_ONE_EVENT,
					 buf, S6SY761_EVENT_SIZE);
		if (!ret) {
			u8 eid = buf[0] & S6SY761_MASK_EID;
			u8 type = FIELD_GET(S6SY761_MASK_STATUS_TYPE, buf[0]);

			if (eid == S6SY761_EVENT_ID_STATUS &&
			    (type == S6SY761_EVENT_INFO ||
			     type == S6SY761_EVENT_VENDOR_INFO) &&
			    (buf[1] == S6SY761_INFO_BOOT_COMPLETE ||
			     buf[1] == 0x10))
				return 0;
		}
		if (!ktime_before(ktime_get(), timeout))
			break;
		msleep(20);
	}

	return ret < 0 ? ret : -ENODEV;
}

static int s6sy761_check_application(struct s6sy761_data *sdata)
{
	int ret;

	ret = i2c_smbus_read_byte_data(sdata->client, S6SY761_BOOT_STATUS);
	if (ret < 0)
		return ret;

	/* for some reasons the device might be stuck in the bootloader */
	if (ret != S6SY761_BS_APPLICATION)
		return -ENODEV;

	ret = i2c_smbus_read_byte_data(sdata->client,
				       S6SY761_FIRMWARE_INTEGRITY);
	if (ret < 0)
		return ret;
	if (!(ret & S6SY761_FW_OK))
		return -ENODEV;

	return 0;
}

static int s6sy761_init_application(struct s6sy761_data *sdata)
{
	int ret;

	ret = s6sy761_check_application(sdata);
	if (ret)
		return ret;

	/* enable touch and palm functionality without wet-mode IRQs */
	ret = s6sy761_write_u16(sdata, S6SY761_TOUCH_FUNCTION,
				S6SY761_MASK_TOUCH | S6SY761_MASK_PALM);
	if (ret)
		return ret;

	s6sy761_program_refresh_rate(sdata, oneplus_panel_get_refresh_rate());

	return 0;
}

static int s6sy761_reinit(struct s6sy761_data *sdata)
{
	int ret;

	ret = s6sy761_wait_boot_complete(sdata);
	return ret ?: s6sy761_init_application(sdata);
}

static int s6sy761_hard_reset(struct s6sy761_data *sdata)
{
	int ret;

	ret = gpiod_direction_output(sdata->reset_gpio, 1);
	if (ret)
		return ret;

	fsleep(5000);
	ret = gpiod_set_value_cansleep(sdata->reset_gpio, 0);
	if (ret)
		return ret;

	return s6sy761_reinit(sdata);
}

static int s6sy761_power_on(struct s6sy761_data *sdata)
{
	struct regulator_bulk_data *supplies = sdata->regulators;
	int ret;

	ret = s6sy761_disable_supplies(sdata);
	if (ret)
		return ret;
	if (oneplus_sm8150_machine()) {
		ret = regulator_enable(supplies[S6SY761_REGULATOR_VDD].consumer);
		if (ret)
			return ret;
		sdata->vdd_enabled = true;

		ret = regulator_enable(supplies[S6SY761_REGULATOR_AVDD].consumer);
		if (ret) {
			s6sy761_power_off(sdata);
			return ret;
		}
	} else {
		ret = regulator_bulk_enable(ARRAY_SIZE(sdata->regulators), supplies);
		if (ret)
			return ret;
	}
	sdata->powered = true;
	s6sy761_set_avdd_load(sdata, S6SY761_AVDD_ACTIVE_LOAD_UA);

	if (sdata->reset_gpio) {
		ret = gpiod_direction_output(sdata->reset_gpio, 0);
		if (ret)
			return ret;
	}

	ret = s6sy761_reinit(sdata);
	if (ret && sdata->reset_gpio)
		ret = s6sy761_hard_reset(sdata);

	return ret;
}

static int s6sy761_program_hold(struct s6sy761_data *sdata, bool enable)
{
	int ret;
	u8 val;

	for (int i = 0; i < 10; i++) {
		/* The touch area setting shares this register with hold. */
		ret = i2c_smbus_read_byte_data(sdata->client,
					       S6SY761_TOUCH_HOLD_SWITCH);
		if (ret < 0)
			return ret;
		val = (ret & ~S6SY761_TOUCH_HOLD_ENABLE) |
		      FIELD_PREP(S6SY761_TOUCH_HOLD_ENABLE, enable);
		ret = s6sy761_write_u8(sdata, S6SY761_TOUCH_HOLD_SWITCH, val);
		if (ret)
			return ret;
		if (!enable)
			break;

		fsleep(10000);
		ret = i2c_smbus_read_byte_data(sdata->client,
					       S6SY761_TOUCH_HOLD_SWITCH);
		if (ret < 0)
			return ret;
		if (ret & S6SY761_TOUCH_HOLD_ENABLE)
			break;
	}
	if (enable && !(ret & S6SY761_TOUCH_HOLD_ENABLE))
		return -ETIMEDOUT;

	WRITE_ONCE(sdata->hold_armed, enable);
	if (!enable && sdata->fingerprint)
		gf9508_report_touch(sdata->fingerprint, false);
	return 0;
}

static int s6sy761_set_app_mode(struct s6sy761_data *sdata, u8 mode)
{
	struct i2c_client *client = sdata->client;
	int ret, status;

	ret = s6sy761_write_u8(sdata, S6SY761_APPLICATION_MODE, mode);
	if (ret)
		return ret;

	ret = read_poll_timeout(i2c_smbus_read_byte_data, status,
				status < 0 || status == mode, 500, 100000,
				true, client, S6SY761_APPLICATION_MODE);
	return ret ?: min(status, 0);
}

static int s6sy761_gesture_mode(struct s6sy761_data *sdata, bool enable)
{
	u8 mode = enable ? S6SY761_APP_LOW_POWER : S6SY761_APP_NORMAL;
	int ret;
	/* The controller can drop a mode change while completing a scan. */
	for (int i = 0; i < 20; i++) {
		ret = s6sy761_write_u16(sdata, S6SY761_WAKEUP_GESTURE_MODE,
					enable ? 0xffff : 0);
		/* The first address after a single tap can be NACKed. */
		if (!enable && !i && ret == -ENXIO) {
			msleep(20);
			continue;
		}
		if (ret)
			return ret;
		ret = s6sy761_write_u8(sdata, S6SY761_APPLICATION_MODE, mode);
		if (ret)
			return ret;

		fsleep(10000);
		ret = i2c_smbus_read_byte_data(sdata->client, S6SY761_APPLICATION_MODE);
		if (ret < 0)
			return ret;
		if (ret == mode)
			return 0;
	}
	return -ETIMEDOUT;
}

static int s6sy761_sync_gesture_switch(struct s6sy761_data *sdata)
{
	int ret;

	lockdep_assert_held(&sdata->input->mutex);
	if (!sdata->gesture_switch_pending)
		return 0;

	s6sy761_cancel_single_tap(sdata);
	sdata->has_last_tap = false;
	ret = s6sy761_write_u8(sdata, S6SY761_CMD_DISABLE_GESTURE,
			       sdata->gesture_switch);
	if (!ret)
		sdata->gesture_switch_pending = false;
	return ret;
}

static int s6sy761_start_lpwg(struct s6sy761_data *sdata)
{
	int ret;

	if (!READ_ONCE(sdata->lpwg_active)) {
		/* Start sensing before programming and verifying gesture mode. */
		ret = s6sy761_write_cmd(sdata, S6SY761_SENSE_ON);
		if (ret)
			return ret;
		ret = s6sy761_gesture_mode(sdata, true);
		if (ret)
			return ret;
		WRITE_ONCE(sdata->lpwg_active, true);
		if (sdata->gesture_switch)
			sdata->gesture_switch_pending = true;
	}

	return s6sy761_sync_gesture_switch(sdata);
}

static void s6sy761_clear_runtime_state(struct s6sy761_data *sdata)
{
	WRITE_ONCE(sdata->hold_armed, false);
	WRITE_ONCE(sdata->lpwg_active, false);
	sdata->sleep_active = false;
	s6sy761_cancel_single_tap(sdata);
	sdata->has_last_tap = false;
	s6sy761_reset_doze_tap(sdata);
	if (sdata->fingerprint)
		gf9508_report_touch(sdata->fingerprint, false);
	oplus_display_notify_fp_state(sdata->fp_x ?: 720,
				      sdata->fp_y ?: 2728, 0);
}

static int s6sy761_soft_reset_locked(struct s6sy761_data *sdata)
{
	int ret;

	s6sy761_clear_runtime_state(sdata);
	ret = s6sy761_write_cmd(sdata, S6SY761_SOFT_RESET);
	if (!ret)
		ret = s6sy761_reinit(sdata);
	if (ret && sdata->reset_gpio && sdata->powered)
		ret = s6sy761_hard_reset(sdata);

	return ret;
}

static bool s6sy761_need_lpwg(const struct s6sy761_data *sdata)
{
	/* The vendor mask can request low power without enabling any key. */
	return READ_ONCE(sdata->gesture_master) || sdata->hold_enabled;
}

static bool s6sy761_normal_sensing_needed(struct s6sy761_data *sdata)
{
	return input_device_enabled(sdata->input) ||
	       sdata->proximity_mode == S6SY761_PROXIMITY_ON;
}

static void s6sy761_restore_proximity(struct s6sy761_data *sdata, bool panel_on)
{
	bool enable = panel_on && sdata->proximity_mode == S6SY761_PROXIMITY_ON;
	int ret;

	if (!sdata->proximity_input || !sdata->powered)
		return;

	ret = s6sy761_write_u8(sdata, S6SY761_PROXIMITY_ENABLE, enable);
	if (ret)
		dev_warn_ratelimited(&sdata->client->dev,
				     "failed to restore proximity: %d\n", ret);
}

static void s6sy761_restore_runtime_modes(struct s6sy761_data *sdata, bool panel_on)
{
	bool oneplus = oneplus_sm8150_machine();

	s6sy761_program_refresh_rate(sdata, oneplus_panel_get_refresh_rate());
	s6sy761_restore_proximity(sdata, panel_on);
	if (panel_on && oneplus) {
		int ret = s6sy761_apply_edge_limit(sdata, sdata->rotation);

		if (ret)
			dev_warn_ratelimited(&sdata->client->dev,
					     "failed to restore grip mode: %d\n", ret);
	}
	if (panel_on && (sdata->game_mode || oneplus)) {
		int ret = s6sy761_program_game(sdata, sdata->game_mode);

		if (ret)
			dev_warn_ratelimited(&sdata->client->dev,
					     "failed to restore game mode: %d\n", ret);
	}
	if (panel_on)
		s6sy761_write_u8(sdata, S6SY761_CHARGER_MODE,
				 sdata->charge_detect ? 0x02 : 0x01);
}

static int s6sy761_restore_after_reset(struct s6sy761_data *sdata)
{
	bool panel_on = !READ_ONCE(sdata->panel_blanked);
	int ret;

	if (sdata->hold_enabled) {
		ret = s6sy761_program_hold(sdata, true);
		if (ret)
			return ret;
	}
	s6sy761_restore_runtime_modes(sdata, panel_on);

	if (panel_on) {
		if (READ_ONCE(sdata->hold_armed) || s6sy761_normal_sensing_needed(sdata))
			return s6sy761_write_cmd(sdata, S6SY761_SENSE_ON);
		return 0;
	}
	if (s6sy761_panel_is_doze(sdata->panel_state)) {
		s6sy761_program_refresh_rate(sdata, 60);
		return s6sy761_write_cmd(sdata, s6sy761_need_lpwg(sdata) ?
					 S6SY761_SENSE_ON : S6SY761_SENSE_OFF);
	}
	if (s6sy761_need_lpwg(sdata))
		return s6sy761_start_lpwg(sdata);

	ret = s6sy761_write_cmd(sdata, S6SY761_SENSE_OFF);
	if (!ret)
		ret = s6sy761_write_u8(sdata, S6SY761_APPLICATION_MODE,
				       S6SY761_APP_SLEEP);
	if (!ret)
		sdata->sleep_active = true;
	return ret;
}

/* With the IRQ masked, consume any fault recorded by the IRQ thread. */
static int s6sy761_recover_fault_locked(struct s6sy761_data *sdata)
{
	enum s6sy761_fault fault = READ_ONCE(sdata->fault);
	int ret;

	lockdep_assert_held(&sdata->input->mutex);
	if (!fault)
		return 0;
	WRITE_ONCE(sdata->fault, S6SY761_FAULT_NONE);
	s6sy761_clear_runtime_state(sdata);
	if (fault == S6SY761_FAULT_ESD) {
		if (sdata->reset_gpio)
			ret = s6sy761_hard_reset(sdata);
		else
			ret = s6sy761_soft_reset_locked(sdata);
	} else {
		/* The watchdog boot event has already been consumed. */
		ret = s6sy761_init_application(sdata);
		if (ret)
			ret = s6sy761_soft_reset_locked(sdata);
	}
	return ret ?: s6sy761_restore_after_reset(sdata);
}

static int s6sy761_sync_idle_locked(struct s6sy761_data *sdata)
{
	struct i2c_client *client = sdata->client;
	bool need_lpwg = s6sy761_need_lpwg(sdata);
	bool doze = s6sy761_panel_is_doze(sdata->panel_state);
	int ret = 0;

	lockdep_assert_held(&sdata->input->mutex);
	if (sdata->suspended || !sdata->powered || !READ_ONCE(sdata->panel_blanked))
		return 0;

	disable_irq(client->irq);
	sdata->active_slots = 0;
	s6sy761_reset_doze_tap(sdata);

	if (doze) {
		s6sy761_set_avdd_load(sdata, S6SY761_AVDD_ACTIVE_LOAD_UA);
		if (READ_ONCE(sdata->lpwg_active)) {
			ret = s6sy761_gesture_mode(sdata, false);
			if (!ret) {
				WRITE_ONCE(sdata->lpwg_active, false);
				sdata->sleep_active = false;
			}
		} else if (sdata->sleep_active) {
			ret = s6sy761_set_app_mode(sdata, S6SY761_APP_NORMAL);
			if (!ret)
				sdata->sleep_active = false;
		}
		if (!ret)
			ret = s6sy761_program_refresh_rate(sdata, 60);
		if (!ret && READ_ONCE(sdata->hold_armed) != sdata->hold_enabled)
			ret = s6sy761_program_hold(sdata, sdata->hold_enabled);
		if (!ret)
			ret = s6sy761_write_cmd(sdata, need_lpwg ?
						S6SY761_SENSE_ON :
						S6SY761_SENSE_OFF);
		enable_irq(client->irq);
		return ret;
	}

	if (need_lpwg && sdata->sleep_active) {
		ret = s6sy761_set_app_mode(sdata, S6SY761_APP_NORMAL);
		if (!ret)
			sdata->sleep_active = false;
	}
	if (!ret && READ_ONCE(sdata->hold_armed) != sdata->hold_enabled)
		ret = s6sy761_program_hold(sdata, sdata->hold_enabled);

	if (!ret && need_lpwg) {
		ret = s6sy761_start_lpwg(sdata);
	} else if (!ret) {
		if (READ_ONCE(sdata->lpwg_active)) {
			ret = s6sy761_gesture_mode(sdata, false);
			if (!ret)
				WRITE_ONCE(sdata->lpwg_active, false);
		}
		if (!ret && !sdata->sleep_active) {
			ret = s6sy761_write_cmd(sdata, S6SY761_SENSE_OFF);
			if (!ret)
				ret = s6sy761_write_u8(sdata,
						       S6SY761_APPLICATION_MODE,
						       S6SY761_APP_SLEEP);
			if (!ret)
				sdata->sleep_active = true;
		}
	}
	if (!ret)
		s6sy761_set_avdd_load(sdata, S6SY761_AVDD_LPWG_LOAD_UA);
	enable_irq(client->irq);
	return ret;
}

static int s6sy761_resume_locked(struct s6sy761_data *sdata);

static int s6sy761_resume_error_locked(struct s6sy761_data *sdata, int ret)
{
	lockdep_assert_held(&sdata->input->mutex);

	/* Leave the level IRQ masked until the application is usable. */
	s6sy761_power_off(sdata);
	WRITE_ONCE(sdata->hold_armed, false);
	WRITE_ONCE(sdata->lpwg_active, false);
	sdata->sleep_active = false;
	sdata->active_slots = 0;
	if (sdata->fingerprint)
		gf9508_report_touch(sdata->fingerprint, false);
	oplus_display_notify_fp_state(sdata->fp_x ?: 720,
				      sdata->fp_y ?: 2728, 0);
	s6sy761_adapter_rpm_put(sdata);
	sdata->suspended = true;
	sdata->resume_pending = true;
	dev_err_ratelimited(&sdata->client->dev, "controller unavailable: %d\n", ret);

	return ret;
}

static void s6sy761_recovery_work(struct work_struct *work)
{
	struct s6sy761_data *sdata = container_of(work, struct s6sy761_data,
						  recovery_work);
	int irq = sdata->client->irq;
	int ret;

	guard(mutex)(&sdata->input->mutex);
	if (!READ_ONCE(sdata->fault) || sdata->suspended || !sdata->powered)
		return;

	disable_irq(irq);
	ret = s6sy761_recover_fault_locked(sdata);
	if (ret)
		s6sy761_resume_error_locked(sdata, ret);
	else
		enable_irq(irq);
}

static void s6sy761_disable_recovery(void *data)
{
	struct s6sy761_data *sdata = data;

	disable_work_sync(&sdata->recovery_work);
}

static int s6sy761_panel_resume_locked(struct s6sy761_data *sdata, bool from_doze)
{
	struct i2c_client *client = sdata->client;
	int ret = 0;

	lockdep_assert_held(&sdata->input->mutex);
	if (sdata->resume_pending) {
		WRITE_ONCE(sdata->panel_blanked, false);
		return s6sy761_resume_locked(sdata);
	}

	if (!READ_ONCE(sdata->panel_blanked))
		return 0;

	s6sy761_cancel_single_tap(sdata);
	if (sdata->suspended) {
		sdata->has_last_tap = false;
		sdata->skip_reset = false;
		WRITE_ONCE(sdata->panel_blanked, false);
		return 0;
	}

	disable_irq(client->irq);
	s6sy761_set_avdd_load(sdata, S6SY761_AVDD_ACTIVE_LOAD_UA);
	sdata->active_slots = 0;
	s6sy761_reset_doze_tap(sdata);
	sdata->has_last_tap = false;
	if (READ_ONCE(sdata->lpwg_active)) {
		ret = s6sy761_gesture_mode(sdata, false);
		if (!ret) {
			WRITE_ONCE(sdata->lpwg_active, false);
			sdata->sleep_active = false;
		} else {
			ret = s6sy761_soft_reset_locked(sdata);
		}
	} else if (sdata->sleep_active) {
		ret = s6sy761_set_app_mode(sdata, S6SY761_APP_NORMAL);
		if (!ret)
			sdata->sleep_active = false;
		else
			ret = s6sy761_soft_reset_locked(sdata);
	} else if (!sdata->skip_reset && !from_doze) {
		ret = s6sy761_soft_reset_locked(sdata);
	}

	if (!ret && READ_ONCE(sdata->hold_armed) != sdata->hold_enabled)
		ret = s6sy761_program_hold(sdata, sdata->hold_enabled);
	if (!ret)
		s6sy761_restore_runtime_modes(sdata, true);
	if (!ret && (READ_ONCE(sdata->hold_armed) ||
		     s6sy761_normal_sensing_needed(sdata)))
		ret = s6sy761_write_cmd(sdata, S6SY761_SENSE_ON);

	sdata->skip_reset = false;
	WRITE_ONCE(sdata->panel_blanked, false);
	if (ret)
		return s6sy761_resume_error_locked(sdata, ret);

	enable_irq(client->irq);
	return 0;
}

static int s6sy761_panel_idle_locked(struct s6sy761_data *sdata,
				     enum msm_dpu_panel_power_state prev)
{
	int ret;

	lockdep_assert_held(&sdata->input->mutex);
	if (READ_ONCE(sdata->panel_blanked)) {
		bool mode_changed = s6sy761_panel_is_doze(prev) !=
				    s6sy761_panel_is_doze(sdata->panel_state);

		if (mode_changed ||
		    (sdata->panel_state == MSM_DPU_PANEL_OFF &&
		     s6sy761_need_lpwg(sdata) &&
		     (!READ_ONCE(sdata->lpwg_active) ||
		      sdata->gesture_switch_pending)))
			return s6sy761_sync_idle_locked(sdata);
		return 0;
	}

	WRITE_ONCE(sdata->panel_blanked, true);
	if (sdata->suspended) {
		s6sy761_adapter_rpm_put(sdata);
		return 0;
	}

	s6sy761_release_contacts(sdata);
	if (sdata->powered && sdata->game_mode) {
		ret = s6sy761_program_game(sdata, false);
		if (ret)
			dev_warn_ratelimited(&sdata->client->dev,
					     "failed to exit game mode: %d\n", ret);
	}
	if (sdata->proximity_mode == S6SY761_PROXIMITY_ON)
		s6sy761_restore_proximity(sdata, false);
	ret = s6sy761_sync_idle_locked(sdata);
	s6sy761_adapter_rpm_put(sdata);
	return ret;
}

static int s6sy761_panel_enabled(struct drm_panel_follower *follower)
{
	struct s6sy761_data *sdata = container_of(follower, struct s6sy761_data,
						 panel_follower);

	guard(mutex)(&sdata->input->mutex);
	WRITE_ONCE(sdata->panel_state, MSM_DPU_PANEL_ON);
	return s6sy761_panel_resume_locked(sdata, false);
}

static int s6sy761_panel_disabling(struct drm_panel_follower *follower)
{
	struct s6sy761_data *sdata = container_of(follower, struct s6sy761_data,
						 panel_follower);
	enum msm_dpu_panel_power_state prev;

	guard(mutex)(&sdata->input->mutex);
	prev = sdata->panel_state;
	WRITE_ONCE(sdata->panel_state, MSM_DPU_PANEL_OFF);
	return s6sy761_panel_idle_locked(sdata, prev);
}

static const struct drm_panel_follower_funcs s6sy761_panel_funcs = {
	.panel_enabled = s6sy761_panel_enabled,
	.panel_disabling = s6sy761_panel_disabling,
};

static void s6sy761_panel_work_fn(struct work_struct *work)
{
	struct s6sy761_data *sdata = container_of(work, struct s6sy761_data,
						  panel_work);
	enum msm_dpu_panel_power_state prev, state;
	int ret;

	state = atomic_read(&sdata->target_panel_state);

	guard(mutex)(&sdata->input->mutex);
	prev = sdata->panel_state;
	WRITE_ONCE(sdata->panel_state, state);

	if (state == MSM_DPU_PANEL_ON) {
		bool from_doze = s6sy761_panel_is_doze(prev);

		ret = s6sy761_panel_resume_locked(sdata, from_doze);
	} else {
		ret = s6sy761_panel_idle_locked(sdata, prev);
	}
	if (ret)
		dev_warn_ratelimited(&sdata->client->dev,
				     "failed to follow panel state %u: %d\n",
				     state, ret);
}

static int s6sy761_panel_notify(struct notifier_block *nb, unsigned long action,
				void *data)
{
	struct s6sy761_data *sdata = container_of(nb, struct s6sy761_data,
						 panel_notifier);

	atomic_set(&sdata->target_panel_state, action);
	queue_work(sdata->panel_wq, &sdata->panel_work);
	return NOTIFY_OK;
}

static void s6sy761_panel_notifier_unregister(void *data)
{
	struct s6sy761_data *sdata = data;

	if (!sdata->panel_nb_registered)
		return;
	sdata->panel_nb_registered = false;
	samsung_oneplus_panel_unregister_notifier(&sdata->panel_notifier);
	if (sdata->panel_wq)
		flush_workqueue(sdata->panel_wq);
}

static void s6sy761_panel_wq_destroy(void *data)
{
	struct s6sy761_data *sdata = data;

	if (!sdata->panel_wq)
		return;
	flush_workqueue(sdata->panel_wq);
	destroy_workqueue(sdata->panel_wq);
	sdata->panel_wq = NULL;
}

static void s6sy761_vrefresh_work_fn(struct work_struct *work)
{
	struct s6sy761_data *sdata = container_of(work, struct s6sy761_data,
						  vrefresh_work);
	unsigned int hz = atomic_read(&sdata->target_vrefresh);

	guard(mutex)(&sdata->input->mutex);
	if (sdata->suspended || !sdata->powered || READ_ONCE(sdata->panel_blanked))
		return;

	s6sy761_program_refresh_rate(sdata, hz);
}

static int s6sy761_vrefresh_notify(struct notifier_block *nb,
				   unsigned long vrefresh, void *data)
{
	struct s6sy761_data *sdata = container_of(nb, struct s6sy761_data,
						  vrefresh_notifier);

	atomic_set(&sdata->target_vrefresh, vrefresh >= 90 ? 90 : 60);
	if (sdata->panel_wq)
		queue_work(sdata->panel_wq, &sdata->vrefresh_work);
	return NOTIFY_OK;
}

static void s6sy761_vrefresh_notifier_unregister(void *data)
{
	struct s6sy761_data *sdata = data;

	if (!sdata->vrefresh_nb_registered)
		return;
	sdata->vrefresh_nb_registered = false;
	samsung_oneplus_panel_unregister_vrefresh_notifier(&sdata->vrefresh_notifier);
	cancel_work_sync(&sdata->vrefresh_work);
}

static void s6sy761_charger_work_fn(struct work_struct *work)
{
	struct s6sy761_data *sdata = container_of(work, struct s6sy761_data,
						  charger_work);
	int supplied = power_supply_is_system_supplied();
	bool plugged;
	int ret;

	if (supplied < 0)
		return;
	plugged = supplied > 0;

	guard(mutex)(&sdata->input->mutex);
	if (sdata->charge_detect_manual || sdata->charge_detect == plugged)
		return;

	sdata->charge_detect = plugged;
	if (sdata->suspended || !sdata->powered ||
	    READ_ONCE(sdata->panel_blanked))
		return;

	ret = s6sy761_write_u8(sdata, S6SY761_CHARGER_MODE,
			       plugged ? 0x02 : 0x01);
	if (ret)
		dev_warn_ratelimited(&sdata->client->dev,
				     "failed to sync charger mode: %d\n", ret);
}

static int s6sy761_charger_notify(struct notifier_block *nb,
				  unsigned long event, void *data)
{
	struct s6sy761_data *sdata = container_of(nb, struct s6sy761_data,
						  charger_notifier);

	if (event == PSY_EVENT_PROP_CHANGED && sdata->panel_wq)
		queue_work(sdata->panel_wq, &sdata->charger_work);

	return NOTIFY_OK;
}

static void s6sy761_charger_notifier_unregister(void *data)
{
	struct s6sy761_data *sdata = data;

	if (!sdata->charger_nb_registered)
		return;
	sdata->charger_nb_registered = false;
	power_supply_unreg_notifier(&sdata->charger_notifier);
	cancel_work_sync(&sdata->charger_work);
}

static void s6sy761_adapter_rpm_cleanup(void *data)
{
	struct s6sy761_data *sdata = data;

	s6sy761_adapter_rpm_put(sdata);
}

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

static int s6sy761_apply_hold_locked(struct s6sy761_data *sdata, bool enable)
{
	struct i2c_client *client = sdata->client;
	int ret;

	lockdep_assert_held(&sdata->input->mutex);
	sdata->hold_enabled = enable;
	if (sdata->suspended || !sdata->powered)
		return 0;

	if (READ_ONCE(sdata->panel_blanked))
		return s6sy761_sync_idle_locked(sdata);

	disable_irq(client->irq);
	ret = s6sy761_program_hold(sdata, sdata->hold_enabled);
	if (!ret && !s6sy761_normal_sensing_needed(sdata))
		ret = s6sy761_write_cmd(sdata, READ_ONCE(sdata->hold_armed) ?
					S6SY761_SENSE_ON : S6SY761_SENSE_OFF);
	enable_irq(client->irq);
	return ret;
}

static ssize_t s6sy761_hold_write(struct file *file, const char __user *buf,
				  size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	unsigned int command;
	int ret;

	if (len > 4)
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

	ret = s6sy761_apply_hold_locked(sdata, command == S6SY761_HOLD_ENABLE);
	return ret ?: len;
}

static const struct proc_ops s6sy761_hold_ops = {
	.proc_read = s6sy761_hold_read,
	.proc_write = s6sy761_hold_write,
};

static ssize_t s6sy761_gesture_bit_read(struct file *file, char __user *buf,
					size_t len, loff_t *pos)
{
	struct s6sy761_gesture_node *node = pde_data(file_inode(file));
	char state[2];

	state[0] = (READ_ONCE(node->sdata->gesture_mask) & BIT(node->bit)) ?
		   '1' : '0';
	state[1] = '\n';
	return simple_read_from_buffer(buf, len, pos, state, sizeof(state));
}

static u32 s6sy761_gesture_bit_to_indep(enum s6sy761_gesture_bit bit)
{
	switch (bit) {
	case S6SY761_GESTURE_DOUBLE_TAP:
		return BIT(1);
	case S6SY761_GESTURE_UP_VEE:
		return BIT(2);
	case S6SY761_GESTURE_DOWN_VEE:
		return BIT(3);
	case S6SY761_GESTURE_LEFT_VEE:
		return BIT(4);
	case S6SY761_GESTURE_RIGHT_VEE:
		return BIT(5);
	case S6SY761_GESTURE_CIRCLE:
		return BIT(6);
	case S6SY761_GESTURE_DOUBLE_SWIPE:
		return BIT(7);
	case S6SY761_GESTURE_L2R_SWIPE:
		return BIT(8);
	case S6SY761_GESTURE_R2L_SWIPE:
		return BIT(9);
	case S6SY761_GESTURE_U2D_SWIPE:
		return BIT(10);
	case S6SY761_GESTURE_D2U_SWIPE:
		return BIT(11);
	case S6SY761_GESTURE_M:
		return BIT(12);
	case S6SY761_GESTURE_W:
		return BIT(13);
	case S6SY761_GESTURE_SINGLE_TAP:
		return BIT(16);
	case S6SY761_GESTURE_S:
		return BIT(18);
	default:
		return 0;
	}
}

static ssize_t s6sy761_gesture_bit_write(struct file *file,
					 const char __user *buf,
					 size_t len, loff_t *pos)
{
	struct s6sy761_gesture_node *node = pde_data(file_inode(file));
	struct s6sy761_data *sdata = node->sdata;
	unsigned int val;
	u32 mask, indep, indep_bit;
	int ret;

	if (len > 4)
		return -EINVAL;
	ret = kstrtouint_from_user(buf, len, 10, &val);
	if (ret)
		return ret;

	guard(mutex)(&sdata->input->mutex);
	mask = READ_ONCE(sdata->gesture_mask);
	indep = READ_ONCE(sdata->gesture_indep_mask);
	indep_bit = s6sy761_gesture_bit_to_indep(node->bit);
	if (val) {
		mask |= BIT(node->bit);
		indep |= indep_bit;
		WRITE_ONCE(sdata->gesture_master, true);
	} else {
		mask &= ~BIT(node->bit);
		indep &= ~indep_bit;
	}
	WRITE_ONCE(sdata->gesture_mask, mask);
	WRITE_ONCE(sdata->gesture_indep_mask, indep);

	ret = s6sy761_sync_idle_locked(sdata);
	return ret ?: len;
}

static const struct proc_ops s6sy761_gesture_bit_ops = {
	.proc_read = s6sy761_gesture_bit_read,
	.proc_write = s6sy761_gesture_bit_write,
};

static ssize_t s6sy761_gesture_enable_read(struct file *file, char __user *buf,
					   size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	char out[16];
	int n;

	n = scnprintf(out, sizeof(out), "%u\n",
		      READ_ONCE(sdata->gesture_master) ? 1U : 0U);
	return simple_read_from_buffer(buf, len, pos, out, n);
}

static ssize_t s6sy761_gesture_enable_write(struct file *file,
					    const char __user *buf,
					    size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	char kbuf[16] = {};
	u32 val;
	int ret;

	if (!len || len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;

	guard(mutex)(&sdata->input->mutex);
	if ((len == 1 || (len == 2 && kbuf[1] == '\n')) &&
	    (kbuf[0] == '0' || kbuf[0] == '1')) {
		WRITE_ONCE(sdata->gesture_master, kbuf[0] == '1');
	} else if (len == 2 && ((u8)kbuf[1] & 0x70) == 0 &&
		   (kbuf[1] != '\n' || !isdigit((unsigned char)kbuf[0]))) {
		u8 b0 = (u8)kbuf[0];
		u8 b1 = (u8)kbuf[1];
		u32 mask = 0;
		bool enable = !!(b1 & BIT(7));

		if (b0 & BIT(0))
			mask |= BIT(S6SY761_GESTURE_UP_VEE);
		if (b0 & BIT(1))
			mask |= BIT(S6SY761_GESTURE_DOUBLE_SWIPE);
		if (b0 & BIT(3))
			mask |= BIT(S6SY761_GESTURE_LEFT_VEE);
		if (b0 & BIT(4))
			mask |= BIT(S6SY761_GESTURE_RIGHT_VEE);
		if (b0 & BIT(6))
			mask |= BIT(S6SY761_GESTURE_CIRCLE);
		if (b0 & BIT(7))
			mask |= BIT(S6SY761_GESTURE_DOUBLE_TAP);
		if (b1 & BIT(0))
			mask |= BIT(S6SY761_GESTURE_S);
		if (b1 & BIT(1))
			mask |= BIT(S6SY761_GESTURE_M);
		if (b1 & BIT(2))
			mask |= BIT(S6SY761_GESTURE_W);
		if (b1 & BIT(3))
			mask |= BIT(S6SY761_GESTURE_SINGLE_TAP);

		WRITE_ONCE(sdata->gesture_mask, mask);
		WRITE_ONCE(sdata->gesture_master, enable || mask);
	} else if (!kstrtou32(kbuf, 0, &val)) {
		if (val <= 1) {
			WRITE_ONCE(sdata->gesture_master, val == 1);
		} else {
			WRITE_ONCE(sdata->gesture_mask,
				   val & S6SY761_GESTURE_ALL_MASK);
			WRITE_ONCE(sdata->gesture_master, true);
		}
	} else {
		return -EINVAL;
	}

	ret = s6sy761_sync_idle_locked(sdata);
	return ret ?: len;
}

static const struct proc_ops s6sy761_gesture_enable_ops = {
	.proc_read = s6sy761_gesture_enable_read,
	.proc_write = s6sy761_gesture_enable_write,
};

static ssize_t s6sy761_coordinate_read(struct file *file, char __user *buf,
				       size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	char out[sizeof(sdata->coord_buf)];

	scoped_guard(spinlock, &sdata->coord_lock)
		strscpy(out, sdata->coord_buf, sizeof(out));

	return simple_read_from_buffer(buf, len, pos, out, strlen(out));
}

static const struct proc_ops s6sy761_coordinate_ops = {
	.proc_read = s6sy761_coordinate_read,
};

static ssize_t s6sy761_game_switch_read(struct file *file, char __user *buf,
					size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	char out[112];
	int n;

	scoped_guard(mutex, &sdata->input->mutex)
		n = scnprintf(out, sizeof(out),
			      "%u, smooth_level:0, sensitive_level:0, high_frame_support:0, high_frame_value:0\n",
			      sdata->game_mode);

	return simple_read_from_buffer(buf, len, pos, out, n);
}

static ssize_t s6sy761_game_switch_write(struct file *file,
					 const char __user *buf,
					 size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	unsigned int val;
	int ret;

	if (len > 8)
		return -EINVAL;
	ret = kstrtouint_from_user(buf, len, 16, &val);
	if (ret)
		return ret;

	guard(mutex)(&sdata->input->mutex);
	if (!sdata->suspended && sdata->powered && !READ_ONCE(sdata->panel_blanked)) {
		ret = s6sy761_program_game(sdata, val);
		if (ret)
			return ret;
	}
	sdata->game_mode = val;

	return len;
}

static const struct proc_ops s6sy761_game_switch_ops = {
	.proc_read = s6sy761_game_switch_read,
	.proc_write = s6sy761_game_switch_write,
};

static ssize_t s6sy761_charge_detect_read(struct file *file, char __user *buf,
					  size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	char out[16];
	int n;

	scoped_guard(mutex, &sdata->input->mutex)
		n = scnprintf(out, sizeof(out), "%u\n",
			      sdata->charge_detect ? 1U : 0U);
	return simple_read_from_buffer(buf, len, pos, out, n);
}

static ssize_t s6sy761_charge_detect_write(struct file *file,
					   const char __user *buf,
					   size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	unsigned int val;
	int ret;

	if (len > 4)
		return -EINVAL;
	ret = kstrtouint_from_user(buf, len, 10, &val);
	if (ret)
		return ret;

	guard(mutex)(&sdata->input->mutex);
	sdata->charge_detect_manual = true;
	sdata->charge_detect = !!val;
	if (!sdata->suspended && sdata->powered && !READ_ONCE(sdata->panel_blanked)) {
		ret = s6sy761_write_u8(sdata, S6SY761_CHARGER_MODE,
				       sdata->charge_detect ? 0x02 : 0x01);
		if (ret)
			return ret;
	}

	return len;
}

static const struct proc_ops s6sy761_charge_detect_ops = {
	.proc_read = s6sy761_charge_detect_read,
	.proc_write = s6sy761_charge_detect_write,
};

static ssize_t s6sy761_gesture_switch_read(struct file *file, char __user *buf,
					   size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	char out[16];
	int n;

	scoped_guard(mutex, &sdata->input->mutex)
		n = scnprintf(out, sizeof(out), "%u\n",
			      sdata->gesture_switch ? 1U : 0U);
	return simple_read_from_buffer(buf, len, pos, out, n);
}

static ssize_t s6sy761_gesture_switch_write(struct file *file,
					    const char __user *buf,
					    size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	unsigned int val;
	bool suppress;
	int ret;

	if (len > 4)
		return -EINVAL;
	ret = kstrtouint_from_user(buf, len, 10, &val);
	if (ret)
		return ret;

	/* Vendor ABI: 2 suppresses gestures in pocket, 1 (or 0) re-enables. */
	suppress = val >= 2;

	guard(mutex)(&sdata->input->mutex);
	if (sdata->gesture_switch != suppress) {
		WRITE_ONCE(sdata->gesture_switch, suppress);
		sdata->gesture_switch_pending = true;
	}

	if (!sdata->gesture_switch_pending || sdata->suspended ||
	    !sdata->powered || !READ_ONCE(sdata->lpwg_active))
		return len;

	disable_irq(sdata->client->irq);
	ret = s6sy761_sync_gesture_switch(sdata);
	enable_irq(sdata->client->irq);
	return ret ?: len;
}

static const struct proc_ops s6sy761_gesture_switch_ops = {
	.proc_read = s6sy761_gesture_switch_read,
	.proc_write = s6sy761_gesture_switch_write,
};

static ssize_t s6sy761_edge_limit_read(struct file *file, char __user *buf,
				       size_t len, loff_t *pos)
{
	const struct s6sy761_grip_node *node = pde_data(file_inode(file));
	struct s6sy761_data *sdata = node->sdata;
	char out[16];
	u8 val;
	int n;

	scoped_guard(mutex, &sdata->input->mutex) {
		val = sdata->rotation;
		if (node->control == S6SY761_DIRECTION)
			val = s6sy761_directions[val];
		else if (node->control == S6SY761_LIMIT_ENABLE)
			val = sdata->limit_enable;
	}

	n = scnprintf(out, sizeof(out), "%u\n", val);
	return simple_read_from_buffer(buf, len, pos, out, n);
}

static ssize_t s6sy761_edge_limit_write(struct file *file,
					const char __user *buf,
					size_t len, loff_t *pos)
{
	const struct s6sy761_grip_node *node = pde_data(file_inode(file));
	struct s6sy761_data *sdata = node->sdata;
	bool limit = node->control == S6SY761_LIMIT_ENABLE;
	unsigned int val;
	u8 rotation;
	int ret;

	if (len > 4)
		return -EINVAL;
	ret = kstrtouint_from_user(buf, len, limit ? 16 : 10, &val);
	if (ret)
		return ret;

	guard(mutex)(&sdata->input->mutex);
	switch (node->control) {
	case S6SY761_ROTATION:
		if (val >= ARRAY_SIZE(s6sy761_directions))
			return -EINVAL;
		rotation = val;
		break;
	case S6SY761_DIRECTION:
		if (val > 2)
			return -EINVAL;
		rotation = val == 2 ? 3 : val;
		break;
	case S6SY761_LIMIT_ENABLE:
		if (val > 0x1f)
			return -EINVAL;
		/* The firmware reapplies the current direction on limit writes. */
		rotation = sdata->rotation;
		break;
	default:
		return -EINVAL;
	}

	if (!sdata->suspended && sdata->powered && !READ_ONCE(sdata->panel_blanked)) {
		ret = s6sy761_apply_edge_limit(sdata, rotation);
		if (ret)
			return ret;
	}
	sdata->rotation = rotation;
	if (limit)
		sdata->limit_enable = val;

	return len;
}

static const struct proc_ops s6sy761_edge_limit_ops = {
	.proc_read = s6sy761_edge_limit_read,
	.proc_write = s6sy761_edge_limit_write,
};

static ssize_t s6sy761_reject_point_read(struct file *file, char __user *buf,
					 size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	char out[16];
	int n;

	n = scnprintf(out, sizeof(out), "%u\n", READ_ONCE(sdata->reject_point));
	return simple_read_from_buffer(buf, len, pos, out, n);
}

static ssize_t s6sy761_reject_point_write(struct file *file,
					  const char __user *buf,
					  size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	unsigned int val;
	int ret;

	if (len > 4)
		return -EINVAL;
	ret = kstrtouint_from_user(buf, len, 10, &val);
	if (ret)
		return ret;

	guard(mutex)(&sdata->input->mutex);
	WRITE_ONCE(sdata->reject_point, val);

	return len;
}

static const struct proc_ops s6sy761_reject_point_ops = {
	.proc_read = s6sy761_reject_point_read,
	.proc_write = s6sy761_reject_point_write,
};

static DEFINE_MUTEX(s6sy761_proc_lock);
static struct s6sy761_data *s6sy761_active_sdata;
static bool s6sy761_fw_pending;

static int s6sy761_check_firmware(struct s6sy761_data *sdata)
{
	const struct firmware *fw __free(firmware) = NULL;
	struct i2c_client *client = sdata->client;
	const char *name;
	u32 sum = 0;
	size_t i;
	int ret;

	if (device_property_read_string(&client->dev, "firmware-name", &name))
		return -EOPNOTSUPP;

	ret = request_firmware_direct(&fw, name, &client->dev);
	if (ret)
		return ret;

	if (fw->size < S6SY761_FW_HEADER_SIZE || !IS_ALIGNED(fw->size, sizeof(u32)) ||
	    memcmp(fw->data, "TFIS", 4) ||
	    get_unaligned_le32(fw->data + S6SY761_FW_SIZE_OFFSET) != fw->size)
		return -EINVAL;

	for (i = 0; i < fw->size; i += sizeof(u32))
		sum += get_unaligned_le32(fw->data + i);
	if (sum)
		return -EBADMSG;

	guard(mutex)(&sdata->input->mutex);
	if (sdata->suspended || !sdata->powered || sdata->sleep_active ||
	    READ_ONCE(sdata->lpwg_active))
		return -EAGAIN;

	disable_irq(client->irq);
	ret = s6sy761_check_application(sdata);
	if (!ret)
		ret = s6sy761_read_block(sdata, S6SY761_IMAGE_VERSION,
					 sdata->tx_buf, sizeof(u32));
	enable_irq(client->irq);
	if (ret)
		return ret;

	/* The controller retains its image and factory calibration in flash. */
	if (memcmp(sdata->tx_buf, fw->data + S6SY761_FW_VERSION_OFFSET, sizeof(u32)))
		return -EOPNOTSUPP;

	return 0;
}

static DEFINE_MUTEX(s6sy761_fw_lock);

static int s6sy761_fw_request(struct s6sy761_data *sdata, unsigned int mode)
{
	int ret;

	if (mode)
		return mode <= 2 ? -EOPNOTSUPP : -EINVAL;

	if (!sdata) {
		guard(mutex)(&s6sy761_proc_lock);
		sdata = s6sy761_active_sdata;
		if (!sdata) {
			s6sy761_fw_pending = true;
			return -EAGAIN;
		}
	}

	if (!mutex_trylock(&s6sy761_fw_lock))
		return -EBUSY;
	ret = s6sy761_check_firmware(sdata);
	mutex_unlock(&s6sy761_fw_lock);
	return ret;
}

static ssize_t tp_fw_update_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", mutex_is_locked(&s6sy761_fw_lock));
}

static ssize_t tp_fw_update_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t len)
{
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 10, &mode);
	if (ret)
		return ret;
	ret = s6sy761_fw_request(dev_get_drvdata(dev), mode);
	return ret ?: len;
}

static DEVICE_ATTR_RW(tp_fw_update);

static struct attribute *s6sy761_sysfs_attrs[] = {
	&dev_attr_devid.attr,
	&dev_attr_tp_fw_update.attr,
	NULL
};
ATTRIBUTE_GROUPS(s6sy761_sysfs);

static ssize_t s6sy761_fw_update_read(struct file *file, char __user *buf,
				      size_t len, loff_t *pos)
{
	bool busy = mutex_is_locked(&s6sy761_fw_lock);

	return simple_read_from_buffer(buf, len, pos, busy ? "1\n" : "0\n", 2);
}

static ssize_t s6sy761_fw_update_write(struct file *file,
				       const char __user *buf,
				       size_t len, loff_t *pos)
{
	unsigned int mode;
	int ret;

	if (!len || len > 4)
		return -EINVAL;
	ret = kstrtouint_from_user(buf, len, 10, &mode);
	if (ret)
		return ret;

	ret = s6sy761_fw_request(pde_data(file_inode(file)), mode);
	return ret ?: len;
}

static const struct proc_ops s6sy761_fw_update_ops = {
	.proc_read = s6sy761_fw_update_read,
	.proc_write = s6sy761_fw_update_write,
};

static int s6sy761_proximity_event_show(struct seq_file *m, void *v)
{
	struct s6sy761_data *sdata = m->private;
	struct input_dev *input = sdata->proximity_input;
	struct input_handle *handle;

	guard(mutex)(&input->mutex);
	list_for_each_entry(handle, &input->h_list, d_node) {
		if (handle->name && strstarts(handle->name, "event")) {
			seq_puts(m, handle->name);
			break;
		}
	}
	return 0;
}

static ssize_t s6sy761_proximity_read(struct file *file, char __user *buf,
				      size_t count, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	char out[4];
	int n;

	n = scnprintf(out, sizeof(out), "%u\n", READ_ONCE(sdata->proximity_mode));
	return simple_read_from_buffer(buf, count, pos, out, n);
}

static ssize_t s6sy761_proximity_write(struct file *file, const char __user *buf,
				       size_t count, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	int irq = sdata->client->irq;
	unsigned int mode;
	bool enable, panel_on;
	int ret;

	ret = kstrtouint_from_user(buf, count, 10, &mode);
	if (ret)
		return ret;
	if (mode > S6SY761_PROXIMITY_STANDBY)
		return -EINVAL;

	guard(mutex)(&sdata->input->mutex);
	enable = mode == S6SY761_PROXIMITY_ON;
	panel_on = sdata->powered && !sdata->suspended && !READ_ONCE(sdata->panel_blanked);
	if (panel_on) {
		disable_irq(irq);
		ret = s6sy761_write_u8(sdata, S6SY761_PROXIMITY_ENABLE, enable);
		if (!ret && !input_device_enabled(sdata->input) &&
		    !READ_ONCE(sdata->hold_armed)) {
			ret = s6sy761_write_cmd(sdata, enable ? S6SY761_SENSE_ON :
						S6SY761_SENSE_OFF);
			if (ret)
				s6sy761_write_u8(sdata, S6SY761_PROXIMITY_ENABLE,
						 sdata->proximity_mode == S6SY761_PROXIMITY_ON);
		}
	}
	if (!ret) {
		WRITE_ONCE(sdata->proximity_mode, mode);
		if (panel_on || !enable)
			s6sy761_report_proximity(sdata, enable ? S6SY761_PROXIMITY_FAR :
						 S6SY761_PROXIMITY_INACTIVE);
	}
	if (panel_on)
		enable_irq(irq);

	return ret ?: count;
}

static const struct proc_ops s6sy761_proximity_ops = {
	.proc_read = s6sy761_proximity_read,
	.proc_write = s6sy761_proximity_write,
};

static ssize_t s6sy761_proximity_calibrate_read(struct file *file, char __user *buf,
						size_t count, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	char out[4];
	int n;

	n = scnprintf(out, sizeof(out), "%u\n", READ_ONCE(sdata->proximity_calibration));
	return simple_read_from_buffer(buf, count, pos, out, n);
}

static ssize_t s6sy761_proximity_calibrate_write(struct file *file,
						 const char __user *buf,
						 size_t count, loff_t *pos)
{
	struct s6sy761_data *sdata = pde_data(file_inode(file));
	unsigned int calibrate;
	int ret;

	ret = kstrtouint_from_user(buf, count, 10, &calibrate);
	if (ret)
		return ret;
	if (calibrate > 2)
		return -EINVAL;

	guard(mutex)(&sdata->input->mutex);
	if (calibrate && sdata->proximity_mode == S6SY761_PROXIMITY_ON) {
		if (!sdata->powered || sdata->suspended || READ_ONCE(sdata->panel_blanked))
			return -EAGAIN;
		ret = s6sy761_write_u8(sdata, S6SY761_PROXIMITY_CALIBRATE, 1);
		if (ret)
			return ret;
	}
	WRITE_ONCE(sdata->proximity_calibration, calibrate);
	return count;
}

static const struct proc_ops s6sy761_proximity_calibrate_ops = {
	.proc_read = s6sy761_proximity_calibrate_read,
	.proc_write = s6sy761_proximity_calibrate_write,
};

static u32 s6sy761_indep_to_gesture_mask(u32 indep)
{
	u32 mask = 0;

	if (indep & BIT(1))
		mask |= BIT(S6SY761_GESTURE_DOUBLE_TAP);
	if (indep & BIT(2))
		mask |= BIT(S6SY761_GESTURE_UP_VEE);
	if (indep & BIT(3))
		mask |= BIT(S6SY761_GESTURE_DOWN_VEE);
	if (indep & BIT(4))
		mask |= BIT(S6SY761_GESTURE_LEFT_VEE);
	if (indep & BIT(5))
		mask |= BIT(S6SY761_GESTURE_RIGHT_VEE);
	if (indep & BIT(6))
		mask |= BIT(S6SY761_GESTURE_CIRCLE);
	if (indep & BIT(7))
		mask |= BIT(S6SY761_GESTURE_DOUBLE_SWIPE);
	if (indep & BIT(8))
		mask |= BIT(S6SY761_GESTURE_L2R_SWIPE);
	if (indep & BIT(9))
		mask |= BIT(S6SY761_GESTURE_R2L_SWIPE);
	if (indep & BIT(10))
		mask |= BIT(S6SY761_GESTURE_U2D_SWIPE);
	if (indep & BIT(11))
		mask |= BIT(S6SY761_GESTURE_D2U_SWIPE);
	if (indep & BIT(12))
		mask |= BIT(S6SY761_GESTURE_M);
	if (indep & BIT(13))
		mask |= BIT(S6SY761_GESTURE_W);
	if (indep & BIT(16))
		mask |= BIT(S6SY761_GESTURE_SINGLE_TAP);
	if (indep & BIT(18))
		mask |= BIT(S6SY761_GESTURE_S);

	return mask;
}

static struct proc_dir_entry *s6sy761_proc_dir;
static u32 s6sy761_fallback_indep;
static bool s6sy761_fallback_glove;
static bool s6sy761_fallback_fp;

static ssize_t s6sy761_indep_read(struct file *file, char __user *buf,
				  size_t len, loff_t *pos)
{
	char out[16];
	u32 indep;
	int n;

	scoped_guard(mutex, &s6sy761_proc_lock)
		indep = s6sy761_active_sdata ?
			READ_ONCE(s6sy761_active_sdata->gesture_indep_mask) :
			s6sy761_fallback_indep;

	n = scnprintf(out, sizeof(out), "%x\n", indep);
	return simple_read_from_buffer(buf, len, pos, out, n);
}

static ssize_t s6sy761_indep_write(struct file *file, const char __user *buf,
				   size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata;
	u32 val, mask;
	int ret;

	if (!len || len > 16)
		return -EINVAL;
	ret = kstrtou32_from_user(buf, len, 0, &val);
	if (ret)
		return ret;

	guard(mutex)(&s6sy761_proc_lock);
	s6sy761_fallback_indep = val;
	sdata = s6sy761_active_sdata;
	if (!sdata)
		return len;

	guard(mutex)(&sdata->input->mutex);
	WRITE_ONCE(sdata->gesture_indep_mask, val);
	mask = s6sy761_indep_to_gesture_mask(val);
	WRITE_ONCE(sdata->gesture_mask, mask);
	if (mask)
		WRITE_ONCE(sdata->gesture_master, true);

	ret = s6sy761_sync_idle_locked(sdata);
	return ret ?: len;
}

static const struct proc_ops s6sy761_indep_ops = {
	.proc_read = s6sy761_indep_read,
	.proc_write = s6sy761_indep_write,
};

static ssize_t s6sy761_glove_read(struct file *file, char __user *buf,
				  size_t len, loff_t *pos)
{
	bool val;
	char out[4];

	scoped_guard(mutex, &s6sy761_proc_lock)
		val = s6sy761_active_sdata ?
			READ_ONCE(s6sy761_active_sdata->glove_mode) :
			s6sy761_fallback_glove;
	out[0] = val ? '1' : '0';
	out[1] = '\n';
	return simple_read_from_buffer(buf, len, pos, out, 2);
}

static ssize_t s6sy761_glove_write(struct file *file, const char __user *buf,
				   size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata;
	unsigned int val;
	int ret;

	if (!len || len > 8)
		return -EINVAL;
	ret = kstrtouint_from_user(buf, len, 10, &val);
	if (ret)
		return ret;

	guard(mutex)(&s6sy761_proc_lock);
	s6sy761_fallback_glove = !!val;
	sdata = s6sy761_active_sdata;
	if (!sdata)
		return len;

	WRITE_ONCE(sdata->glove_mode, !!val);
	return len;
}

static const struct proc_ops s6sy761_glove_ops = {
	.proc_read = s6sy761_glove_read,
	.proc_write = s6sy761_glove_write,
};

static ssize_t s6sy761_fp_enable_read(struct file *file, char __user *buf,
				      size_t len, loff_t *pos)
{
	bool val;
	char out[4];

	scoped_guard(mutex, &s6sy761_proc_lock)
		val = s6sy761_active_sdata ?
			READ_ONCE(s6sy761_active_sdata->fp_enable) :
			s6sy761_fallback_fp;
	out[0] = val ? '1' : '0';
	out[1] = '\n';
	return simple_read_from_buffer(buf, len, pos, out, 2);
}

static ssize_t s6sy761_fp_enable_write(struct file *file,
				       const char __user *buf,
				       size_t len, loff_t *pos)
{
	struct s6sy761_data *sdata;
	unsigned int val;
	int ret;

	if (!len || len > 8)
		return -EINVAL;
	ret = kstrtouint_from_user(buf, len, 10, &val);
	if (ret)
		return ret;

	guard(mutex)(&s6sy761_proc_lock);
	s6sy761_fallback_fp = !!val;
	sdata = s6sy761_active_sdata;
	if (!sdata)
		return len;

	guard(mutex)(&sdata->input->mutex);
	WRITE_ONCE(sdata->fp_enable, !!val);
	ret = s6sy761_apply_hold_locked(sdata, !!val);
	return ret ?: len;
}

static const struct proc_ops s6sy761_fp_enable_ops = {
	.proc_read = s6sy761_fp_enable_read,
	.proc_write = s6sy761_fp_enable_write,
};

static int s6sy761_proc_create(void)
{
	struct proc_dir_entry *dir;

	dir = proc_mkdir("touchpanel", NULL);
	if (!dir)
		return -ENOMEM;

	s6sy761_proc_dir = dir;
	/* Both Android touch and fingerprint HALs run in the system group. */
	proc_set_user(dir, GLOBAL_ROOT_UID, KGIDT_INIT(1000));
	if (!proc_create("double_tap_enable_indep", 0664, dir, &s6sy761_indep_ops) ||
	    !proc_create("glove_mode_enable", 0664, dir, &s6sy761_glove_ops) ||
	    !proc_create("fp_enable", 0664, dir, &s6sy761_fp_enable_ops) ||
	    !proc_create("tp_fw_update", 0644, dir, &s6sy761_fw_update_ops))
		return -ENOMEM;

	return 0;
}

static void s6sy761_proc_remove(void *data)
{
	/* proc_remove() waits for readers that acquire s6sy761_proc_lock. */
	proc_remove(s6sy761_proc_dir);
	guard(mutex)(&s6sy761_proc_lock);
	s6sy761_active_sdata = NULL;
	s6sy761_proc_dir = NULL;
}

static const struct {
	const char *name;
	enum s6sy761_gesture_bit bit;
} s6sy761_gesture_node_defs[S6SY761_GESTURE_NODE_COUNT] = {
	{ "double_tap_enable", S6SY761_GESTURE_DOUBLE_TAP },
	{ "single_tap_enable", S6SY761_GESTURE_SINGLE_TAP },
	{ "double_swipe_enable", S6SY761_GESTURE_DOUBLE_SWIPE },
	{ "down_arrow_enable", S6SY761_GESTURE_UP_VEE },
	{ "left_arrow_enable", S6SY761_GESTURE_RIGHT_VEE },
	{ "right_arrow_enable", S6SY761_GESTURE_LEFT_VEE },
	{ "letter_m_enable", S6SY761_GESTURE_M },
	{ "letter_o_enable", S6SY761_GESTURE_CIRCLE },
	{ "letter_s_enable", S6SY761_GESTURE_S },
	{ "letter_w_enable", S6SY761_GESTURE_W },
};

static int s6sy761_init_proc(struct s6sy761_data *sdata)
{
	static const struct {
		const char *name;
		enum s6sy761_grip_control control;
	} grip[] = {
		{ "tpedge_limit_enable", S6SY761_ROTATION },
		{ "oppo_tp_direction", S6SY761_DIRECTION },
		{ "oplus_tp_direction", S6SY761_DIRECTION },
		{ "oppo_tp_limit_enable", S6SY761_LIMIT_ENABLE },
		{ "oplus_tp_limit_enable", S6SY761_LIMIT_ENABLE },
	};
	struct device *dev = &sdata->client->dev;
	struct proc_dir_entry *dir;
	bool check_fw;
	unsigned int i;
	int ret;

	if (!IS_ENABLED(CONFIG_PROC_FS))
		return 0;

	scoped_guard(mutex, &s6sy761_proc_lock) {
		if (s6sy761_active_sdata)
			return -EBUSY;

		s6sy761_active_sdata = sdata;
		check_fw = s6sy761_fw_pending;
		s6sy761_fw_pending = false;
		ret = s6sy761_proc_dir ? 0 : s6sy761_proc_create();
		dir = s6sy761_proc_dir;
		guard(mutex)(&sdata->input->mutex);
		sdata->gesture_indep_mask = s6sy761_fallback_indep;
		WRITE_ONCE(sdata->gesture_mask,
			   s6sy761_indep_to_gesture_mask(s6sy761_fallback_indep));
		sdata->glove_mode = s6sy761_fallback_glove;
		sdata->fp_enable = s6sy761_fallback_fp;
		if (!ret && sdata->fp_enable) {
			int err = s6sy761_apply_hold_locked(sdata, true);

			if (err)
				dev_warn(dev, "failed to enable touch hold: %d\n", err);
		}
	}
	if (ret) {
		s6sy761_proc_remove(sdata);
		return ret;
	}

	ret = devm_add_action_or_reset(dev, s6sy761_proc_remove, sdata);
	if (ret)
		return ret;

	if (!proc_create_data("touch_hold", 0666, dir, &s6sy761_hold_ops, sdata))
		return -ENOMEM;
	if (!proc_create_data("gesture_enable", 0666, dir,
			      &s6sy761_gesture_enable_ops, sdata))
		return -ENOMEM;
	if (!proc_create_data("coordinate", 0444, dir, &s6sy761_coordinate_ops, sdata))
		return -ENOMEM;
	if (!proc_create_data("game_switch_enable", 0666, dir,
			      &s6sy761_game_switch_ops, sdata))
		return -ENOMEM;
	if (!proc_create_data("charge_detect", 0666, dir,
			      &s6sy761_charge_detect_ops, sdata))
		return -ENOMEM;
	if (!proc_create_data("gesture_switch", 0666, dir,
			      &s6sy761_gesture_switch_ops, sdata))
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(sdata->grip_nodes); i++) {
		sdata->grip_nodes[i].sdata = sdata;
		sdata->grip_nodes[i].control = i;
	}
	for (i = 0; i < ARRAY_SIZE(grip); i++) {
		umode_t mode = grip[i].control == S6SY761_LIMIT_ENABLE ? 0664 : 0666;

		if (!proc_create_data(grip[i].name, mode, dir, &s6sy761_edge_limit_ops,
				      &sdata->grip_nodes[grip[i].control]))
			return -ENOMEM;
	}
	if (!proc_create_data("reject_point", 0666, dir,
			      &s6sy761_reject_point_ops, sdata))
		return -ENOMEM;

	if (sdata->proximity_input &&
	    (!proc_create_single_data("event_num", 0444, dir,
				      s6sy761_proximity_event_show, sdata) ||
	     !proc_create_data("fd_enable", 0666, dir,
			       &s6sy761_proximity_ops, sdata) ||
	     !proc_create_data("fd_calibrate", 0666, dir,
			       &s6sy761_proximity_calibrate_ops, sdata)))
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(s6sy761_gesture_node_defs); i++) {
		sdata->gesture_nodes[i].sdata = sdata;
		sdata->gesture_nodes[i].bit = s6sy761_gesture_node_defs[i].bit;
		if (!proc_create_data(s6sy761_gesture_node_defs[i].name, 0666, dir,
				      &s6sy761_gesture_bit_ops,
				      &sdata->gesture_nodes[i]))
			return -ENOMEM;
	}

	if (check_fw) {
		ret = s6sy761_fw_request(sdata, 0);
		if (ret)
			dev_warn(dev, "deferred firmware check failed: %pe\n", ERR_PTR(ret));
	}

	return 0;
}

static void s6sy761_wakeup_disable(void *data)
{
	device_init_wakeup(data, false);
}

static void s6sy761_release_hold(void *data)
{
	struct s6sy761_data *sdata = data;

	gf9508_report_touch(sdata->fingerprint, false);
	oplus_display_notify_fp_state(sdata->fp_x ?: 720,
				      sdata->fp_y ?: 2728, 0);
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
	if (ret != S6SY761_DEVID_SIZE)
		return -EIO;

	sdata->devid = get_unaligned_be16(buffer + 1);

	ret = i2c_smbus_read_i2c_block_data(sdata->client,
					    S6SY761_PANEL_INFO,
					    S6SY761_PANEL_ID_SIZE,
					    buffer);
	if (ret < 0)
		return ret;
	if (ret != S6SY761_PANEL_ID_SIZE)
		return -EIO;

	*max_x = get_unaligned_be16(buffer);
	*max_y = get_unaligned_be16(buffer + 2);

	/* if no tx channels defined, at least keep one */
	sdata->tx_channel = max_t(u8, buffer[8], 1);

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
	sdata->reset_gpio = devm_gpiod_get_optional(&client->dev, "reset",
						    GPIOD_ASIS);
	if (IS_ERR(sdata->reset_gpio))
		return dev_err_probe(&client->dev, PTR_ERR(sdata->reset_gpio),
				     "failed to request reset GPIO\n");

	mutex_init(&sdata->adapter_rpm_lock);
	spin_lock_init(&sdata->coord_lock);
	spin_lock_init(&sdata->single_tap_lock);
	strscpy(sdata->coord_buf, "0,0:0,0:0,0:0,0:0,0:0,0:0,0\n",
		sizeof(sdata->coord_buf));
	sdata->panel_state = samsung_oneplus_panel_get_power_state();
	sdata->panel_blanked = sdata->panel_state != MSM_DPU_PANEL_ON;
	sdata->gesture_master = true;
	sdata->gesture_mask = 0;
	sdata->limit_enable = 1;
	sdata->fp_x = 720;
	sdata->fp_y = 2728;
	atomic_set(&sdata->target_vrefresh, oneplus_panel_get_refresh_rate());

	if (device_property_present(&client->dev, "oneplus,fingerprint")) {
		sdata->fingerprint = devm_gf9508_get(&client->dev);
		if (IS_ERR(sdata->fingerprint))
			return dev_err_probe(&client->dev, PTR_ERR(sdata->fingerprint),
					     "failed to link fingerprint sensor\n");
		err = devm_add_action_or_reset(&client->dev, s6sy761_release_hold,
					      sdata);
		if (err)
			return err;
	}

	sdata->avdd_load_uA = -1;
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
		return dev_err_probe(&client->dev, err,
				     "failed to initialize touchscreen\n");

	sdata->input = devm_input_allocate_device(&client->dev);
	if (!sdata->input)
		return -ENOMEM;

	sdata->guacamole = of_machine_is_compatible("oneplus,guacamole");
	sdata->input->name = sdata->guacamole ? "touchpanel" : S6SY761_DEV_NAME;
	if (!sdata->guacamole)
		sdata->input->id.bustype = BUS_I2C;
	sdata->input->open = s6sy761_input_open;
	sdata->input->close = s6sy761_input_close;

	input_set_abs_params(sdata->input, ABS_MT_POSITION_X, 0, max_x, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_POSITION_Y, 0, max_y, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	if (sdata->guacamole) {
		input_set_capability(sdata->input, EV_KEY, BTN_TOUCH);
		input_set_capability(sdata->input, EV_ABS, ABS_MT_WIDTH_MAJOR);
		__set_bit(INPUT_PROP_DIRECT, sdata->input->propbit);
	} else {
		input_set_abs_params(sdata->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
		input_set_abs_params(sdata->input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	}

	touchscreen_parse_properties(sdata->input, true, &sdata->prop);

	if (!input_abs_get_max(sdata->input, ABS_MT_POSITION_X) ||
	    !input_abs_get_max(sdata->input, ABS_MT_POSITION_Y)) {
		dev_warn(&client->dev, "missing multitouch position limits\n");
	}

	/* Guacamole exposes ten MT slots without single-touch axes. */
	if (sdata->guacamole)
		err = input_mt_init_slots(sdata->input, S6SY761_MAX_FINGERS, 0);
	else
		err = input_mt_init_slots(sdata->input, sdata->tx_channel, INPUT_MT_DIRECT);
	if (err)
		return err;

	input_set_capability(sdata->input, EV_KEY, KEY_WAKEUP);
	input_set_capability(sdata->input, EV_KEY, KEY_F4);
	for (unsigned int code = S6SY761_KEY_GESTURE_DOUBLE_TAP;
	     code <= S6SY761_KEY_GESTURE_S; code++)
		input_set_capability(sdata->input, EV_KEY, code);

	input_set_drvdata(sdata->input, sdata);

	err = input_register_device(sdata->input);
	if (err)
		return err;

	/* The vendor keypad node has no separate keys on this panel. */
	if (sdata->guacamole) {
		struct input_dev *keypad = devm_input_allocate_device(&client->dev);

		if (!keypad)
			return -ENOMEM;
		keypad->name = "touchpanel_kpd";
		__set_bit(EV_KEY, keypad->evbit);
		err = input_register_device(keypad);
		if (err)
			return err;
	}

	if (device_property_read_bool(&client->dev, "samsung,proximity-sensor")) {
		struct input_dev *input = devm_input_allocate_device(&client->dev);

		if (!input)
			return -ENOMEM;
		input->name = "touchpanel_ps";
		if (!sdata->guacamole)
			input->id.bustype = BUS_I2C;
		input_set_capability(input, EV_MSC, MSC_RAW);
		err = input_register_device(input);
		if (err)
			return err;
		sdata->proximity_input = input;
	}

	err = device_init_wakeup(&client->dev, true);
	if (err)
		return err;
	err = devm_add_action_or_reset(&client->dev, s6sy761_wakeup_disable,
				       &client->dev);
	if (err)
		return err;

	err = devm_delayed_work_autocancel(&client->dev, &sdata->single_tap_work,
					   s6sy761_single_tap_work_fn);
	if (err)
		return err;

	err = devm_add_action_or_reset(&client->dev, s6sy761_adapter_rpm_cleanup,
				       sdata);
	if (err)
		return err;

	INIT_WORK(&sdata->recovery_work, s6sy761_recovery_work);
	err = devm_request_threaded_irq(&client->dev, client->irq, NULL,
					s6sy761_irq_handler,
					IRQF_TRIGGER_LOW | IRQF_ONESHOT |
					IRQF_PERF_AFFINE,
					"s6sy761_irq", sdata);
	if (err)
		return err;
	err = devm_add_action_or_reset(&client->dev, s6sy761_disable_recovery,
				       sdata);
	if (err)
		return err;

	sdata->panel_wq = alloc_workqueue("s6sy761_panel_wq",
					  WQ_HIGHPRI | WQ_UNBOUND |
					  WQ_MEM_RECLAIM, 1);
	if (!sdata->panel_wq)
		return -ENOMEM;
	INIT_WORK(&sdata->panel_work, s6sy761_panel_work_fn);
	INIT_WORK(&sdata->vrefresh_work, s6sy761_vrefresh_work_fn);
	INIT_WORK(&sdata->charger_work, s6sy761_charger_work_fn);
	err = devm_add_action_or_reset(&client->dev,
				       s6sy761_panel_wq_destroy,
				       sdata);
	if (err)
		return err;

	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DSC)) {
		sdata->vrefresh_notifier.notifier_call = s6sy761_vrefresh_notify;
		err = samsung_oneplus_panel_register_vrefresh_notifier(&sdata->vrefresh_notifier);
		if (err)
			return err;
		sdata->vrefresh_nb_registered = true;
		err = devm_add_action_or_reset(&client->dev,
					       s6sy761_vrefresh_notifier_unregister,
					       sdata);
		if (err)
			return err;

		atomic_set(&sdata->target_panel_state, sdata->panel_state);
		sdata->panel_notifier.notifier_call = s6sy761_panel_notify;
		err = samsung_oneplus_panel_register_notifier(&sdata->panel_notifier);
		if (err)
			return err;
		sdata->panel_nb_registered = true;
		err = devm_add_action_or_reset(&client->dev,
					       s6sy761_panel_notifier_unregister,
					       sdata);
		if (err)
			return err;
	}

	sdata->charger_notifier.notifier_call = s6sy761_charger_notify;
	err = power_supply_reg_notifier(&sdata->charger_notifier);
	if (err)
		return err;
	sdata->charger_nb_registered = true;
	err = devm_add_action_or_reset(&client->dev,
				       s6sy761_charger_notifier_unregister,
				       sdata);
	if (err)
		return err;
	queue_work(sdata->panel_wq, &sdata->charger_work);

	if (!sdata->panel_nb_registered &&
	    device_property_present(&client->dev, "panel")) {
		sdata->panel_follower.funcs = &s6sy761_panel_funcs;
		err = devm_drm_panel_add_follower(&client->dev,
						  &sdata->panel_follower);
		if (err)
			return dev_err_probe(&client->dev, err,
					     "failed to follow touch panel\n");
	}

	err = s6sy761_init_proc(sdata);
	if (err)
		return err;

	return 0;
}

static void s6sy761_remove(struct i2c_client *client)
{
	struct s6sy761_data *sdata = i2c_get_clientdata(client);

	s6sy761_charger_notifier_unregister(sdata);
	s6sy761_vrefresh_notifier_unregister(sdata);
	s6sy761_panel_notifier_unregister(sdata);
	s6sy761_cancel_single_tap(sdata);
	cancel_delayed_work_sync(&sdata->single_tap_work);
	if (sdata->irq_wake_enabled) {
		disable_irq_wake(client->irq);
		sdata->irq_wake_enabled = false;
	}
	guard(mutex)(&sdata->input->mutex);
	s6sy761_adapter_rpm_put(sdata);
}

static int s6sy761_suspend(struct device *dev)
{
	struct s6sy761_data *sdata = dev_get_drvdata(dev);
	struct i2c_client *client = sdata->client;
	int ret = 0;

	if (sdata->panel_wq)
		flush_workqueue(sdata->panel_wq);

	guard(mutex)(&sdata->input->mutex);

	if (sdata->suspended) {
		if (sdata->resume_pending) {
			ret = s6sy761_disable_supplies(sdata);
			if (ret)
				return ret;
		}
		sdata->resume_pending = false;
		return 0;
	}

	disable_irq(client->irq);
	ret = s6sy761_recover_fault_locked(sdata);
	if (ret)
		dev_warn(dev, "failed to recover touchscreen before suspend: %d\n", ret);
	s6sy761_release_contacts(sdata);
	if (sdata->proximity_mode == S6SY761_PROXIMITY_ON &&
	    !READ_ONCE(sdata->panel_blanked))
		s6sy761_restore_proximity(sdata, false);

	if (!ret && s6sy761_need_lpwg(sdata)) {
		if (sdata->panel_state == MSM_DPU_PANEL_OFF) {
			if (sdata->sleep_active) {
				ret = s6sy761_set_app_mode(sdata, S6SY761_APP_NORMAL);
				if (!ret)
					sdata->sleep_active = false;
			}
			if (!ret && sdata->hold_enabled && !READ_ONCE(sdata->hold_armed))
				ret = s6sy761_program_hold(sdata, true);
			if (!ret)
				ret = s6sy761_start_lpwg(sdata);
		} else {
			if (READ_ONCE(sdata->lpwg_active)) {
				ret = s6sy761_gesture_mode(sdata, false);
				if (!ret) {
					WRITE_ONCE(sdata->lpwg_active, false);
					sdata->sleep_active = false;
				}
			} else if (sdata->sleep_active) {
				ret = s6sy761_set_app_mode(sdata, S6SY761_APP_NORMAL);
				if (!ret)
					sdata->sleep_active = false;
			}
			if (!ret && s6sy761_panel_is_doze(sdata->panel_state))
				ret = s6sy761_program_refresh_rate(sdata, 60);
			if (!ret && sdata->hold_enabled && !READ_ONCE(sdata->hold_armed))
				ret = s6sy761_program_hold(sdata, true);
			if (!ret)
				ret = s6sy761_write_cmd(sdata, S6SY761_SENSE_ON);
		}
		if (!ret) {
			int clear_ret = s6sy761_write_cmd(sdata,
							  S6SY761_CLEAR_EVENT_STACK);

			if (clear_ret == -ENXIO) {
				fsleep(5000);
				clear_ret = s6sy761_write_cmd(sdata,
							      S6SY761_CLEAR_EVENT_STACK);
			}
			if (clear_ret)
				dev_warn_ratelimited(dev,
						     "failed to clear event stack: %d\n",
						     clear_ret);
		}
		if (!ret && !sdata->irq_wake_enabled) {
			ret = enable_irq_wake(client->irq);
			if (!ret)
				sdata->irq_wake_enabled = true;
		}
		if (!ret) {
			if (sdata->panel_state == MSM_DPU_PANEL_OFF)
				s6sy761_set_avdd_load(sdata,
						      S6SY761_AVDD_LPWG_LOAD_UA);
			s6sy761_adapter_rpm_put(sdata);
			sdata->suspended = true;
			return 0;
		}
		dev_warn(dev, "failed to arm wakeup before suspend: %d\n", ret);
	}

	if (sdata->powered && !sdata->sleep_active) {
		s6sy761_write_cmd(sdata, S6SY761_SENSE_OFF);
		s6sy761_write_u8(sdata, S6SY761_APPLICATION_MODE,
				 S6SY761_APP_SLEEP);
	}
	ret = s6sy761_disable_supplies(sdata);
	if (ret) {
		if (sdata->powered && !sdata->sleep_active)
			s6sy761_write_u8(sdata, S6SY761_APPLICATION_MODE,
					 S6SY761_APP_NORMAL);
		if (!READ_ONCE(sdata->panel_blanked))
			s6sy761_restore_proximity(sdata, true);
		enable_irq(client->irq);
		return ret;
	}
	WRITE_ONCE(sdata->hold_armed, false);
	WRITE_ONCE(sdata->lpwg_active, false);
	sdata->sleep_active = false;
	if (sdata->fingerprint)
		gf9508_report_touch(sdata->fingerprint, false);
	s6sy761_adapter_rpm_put(sdata);
	sdata->suspended = true;

	return 0;
}

static int s6sy761_resume_locked(struct s6sy761_data *sdata)
{
	struct i2c_client *client = sdata->client;
	int ret = 0;

	lockdep_assert_held(&sdata->input->mutex);
	if (!sdata->suspended)
		return 0;

	if (sdata->irq_wake_enabled) {
		disable_irq_wake(client->irq);
		sdata->irq_wake_enabled = false;
	}

	if (sdata->powered && !sdata->resume_pending) {
		if (!READ_ONCE(sdata->panel_blanked)) {
			s6sy761_set_avdd_load(sdata, S6SY761_AVDD_ACTIVE_LOAD_UA);
			if (READ_ONCE(sdata->lpwg_active)) {
				ret = s6sy761_gesture_mode(sdata, false);
				if (!ret) {
					WRITE_ONCE(sdata->lpwg_active, false);
					sdata->sleep_active = false;
				} else {
					ret = s6sy761_soft_reset_locked(sdata);
				}
			} else if (sdata->sleep_active) {
				ret = s6sy761_set_app_mode(sdata, S6SY761_APP_NORMAL);
				if (!ret)
					sdata->sleep_active = false;
				else
					ret = s6sy761_soft_reset_locked(sdata);
			}
			if (!ret && READ_ONCE(sdata->hold_armed) != sdata->hold_enabled)
				ret = s6sy761_program_hold(sdata, sdata->hold_enabled);
			if (!ret)
				s6sy761_restore_runtime_modes(sdata, true);
			if (!ret && (READ_ONCE(sdata->hold_armed) ||
				     s6sy761_normal_sensing_needed(sdata)))
				ret = s6sy761_write_cmd(sdata, S6SY761_SENSE_ON);
		}
		goto finish;
	}

	ret = s6sy761_power_on(sdata);
	sdata->sleep_active = false;
	if (!ret)
		ret = s6sy761_restore_after_reset(sdata);

finish:
	if (ret)
		return s6sy761_resume_error_locked(sdata, ret);

	sdata->resume_pending = false;
	sdata->suspended = false;
	enable_irq(client->irq);

	return 0;
}

static int s6sy761_resume(struct device *dev)
{
	struct s6sy761_data *sdata = dev_get_drvdata(dev);

	guard(mutex)(&sdata->input->mutex);
	return s6sy761_resume_locked(sdata);
}

static const struct dev_pm_ops s6sy761_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(s6sy761_suspend, s6sy761_resume)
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

static int __init s6sy761_module_init(void)
{
	int ret;

	if (IS_ENABLED(CONFIG_PROC_FS) &&
	    !of_machine_is_compatible("oneplus,guacamoleb") &&
	    s6sy761_proc_create())
		s6sy761_proc_remove(NULL);

	ret = i2c_add_driver(&s6sy761_driver);
	if (ret)
		s6sy761_proc_remove(NULL);
	return ret;
}
module_init(s6sy761_module_init);

static void __exit s6sy761_module_exit(void)
{
	i2c_del_driver(&s6sy761_driver);
	s6sy761_proc_remove(NULL);
}
module_exit(s6sy761_module_exit);

MODULE_AUTHOR("Andi Shyti <andi.shyti@samsung.com>");
MODULE_DESCRIPTION("Samsung S6SY761 Touch Screen");
MODULE_LICENSE("GPL v2");
