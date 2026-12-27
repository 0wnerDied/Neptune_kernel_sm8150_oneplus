// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 hotdog-linux-bringup contributors
// Generated with linux-mdss-dsi-panel-driver-generator from vendor device tree:
//   Copyright (c) 2015-2017, The Linux Foundation. All rights reserved.

#include <linux/backlight.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/hex.h>
#include <linux/input.h>
#include <linux/input/goodix-gf9508.h>
#include <linux/kobject.h>
#include <linux/kstrtox.h>
#include <linux/math64.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/oneplus/sm8150.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/proc_fs.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>
#include <linux/thermal.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/msm_dpu.h>
#include <drm/oplus_display.h>
#include <drm/panel-samsung-oneplus.h>

#define SAMSUNG_ONEPLUS_GAMMA_C8	135
#define SAMSUNG_ONEPLUS_GAMMA_C9	180
#define SAMSUNG_ONEPLUS_GAMMA_B3	45
#define SAMSUNG_ONEPLUS_GAMMA_FLASH_SIZE	452
#define SAMSUNG_ONEPLUS_GAMMA_OTP_SIZE	(SAMSUNG_ONEPLUS_GAMMA_C8 + \
					 SAMSUNG_ONEPLUS_GAMMA_C9 + \
					 SAMSUNG_ONEPLUS_GAMMA_B3)
#define SAMSUNG_ONEPLUS_FIXED_ATTR_COUNT (SAMSUNG_ONEPLUS_SEED_COUNT + 23)
#define SAMSUNG_ONEPLUS_SEED_MATRIX_SIZE	22
#define S6E3HC2_DSI_CLK_HZ			1100000000U
#define S6E3FC2X01_DSI_CLK_HZ			1037000000U
#define SAMSUNG_ONEPLUS_MAX_BRIGHTNESS		1023U
#define SAMSUNG_ONEPLUS_MIN_DC_FLOOR		260U
#define SAMSUNG_ONEPLUS_DC_DROOP_KNEE_DBV	260U
#define SAMSUNG_ONEPLUS_DEFAULT_DC_FLOOR	480U
#define SAMSUNG_ONEPLUS_DEFAULT_DC_MIN_PCC	5161U
#define SAMSUNG_ONEPLUS_DC_MODE_OFF		0U
#define SAMSUNG_ONEPLUS_DC_MODE_HYBRID		1U
#define SAMSUNG_ONEPLUS_DC_MODE_FULL		2U
#define SAMSUNG_ONEPLUS_MAX_RGB_OFFSET_PPM	250000
#define SAMSUNG_ONEPLUS_ESD_INTERVAL_MS		5000
#define SAMSUNG_ONEPLUS_ESD_POWER_MODE		0x9f

enum samsung_oneplus_gamma_state {
	SAMSUNG_ONEPLUS_GAMMA_IDLE,
	SAMSUNG_ONEPLUS_GAMMA_COLLECTING,
	SAMSUNG_ONEPLUS_GAMMA_READY,
	SAMSUNG_ONEPLUS_GAMMA_UNAVAILABLE,
};

enum samsung_oneplus_hbm_state {
	SAMSUNG_ONEPLUS_HBM_OFF,
	SAMSUNG_ONEPLUS_HBM_ON,
	SAMSUNG_ONEPLUS_HBM_UNKNOWN,
	SAMSUNG_ONEPLUS_HBM_BRIGHTNESS,
	SAMSUNG_ONEPLUS_HBM_BRIGHTNESS_UNKNOWN,
};

enum samsung_oneplus_oscillator {
	SAMSUNG_ONEPLUS_OSC_UNREAD,
	SAMSUNG_ONEPLUS_OSC_STANDARD,
	SAMSUNG_ONEPLUS_OSC_113MHZ,
};

enum samsung_oneplus_seed_mode {
	SAMSUNG_ONEPLUS_SEED_NONE,
	SAMSUNG_ONEPLUS_SEED_SRGB,
	SAMSUNG_ONEPLUS_SEED_P3,
	SAMSUNG_ONEPLUS_SEED_WIDE,
	SAMSUNG_ONEPLUS_SEED_CUSTOM_SRGB,
	SAMSUNG_ONEPLUS_SEED_CUSTOM_P3,
	SAMSUNG_ONEPLUS_SEED_COUNT,
};

struct samsung_oneplus_dsc;

struct samsung_oneplus_sensor_chan {
	struct proc_dir_entry *dir;
	struct input_dev *input;
	bool report_enabled;
};

struct samsung_oneplus_seed_attr {
	struct device_attribute attr;
	struct samsung_oneplus_dsc *ctx;
	enum samsung_oneplus_seed_mode mode;
};

enum samsung_oneplus_fp_auth_status {
	SAMSUNG_ONEPLUS_FP_AUTH_IDLE,
	SAMSUNG_ONEPLUS_FP_AUTH_RESUME,
	SAMSUNG_ONEPLUS_FP_AUTH_CANCEL,
};

enum samsung_oneplus_legacy_power {
	SAMSUNG_ONEPLUS_POWER_OFF,
	SAMSUNG_ONEPLUS_POWER_ON_REQUESTED,
	SAMSUNG_ONEPLUS_POWER_ON,
	SAMSUNG_ONEPLUS_POWER_DOZE,
	SAMSUNG_ONEPLUS_POWER_DOZE_SUSPEND,
};

enum samsung_oneplus_esd_state {
	SAMSUNG_ONEPLUS_ESD_CHECK,
	SAMSUNG_ONEPLUS_ESD_CONFIRM,
	SAMSUNG_ONEPLUS_ESD_ATTEMPTED,
	SAMSUNG_ONEPLUS_ESD_REPORTED,
};

struct samsung_oneplus_dsc {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	bool s6e3fc2x01;
	unsigned int fixed_attrs;
	struct regulator_bulk_data *supplies;
	unsigned int supply_votes;
	struct gpio_desc *reset_gpio;
	/* The active connector state supplies the mode during prepare. */
	struct drm_connector *connector;
	struct mutex io_lock; /* Serialize panel lifecycle and DSI commands. */
	struct mutex sysfs_lock; /* Protect connector attribute lifetime. */
	struct mutex dc_request_lock; /* Serialize DC dimming switch requests. */
	struct mutex fp_request_lock; /* Order HAL writes and pending DIM restores. */
	struct device_attribute loading_effect_attr;
	struct device_attribute hbm_attr;
	struct device_attribute hbm_brightness_attr;
	struct device_attribute aod_attr;
	struct device_attribute notify_aod_attr;
	struct device_attribute notify_dim_attr;
	struct device_attribute notify_fppress_attr;
	struct device_attribute dimlayer_bl_en_attr;
	struct device_attribute dc_floor_dbv_attr;
	struct device_attribute dither_en_attr;
	struct device_attribute acl_attr;
	struct device_attribute dim_alpha_attr;
	struct device_attribute force_screenfp_attr;
	struct device_attribute auth_status_attr;
	struct device_attribute power_status_attr;
	struct device_attribute serial_number_attr;
	struct device_attribute serial_number_at_attr;
	struct device_attribute night_mode_attr;
	struct device_attribute dci_p3_attr;
	struct device_attribute aod_disable_attr;
	struct device_attribute fp_hbm_attr;
	struct device_attribute srgb_attr;
	struct device_attribute adaption_mode_attr;
	struct device_attribute dimming_speed_attr;
	struct device_attribute dsi_seed_command_attr;
	struct device_attribute oneplus_mode_attr;
	struct device_attribute dp_en_attr;
	struct device_attribute osc_attr;
	struct kobject *dsi_display_kobj;
	struct kobj_attribute dynamic_dsi_clock_attr;
	struct samsung_oneplus_seed_attr seed_attrs[SAMSUNG_ONEPLUS_SEED_COUNT - 1];
	struct attribute *connector_attrs[SAMSUNG_ONEPLUS_FIXED_ATTR_COUNT + 5];
	struct attribute_group connector_group;
	struct drm_connector *sysfs_connector;
	struct samsung_oneplus_sensor_chan dc_sensor;
	struct samsung_oneplus_sensor_chan fps_sensor;
	struct samsung_oneplus_sensor_chan bl_sensor;
	enum samsung_oneplus_hbm_state hbm_state;
	enum samsung_oneplus_oscillator oscillator;
	enum samsung_oneplus_seed_mode selected_seed;
	enum msm_dpu_panel_power_state power_state;
	unsigned long requested_seeds;
	unsigned int hbm_level;
	unsigned int acl_mode;
	int aod_requested_mode;
	int aod_notification;
	bool dither_enabled;
	bool force_screenfp;
	enum samsung_oneplus_fp_auth_status auth_status;
	enum samsung_oneplus_legacy_power legacy_power;
	bool fp_dim_saved;
	bool fp_dim_restore_pending;
	struct work_struct fp_restore_work;
	bool night_mode;
	bool dci_p3_mode;
	bool srgb_mode;
	bool aod_disable;
	int adaption_mode;
	int dimming_speed;
	int oneplus_mode;
	int dp_en;
	int osc_mode;
	unsigned int dynamic_dsi_clock;
	u64 fp_completed_contact; /* Protected by fp_request_lock. */
	unsigned int notify_dim_cmd;
	unsigned int notify_fppress_state;
	u8 seed_command_matrix[SAMSUNG_ONEPLUS_SEED_MATRIX_SIZE];
	bool seed_command_custom;
	u8 dim_alpha_override;
	bool serial_valid;
	u64 serial_number;
	u64 serial_number_at;
	bool seed_applied;
	u16 brightness;
	u16 cooling_target;
	u16 cooling_state;
	u16 hbm_brightness;
	u8 control_display;
	bool shutting_down;
	bool prepared;
	bool esd_ready;
	bool idle_esd_verified;
	atomic_t dsi_activity_pending;
	enum samsung_oneplus_esd_state esd_state;
	struct delayed_work esd_work;
	bool panel_ops_registered;
	bool fingerprint_registered;
	bool dc_registered;
	u8 dc_mode;
	u16 dc_floor_dbv;
	u16 dc_base_min_pcc;
	u16 dc_lut_floor_dbv;
	u16 dc_min_pcc;
	s32 dc_rgb_offset_ppm[3];
	s32 dc_rgb_offset_60hz_ppm[3];
	u16 dc_pcc_lut[SAMSUNG_ONEPLUS_MAX_BRIGHTNESS + 1];
	u16 applied_dbv;
	bool dbv_valid;
	bool dc_pcc_active;
	bool dc_restore_pending;
	bool dc_applied_valid;
	unsigned int dc_vrefresh;
	struct msm_dpu_dc_dimming dc_applied;
	atomic64_t optical_pcc;
	struct delayed_work dc_update_work;
	bool optical_hbm;
	bool optical_withdrawal_pending;
	struct work_struct optical_withdraw_work;
	enum msm_dpu_fingerprint_scene optical_scene;
	bool loading_effect;
	bool loading_effect_applied;
	bool loading_effect_requested;
	struct delayed_work gamma_work;
	enum samsung_oneplus_gamma_state gamma_state;
	unsigned int gamma_next;
	u8 gamma_flash[SAMSUNG_ONEPLUS_GAMMA_FLASH_SIZE];
	u8 gamma_otp[SAMSUNG_ONEPLUS_GAMMA_OTP_SIZE];
	bool gamma_armed;
};

static const struct regulator_bulk_data samsung_oneplus_dsc_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "avdd" },
};

static BLOCKING_NOTIFIER_HEAD(samsung_oneplus_panel_notifier);
static ATOMIC_NOTIFIER_HEAD(samsung_oneplus_vrefresh_notifier);
static atomic_t samsung_oneplus_power_state = ATOMIC_INIT(MSM_DPU_PANEL_ON);
static atomic_t samsung_oneplus_vrefresh = ATOMIC_INIT(60);

unsigned int oneplus_panel_get_refresh_rate(void)
{
	return atomic_read(&samsung_oneplus_vrefresh);
}
EXPORT_SYMBOL_GPL(oneplus_panel_get_refresh_rate);

int samsung_oneplus_panel_register_vrefresh_notifier(struct notifier_block *nb)
{
	return atomic_notifier_chain_register(&samsung_oneplus_vrefresh_notifier, nb);
}
EXPORT_SYMBOL_GPL(samsung_oneplus_panel_register_vrefresh_notifier);

int samsung_oneplus_panel_unregister_vrefresh_notifier(struct notifier_block *nb)
{
	return atomic_notifier_chain_unregister(&samsung_oneplus_vrefresh_notifier, nb);
}
EXPORT_SYMBOL_GPL(samsung_oneplus_panel_unregister_vrefresh_notifier);

enum msm_dpu_panel_power_state samsung_oneplus_panel_get_power_state(void)
{
	return atomic_read(&samsung_oneplus_power_state);
}
EXPORT_SYMBOL_GPL(samsung_oneplus_panel_get_power_state);

int samsung_oneplus_panel_register_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&samsung_oneplus_panel_notifier, nb);
}
EXPORT_SYMBOL_GPL(samsung_oneplus_panel_register_notifier);

int samsung_oneplus_panel_unregister_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&samsung_oneplus_panel_notifier, nb);
}
EXPORT_SYMBOL_GPL(samsung_oneplus_panel_unregister_notifier);

static void samsung_oneplus_sensor_report(struct samsung_oneplus_sensor_chan *chan,
					  int value)
{
	if (chan->input && READ_ONCE(chan->report_enabled)) {
		input_event(chan->input, EV_MSC, MSC_RAW, value);
		input_sync(chan->input);
	}
}

static void samsung_oneplus_publish_vrefresh(struct samsung_oneplus_dsc *ctx,
					     unsigned int vrefresh)
{
	unsigned int prev = atomic_xchg(&samsung_oneplus_vrefresh, vrefresh);

	if (prev != vrefresh) {
		atomic_notifier_call_chain(&samsung_oneplus_vrefresh_notifier,
					   vrefresh, NULL);
		samsung_oneplus_sensor_report(&ctx->fps_sensor, vrefresh);
	}
}

static bool samsung_oneplus_esd_active(struct samsung_oneplus_dsc *ctx)
{
	return READ_ONCE(ctx->esd_ready) &&
	       READ_ONCE(ctx->prepared) && READ_ONCE(ctx->brightness) &&
	       READ_ONCE(ctx->power_state) == MSM_DPU_PANEL_ON;
}

static void samsung_oneplus_mark_dsi_activity(struct samsung_oneplus_dsc *ctx)
{
	atomic_set(&ctx->dsi_activity_pending, 1);
}

static void samsung_oneplus_queue_esd(struct samsung_oneplus_dsc *ctx)
{
	if (samsung_oneplus_esd_active(ctx))
		queue_delayed_work(system_freezable_power_efficient_wq, &ctx->esd_work,
				   msecs_to_jiffies(SAMSUNG_ONEPLUS_ESD_INTERVAL_MS));
}

static void samsung_oneplus_publish_power_state(struct samsung_oneplus_dsc *ctx,
						enum msm_dpu_panel_power_state state)
{
	static const enum samsung_oneplus_legacy_power legacy_power[] = {
		[MSM_DPU_PANEL_OFF] = SAMSUNG_ONEPLUS_POWER_OFF,
		[MSM_DPU_PANEL_ON] = SAMSUNG_ONEPLUS_POWER_ON,
		[MSM_DPU_PANEL_DOZE_LP1] = SAMSUNG_ONEPLUS_POWER_DOZE,
		[MSM_DPU_PANEL_DOZE_LP2] = SAMSUNG_ONEPLUS_POWER_DOZE_SUSPEND,
	};
	enum msm_dpu_panel_power_state prev;

	if (READ_ONCE(ctx->power_state) != state) {
		WRITE_ONCE(ctx->legacy_power, legacy_power[state]);
		samsung_oneplus_mark_dsi_activity(ctx);
	}
	WRITE_ONCE(ctx->power_state, state);
	prev = atomic_xchg(&samsung_oneplus_power_state, state);
	if (prev != state)
		blocking_notifier_call_chain(&samsung_oneplus_panel_notifier, state, NULL);
	samsung_oneplus_queue_esd(ctx);
}

static inline
struct samsung_oneplus_dsc *to_samsung_oneplus_dsc(struct drm_panel *panel)
{
	return container_of_const(panel, struct samsung_oneplus_dsc, panel);
}

static void samsung_oneplus_dsc_reset(struct samsung_oneplus_dsc *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	if (ctx->s6e3fc2x01)
		usleep_range(7000, 8000);
	else
		usleep_range(8000, 9000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static u8 samsung_oneplus_dsc_control_display(struct samsung_oneplus_dsc *ctx);

static int samsung_oneplus_dsc_write(struct mipi_dsi_device *dsi, u8 type,
				     u16 flags, const u8 *payload, size_t len)
{
	struct mipi_dsi_msg msg = {
		.channel = dsi->channel,
		.type = type,
		.flags = flags,
		.tx_buf = payload,
		.tx_len = len,
	};
	ssize_t ret;

	if (!dsi->host->ops || !dsi->host->ops->transfer)
		return -EOPNOTSUPP;

	ret = dsi->host->ops->transfer(dsi->host, &msg);
	return ret < 0 ? ret : 0;
}

struct samsung_oneplus_dsc_cmd {
	u8 type;
	u8 wait_ms;
	u16 len;
	const u8 *payload;
};

#define DSC_CMD(_type, _wait, ...) {					     \
	.type = (_type), .wait_ms = (_wait),				     \
	.len = sizeof((const u8[]){ __VA_ARGS__ }),			     \
	.payload = (const u8[]){ __VA_ARGS__ },				     \
}

#define DSC_SHORT(_wait, _reg, _val) \
	DSC_CMD(MIPI_DSI_DCS_SHORT_WRITE_PARAM, _wait, _reg, _val)
#define DSC_LONG(_wait, ...) \
	DSC_CMD(MIPI_DSI_GENERIC_LONG_WRITE, _wait, __VA_ARGS__)
#define DSC_DCS_LONG(_wait, ...) \
	DSC_CMD(MIPI_DSI_DCS_LONG_WRITE, _wait, __VA_ARGS__)

static int samsung_oneplus_dsc_send_cmd_set_mode(struct samsung_oneplus_dsc *ctx,
						 const struct samsung_oneplus_dsc_cmd *cmds,
						 size_t count, u16 base_flags,
						 bool batch)
{
	bool allow_batch = batch && !(base_flags & MIPI_DSI_MSG_USE_LPM);

	samsung_oneplus_mark_dsi_activity(ctx);

	for (size_t i = 0; i < count; i++) {
		u16 flags = base_flags;
		int ret;

		if (allow_batch && i < count - 1 && !cmds[i].wait_ms)
			flags |= MIPI_DSI_MSG_BATCH_MORE;

		ret = samsung_oneplus_dsc_write(ctx->dsi, cmds[i].type, flags,
						cmds[i].payload, cmds[i].len);
		if (ret)
			return ret;
		if (cmds[i].wait_ms)
			fsleep(cmds[i].wait_ms * USEC_PER_MSEC);
	}

	return 0;
}

static int samsung_oneplus_dsc_send_cmd_set(struct samsung_oneplus_dsc *ctx,
					    const struct samsung_oneplus_dsc_cmd *cmds,
					    size_t count, u16 base_flags)
{
	return samsung_oneplus_dsc_send_cmd_set_mode(ctx, cmds, count,
						     base_flags, true);
}

/* The uncompressed OnePlus 7 panel has its own unlock and power sequence. */
static const struct samsung_oneplus_dsc_cmd s6e3fc2x01_on[] = {
	DSC_DCS_LONG(0, 0x9f, 0xa5, 0xa5),
	DSC_CMD(MIPI_DSI_DCS_SHORT_WRITE, 5, 0x11, 0x00),
	DSC_DCS_LONG(0, 0x9f, 0x5a, 0x5a),
	DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_SHORT(0, 0xb0, 0x01),
	DSC_SHORT(0, 0xcd, 0x01),
	DSC_DCS_LONG(15, 0xf0, 0xa5, 0xa5),
	DSC_DCS_LONG(0, 0x9f, 0xa5, 0xa5),
	DSC_SHORT(0, 0x35, 0x00),
	DSC_DCS_LONG(0, 0x9f, 0x5a, 0x5a),
	DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_DCS_LONG(0, 0xeb, 0x17, 0x41, 0x92, 0x0e, 0x10, 0x82, 0x5a),
	DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DSC_DCS_LONG(0, 0x2a, 0x00, 0x00, 0x04, 0x37),
	DSC_DCS_LONG(0, 0x2b, 0x00, 0x00, 0x09, 0x23),
	DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_DCS_LONG(0, 0xb0, 0x09),
	DSC_DCS_LONG(0, 0xe8, 0x10, 0x30),
	DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_SHORT(0, 0xb0, 0x07),
	DSC_SHORT(0, 0xb7, 0x01),
	DSC_SHORT(0, 0xb0, 0x08),
	DSC_SHORT(0, 0xb7, 0x12),
	DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DSC_DCS_LONG(0, 0xfc, 0x5a, 0x5a),
	DSC_DCS_LONG(0, 0xb0, 0x01),
	DSC_DCS_LONG(0, 0xe3, 0x88),
	DSC_DCS_LONG(0, 0xb0, 0x07),
	DSC_DCS_LONG(0, 0xed, 0x67),
	DSC_DCS_LONG(0, 0xfc, 0xa5, 0xa5),
	DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_SHORT(0, 0x53, 0x20),
	DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DSC_DCS_LONG(1, 0x55, 0x00),
	DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_DCS_LONG(0, 0xb1, 0x00, 0x01),
	DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_DCS_LONG(0, 0xb3, 0x00, 0xc1),
	DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DSC_DCS_LONG(0, 0x9f, 0xa5, 0xa5),
	DSC_CMD(MIPI_DSI_DCS_SHORT_WRITE, 0, 0x29, 0x00),
	DSC_DCS_LONG(0, 0x9f, 0x5a, 0x5a),
};

static const struct samsung_oneplus_dsc_cmd s6e3fc2x01_off[] = {
	DSC_DCS_LONG(0, 0x9f, 0xa5, 0xa5),
	DSC_CMD(MIPI_DSI_DCS_SHORT_WRITE, 10, 0x28),
	DSC_CMD(MIPI_DSI_DCS_SHORT_WRITE, 0, 0x10),
	DSC_DCS_LONG(0, 0x9f, 0x5a, 0x5a),
	DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_SHORT(0, 0xb0, 0x05),
	DSC_SHORT(0, 0xf4, 0x01),
	DSC_DCS_LONG(150, 0xf0, 0xa5, 0xa5),
};

static const struct {
	const char *name;
	u16 flags;
	u8 offset_wait_ms;
	u8 matrix[22];
} samsung_oneplus_seeds[] = {
	[SAMSUNG_ONEPLUS_SEED_SRGB] = {
		.name = "native_display_srgb_color_mode",
		.flags = MIPI_DSI_MSG_USE_LPM,
		.matrix = { 0x67, 0xcb, 0x06, 0x02, 0x35, 0xea, 0x12, 0x04,
			    0x02, 0xbe, 0x36, 0xe7, 0xca, 0xc3, 0x0c, 0xc6,
			    0xf6, 0xf6, 0x12, 0xf9, 0xfd, 0xdb },
	},
	[SAMSUNG_ONEPLUS_SEED_P3] = {
		.name = "native_display_p3_mode",
		.flags = MIPI_DSI_MSG_USE_LPM,
		.matrix = { 0x67, 0xd0, 0x02, 0x00, 0x08, 0xe2, 0x01, 0x04,
			    0x00, 0xee, 0x0e, 0xf2, 0xea, 0xea, 0x01, 0xef,
			    0xed, 0xe8, 0x00, 0xfe, 0xff, 0xf2 },
	},
	[SAMSUNG_ONEPLUS_SEED_WIDE] = {
		.name = "native_display_wide_color_mode",
		.flags = MIPI_DSI_MSG_USE_LPM,
		.matrix = { 0x67, 0xff, 0x00, 0x00, 0x00, 0xff, 0x00, 0x00,
			    0x00, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00, 0xff,
			    0xff, 0xff, 0x00, 0xff, 0xff, 0xff },
	},
	[SAMSUNG_ONEPLUS_SEED_CUSTOM_SRGB] = {
		.name = "native_display_customer_srgb_mode",
		.offset_wait_ms = 16,
		.matrix = { 0x67, 0xcb, 0x06, 0x02, 0x35, 0xea, 0x12, 0x04,
			    0x02, 0xbe, 0x36, 0xe7, 0xca, 0xc3, 0x0c, 0xc6,
			    0xf6, 0xf6, 0x12, 0xff, 0xff, 0xff },
	},
	[SAMSUNG_ONEPLUS_SEED_CUSTOM_P3] = {
		.name = "native_display_customer_p3_mode",
		.offset_wait_ms = 16,
		.matrix = { 0x67, 0xd0, 0x02, 0x00, 0x08, 0xe2, 0x01, 0x04,
			    0x00, 0xee, 0x0e, 0xf2, 0xea, 0xea, 0x01, 0xef,
			    0xed, 0xe8, 0x00, 0xff, 0xff, 0xff },
	},
};

static const u8 samsung_oneplus_default_seed_matrix[SAMSUNG_ONEPLUS_SEED_MATRIX_SIZE] = {
	0x67, 0xd3, 0x03, 0x00, 0x11, 0xe4, 0x01, 0x0b,
	0x06, 0xf0, 0x1a, 0xfa, 0xfc, 0xe5, 0x09, 0xf6,
	0xea, 0xf3, 0x01, 0xfc, 0xff, 0xea,
};

static int samsung_oneplus_dsc_send_seed_matrix(struct samsung_oneplus_dsc *ctx,
						const u8 matrix[SAMSUNG_ONEPLUS_SEED_MATRIX_SIZE],
						u16 flags, u8 offset_wait_ms)
{
	static const u8 select[] = { 0x81, 0x80 };
	static const u8 unlock[] = { 0xf0, 0x5a, 0x5a };
	static const u8 offset[] = { 0xb0, 0x02 };
	static const u8 update[] = { 0x67, 0x00, 0x00 };
	static const u8 lock[] = { 0xf0, 0xa5, 0xa5 };
	const struct samsung_oneplus_dsc_cmd commands[] = {
		{ MIPI_DSI_GENERIC_LONG_WRITE, 0, sizeof(select), select },
		{ MIPI_DSI_GENERIC_LONG_WRITE, 0, sizeof(unlock), unlock },
		{ MIPI_DSI_GENERIC_LONG_WRITE, offset_wait_ms,
		  sizeof(offset), offset },
		{ MIPI_DSI_GENERIC_LONG_WRITE, 0,
		  SAMSUNG_ONEPLUS_SEED_MATRIX_SIZE, matrix },
		{ MIPI_DSI_GENERIC_LONG_WRITE, 0, sizeof(update), update },
		{ MIPI_DSI_GENERIC_LONG_WRITE, 0, sizeof(lock), lock },
	};
	int ret;

	lockdep_assert_held(&ctx->io_lock);

	/* Stock S6E3HC2 tables end every SEED packet with a transfer. */
	ret = samsung_oneplus_dsc_send_cmd_set_mode(ctx, commands,
						    ARRAY_SIZE(commands), flags, false);
	if (ret)
		samsung_oneplus_dsc_write(ctx->dsi, MIPI_DSI_GENERIC_LONG_WRITE,
					  flags, lock, sizeof(lock));
	return ret;
}

static int samsung_oneplus_dsc_set_seed(struct samsung_oneplus_dsc *ctx,
					enum samsung_oneplus_seed_mode mode)
{
	const typeof(*samsung_oneplus_seeds) *seed = &samsung_oneplus_seeds[mode];

	return samsung_oneplus_dsc_send_seed_matrix(ctx, seed->matrix,
						    seed->flags,
						    seed->offset_wait_ms);
}

static ssize_t seed_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct samsung_oneplus_seed_attr *seed = container_of(attr, typeof(*seed), attr);
	struct samsung_oneplus_dsc *ctx = seed->ctx;
	bool enabled;

	guard(mutex)(&ctx->io_lock);
	enabled = ctx->requested_seeds & BIT(seed->mode);
	if (enabled && ctx->prepared && seed->mode == ctx->selected_seed &&
	    !ctx->seed_applied)
		return -EIO;

	return sysfs_emit(buf, "%d\n", enabled);
}

static ssize_t seed_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct samsung_oneplus_seed_attr *seed = container_of(attr, typeof(*seed), attr);
	struct samsung_oneplus_dsc *ctx = seed->ctx;
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	guard(mutex)(&ctx->io_lock);
	if (!enable) {
		/* The vendor's per-mode off command sets are empty. */
		ctx->requested_seeds &= ~BIT(seed->mode);
		return count;
	}

	if (ctx->prepared) {
		ret = samsung_oneplus_dsc_set_seed(ctx, seed->mode);
		ctx->seed_applied = !ret;
		if (ret)
			return ret;
	}

	ctx->selected_seed = seed->mode;
	ctx->requested_seeds |= BIT(seed->mode);
	ctx->seed_command_custom = false;
	return count;
}

static const struct samsung_oneplus_dsc_cmd samsung_oneplus_hbm_boost[] = {
	DSC_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_SHORT(0, 0xc7, 0x27),
	DSC_SHORT(0, 0xb0, 0x34),
	DSC_SHORT(0, 0xb1, 0x4b),
	DSC_SHORT(0, 0xb0, 0x06),
	DSC_LONG(0, 0xb1, 0x10, 0x00, 0x00, 0x0f, 0x03, 0x06, 0x02,
		 0x0c, 0x18, 0x24, 0x3c, 0x77, 0x00, 0xff, 0x00,
		 0x00, 0x00, 0x00, 0x00, 0x10, 0x02, 0x0c, 0x18,
		 0x24, 0x3c, 0x59, 0x77, 0x9b, 0xbe, 0xe2, 0x06),
	DSC_SHORT(0, 0xb0, 0x06),
	DSC_LONG(0, 0xb5, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14,
		 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14,
		 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14, 0x14),
	DSC_SHORT(0, 0xb0, 0x17),
	DSC_SHORT(0, 0x95, 0x30),
};

static const struct samsung_oneplus_dsc_cmd samsung_oneplus_hbm_fingerprint_off[] = {
	DSC_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_SHORT(0, 0x92, 0x02),
	DSC_LONG(0, 0xf0, 0xa5, 0xa5),
	DSC_LONG(0, 0x51, 0x03, 0xff),
};

static const struct samsung_oneplus_dsc_cmd samsung_oneplus_hbm_normal[] = {
	DSC_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_SHORT(0, 0xc7, 0x23),
	DSC_SHORT(0, 0xb0, 0x34),
	DSC_SHORT(0, 0xb1, 0x6d),
	DSC_SHORT(0, 0xb0, 0x06),
	DSC_LONG(0, 0xb1, 0x40, 0x00, 0x00, 0x1f, 0x0f, 0x18, 0x08,
		 0x30, 0x60, 0x90, 0xf0, 0xdc, 0xfc, 0xfc, 0x00,
		 0x00, 0x01, 0x12, 0x23, 0x40, 0x08, 0x30, 0x60,
		 0x90, 0xf0, 0x66, 0xdc, 0x6c, 0xfa, 0x8a, 0x18),
	DSC_SHORT(0, 0xb0, 0x06),
	DSC_LONG(0, 0xb5, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50,
		 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50,
		 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50, 0x50),
	DSC_SHORT(0, 0xb0, 0x17),
	DSC_SHORT(0, 0x95, 0x00),
};

static int samsung_oneplus_dsc_run_hbm(struct samsung_oneplus_dsc *ctx,
				       const struct samsung_oneplus_dsc_cmd *cmd,
				       size_t count)
{
	return samsung_oneplus_dsc_send_cmd_set(ctx, cmd, count, 0);
}

static bool samsung_oneplus_dsc_has_hbm_brightness(const struct samsung_oneplus_dsc *ctx)
{
	return ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_BRIGHTNESS ||
	       ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_BRIGHTNESS_UNKNOWN;
}

static const struct samsung_oneplus_dsc_cmd s6e3fc2x01_boost[] = {
	DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_SHORT(0, 0x53, 0xe0),
	DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
};

static const struct samsung_oneplus_dsc_cmd s6e3fc2x01_normal[] = {
	DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_DCS_LONG(0, 0xb7, 0x00, 0x01, 0x5b),
	DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_DCS_LONG(0, 0x53, 0x20),
	DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
};

static const struct samsung_oneplus_dsc_cmd s6e3fc2x01_optical_off[] = {
	DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_DCS_LONG(0, 0xbd, 0x00, 0x02),
	DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	DSC_SHORT(0, 0x53, 0x20),
};

static int s6e3fc2x01_program_hbm(struct samsung_oneplus_dsc *ctx, bool enable, bool doze)
{
	const struct samsung_oneplus_dsc_cmd optical_on[] = {
		DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
		DSC_SHORT(0, 0xb0, 0x08),
		DSC_SHORT(0, 0xb7, 0x12),
		DSC_DCS_LONG(doze ? 32 : 16, 0xf0, 0xa5, 0xa5),
		DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
		DSC_DCS_LONG(0, 0xb7, 0x00, 0x01, 0x5b),
		DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
		DSC_SHORT(0, 0x53, 0xe0),
		DSC_DCS_LONG(14, 0x51, 0x03, 0xff),
		DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
		DSC_DCS_LONG(0, 0xbd, 0x00, 0x00),
		DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
		DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
		DSC_DCS_LONG(0, 0xb7, 0x00, 0x01, 0x53),
		DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
	};

	if (samsung_oneplus_dsc_has_hbm_brightness(ctx)) {
		if (enable)
			return samsung_oneplus_dsc_run_hbm(ctx, s6e3fc2x01_boost,
						    ARRAY_SIZE(s6e3fc2x01_boost));
		return samsung_oneplus_dsc_run_hbm(ctx, s6e3fc2x01_normal,
						    ARRAY_SIZE(s6e3fc2x01_normal));
	}

	if (enable)
		return samsung_oneplus_dsc_run_hbm(ctx, optical_on, ARRAY_SIZE(optical_on));
	return samsung_oneplus_dsc_run_hbm(ctx, s6e3fc2x01_optical_off,
						    ARRAY_SIZE(s6e3fc2x01_optical_off));
}

static int samsung_oneplus_dsc_program_hbm(struct samsung_oneplus_dsc *ctx,
					   bool enable, bool doze)
{
	const struct samsung_oneplus_dsc_cmd pre_60hz = DSC_SHORT(17, 0x53, 0x30);
	const struct samsung_oneplus_dsc_cmd post_hbm = DSC_SHORT(0, 0x53, ctx->control_display);
	bool brightness_hbm = samsung_oneplus_dsc_has_hbm_brightness(ctx);
	bool hz90 = ctx->control_display == 0x30;
	u8 frame_ms = hz90 ? 12 : 17;
	u8 gain = brightness_hbm ? 0x53 : enable ? 0x93 : 0x13;
	const struct samsung_oneplus_dsc_cmd gain_cmds[] = {
		DSC_LONG(0, 0xf0, 0x5a, 0x5a),
		DSC_SHORT(0, 0xb0, 0x02),
		DSC_SHORT(0, 0xb5, gain),
		DSC_LONG(0, 0xf0, 0xa5, 0xa5),
	};
	const struct samsung_oneplus_dsc_cmd lock =
		DSC_LONG(!enable && brightness_hbm ? frame_ms : 0, 0xf0, 0xa5, 0xa5);
	const struct samsung_oneplus_dsc_cmd control =
		DSC_SHORT(frame_ms, 0x53, ctx->control_display);
	const struct samsung_oneplus_dsc_cmd optical_hbm_on[] = {
		DSC_LONG(hz90 ? 16 : 20, 0xf0, 0xa5, 0xa5),
		DSC_SHORT(0, 0x53, ctx->control_display),
		DSC_LONG(hz90 ? 12 : 13, 0x51, 0x0f, 0xff),
		DSC_LONG(0, 0xf0, 0x5a, 0x5a),
		DSC_SHORT(0, 0x92, 0x00),
		DSC_LONG(0, 0xf0, 0xa5, 0xa5),
		DSC_SHORT(0, 0x53, 0x30), /* 90 Hz only */
	};
	int ret;

	WRITE_ONCE(ctx->dbv_valid, false);
	WRITE_ONCE(ctx->dc_pcc_active, false);
	atomic64_set(&ctx->optical_pcc, 0);
	ctx->dc_applied_valid = false;
	ctx->dc_restore_pending = false;
	if (ctx->s6e3fc2x01)
		return s6e3fc2x01_program_hbm(ctx, enable, doze);

	ret = samsung_oneplus_dsc_run_hbm(ctx, gain_cmds, ARRAY_SIZE(gain_cmds));
	if (ret)
		return ret;

	if (enable) {
		ret = samsung_oneplus_dsc_run_hbm(ctx, samsung_oneplus_hbm_boost,
						  ARRAY_SIZE(samsung_oneplus_hbm_boost));
		if (ret)
			return ret;
		if (brightness_hbm) {
			ret = samsung_oneplus_dsc_run_hbm(ctx, &lock, 1);
			if (ret)
				return ret;
			return samsung_oneplus_dsc_run_hbm(ctx, &control, 1);
		}
		return samsung_oneplus_dsc_run_hbm(ctx, optical_hbm_on,
						  ARRAY_SIZE(optical_hbm_on) - !hz90);
	}

	if (!brightness_hbm) {
		if (!hz90 && !doze) {
			ret = samsung_oneplus_dsc_run_hbm(ctx, &pre_60hz, 1);
			if (ret)
				return ret;
		}
		ret = samsung_oneplus_dsc_run_hbm(ctx, samsung_oneplus_hbm_fingerprint_off,
						  ARRAY_SIZE(samsung_oneplus_hbm_fingerprint_off));
		if (ret)
			return ret;
	}

	ret = samsung_oneplus_dsc_run_hbm(ctx, samsung_oneplus_hbm_normal,
					  ARRAY_SIZE(samsung_oneplus_hbm_normal));
	if (ret)
		return ret;

	ret = samsung_oneplus_dsc_run_hbm(ctx, &lock, 1);
	if (!ret && !brightness_hbm && !doze)
		ret = samsung_oneplus_dsc_run_hbm(ctx, &post_hbm, 1);

	return ret;
}

static int samsung_oneplus_dsc_write_brightness(struct samsung_oneplus_dsc *ctx,
						u16 level)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	unsigned long saved_flags = dsi->mode_flags;
	int ret;

	lockdep_assert_held(&ctx->io_lock);
	if (ctx->dbv_valid && ctx->applied_dbv == level)
		return 0;
	samsung_oneplus_mark_dsi_activity(ctx);
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, level);
	dsi->mode_flags = saved_flags;
	if (!ret) {
		ctx->applied_dbv = level;
		ctx->dbv_valid = true;
	} else {
		ctx->dbv_valid = false;
	}
	return ret;
}

static int samsung_oneplus_dsc_hbm_restore(struct samsung_oneplus_dsc *ctx, bool doze)
{
	static const u8 lock[] = { 0xf0, 0xa5, 0xa5 };
	bool brightness_hbm = samsung_oneplus_dsc_has_hbm_brightness(ctx);
	int ret;

	lockdep_assert_held(&ctx->io_lock);
	ret = samsung_oneplus_dsc_program_hbm(ctx, false, doze);
	if (ret)
		samsung_oneplus_dsc_write(ctx->dsi, ctx->s6e3fc2x01 ?
					  MIPI_DSI_DCS_LONG_WRITE : MIPI_DSI_GENERIC_LONG_WRITE,
					  0, lock, sizeof(lock));
	else if (!doze)
		ret = samsung_oneplus_dsc_write_brightness(ctx, ctx->brightness);

	if (ret) {
		ctx->hbm_state = brightness_hbm ? SAMSUNG_ONEPLUS_HBM_BRIGHTNESS_UNKNOWN :
						 SAMSUNG_ONEPLUS_HBM_UNKNOWN;
		return ret;
	}

	ctx->hbm_state = SAMSUNG_ONEPLUS_HBM_OFF;
	return 0;
}

static int samsung_oneplus_dsc_hbm_off(struct samsung_oneplus_dsc *ctx)
{
	return samsung_oneplus_dsc_hbm_restore(ctx, false);
}

/*
 * The S6E3HC2 and S6E3FC2X01 share the stock optical dimming curve.
 * Each panel programs its own HBM level.
 */
struct samsung_oneplus_brightness_alpha {
	u16 level;
	u8 alpha;
};

static const struct samsung_oneplus_brightness_alpha samsung_oneplus_optical_alpha[] = {
	{ 0, 255 }, { 1, 241 }, { 2, 240 }, { 3, 238 }, { 4, 236 },
	{ 6, 235 }, { 10, 231 }, { 20, 223 }, { 30, 216 }, { 45, 208 },
	{ 70, 197 }, { 100, 185 }, { 150, 175 }, { 227, 153 }, { 300, 136 },
	{ 400, 118 }, { 500, 102 }, { 600, 89 }, { 800, 66 }, { 1023, 42 },
};

static u8 samsung_oneplus_brightness_alpha(const struct samsung_oneplus_brightness_alpha *curve,
					   unsigned int count, int x)
{
	if (!count)
		return 0;
	if (x <= curve[0].level)
		return curve[0].alpha;

	for (unsigned int i = 1; i < count; i++) {
		int xb = curve[i].level;
		int xa = curve[i - 1].level;
		int ya = curve[i - 1].alpha;
		int delta = curve[i].alpha - ya;

		if (x > xb)
			continue;
		if (xb == xa)
			return curve[i].alpha;

		return clamp_val(ya + DIV_ROUND_CLOSEST(delta * (x - xa), xb - xa),
				 0, U8_MAX);
	}

	return curve[count - 1].alpha;
}

static u8 samsung_oneplus_effective_alpha(const struct samsung_oneplus_dsc *ctx)
{
	u8 override = READ_ONCE(ctx->dim_alpha_override);

	if (override)
		return override;

	return samsung_oneplus_brightness_alpha(samsung_oneplus_optical_alpha,
						ARRAY_SIZE(samsung_oneplus_optical_alpha),
						ctx->brightness);
}

static int samsung_oneplus_fingerprint_alpha(void *data,
					     enum msm_dpu_fingerprint_scene scene)
{
	struct samsung_oneplus_dsc *ctx = data;

	guard(mutex)(&ctx->io_lock);
	if (!ctx->prepared)
		return -EPIPE;
	if (scene == MSM_DPU_FINGERPRINT_DOZE) {
		if (READ_ONCE(ctx->aod_requested_mode) != 2)
			return -EOPNOTSUPP;
	} else if (!ctx->brightness) {
		return -EPIPE;
	}

	return samsung_oneplus_effective_alpha(ctx);
}

static u64 samsung_oneplus_q48_pow(u64 base_q48, unsigned int exp)
{
	u64 acc = BIT_ULL(48);

	while (exp--)
		acc = mul_u64_u64_shr(acc, base_q48, 48);

	return acc;
}

static u64 samsung_oneplus_q48_gamma22(u32 pcc)
{
	u64 g = (u64)pcc << 33;
	u64 r_lo = 0;
	u64 r_hi = BIT_ULL(48);

	for (unsigned int iter = 0; iter < 48; iter++) {
		u64 mid = r_lo + ((r_hi - r_lo) >> 1);

		if (samsung_oneplus_q48_pow(mid, 5) >= g)
			r_hi = mid;
		else
			r_lo = mid + 1;
	}

	return mul_u64_u64_shr(mul_u64_u64_shr(g, g, 48), r_hi, 48);
}

static u16 samsung_oneplus_q48_inv_gamma22(u64 target_q48, u32 lo, u32 hi)
{
	u32 y_lo = lo;
	u32 y_hi = hi;
	u16 best;

	while (y_lo < y_hi) {
		u32 mid = y_lo + ((y_hi - y_lo) >> 1);

		if (samsung_oneplus_q48_gamma22(mid) >= target_q48)
			y_hi = mid;
		else
			y_lo = mid + 1;
	}

	best = y_lo;
	if (best > lo) {
		u64 prev_l = samsung_oneplus_q48_gamma22(best - 1);
		u64 curr_l = samsung_oneplus_q48_gamma22(best);

		if (target_q48 >= prev_l && curr_l >= target_q48 &&
		    (target_q48 - prev_l) < (curr_l - target_q48))
			best--;
	}

	return best;
}

static void samsung_oneplus_rebuild_dc_lut_locked(struct samsung_oneplus_dsc *ctx,
						  u16 floor)
{
	u64 l_min_260, l_min_q48;
	u16 min_pcc, prev_y;
	unsigned int x;

	floor = clamp_t(u16, floor, SAMSUNG_ONEPLUS_MIN_DC_FLOOR,
			SAMSUNG_ONEPLUS_MAX_BRIGHTNESS);
	if (ctx->dc_lut_floor_dbv == floor)
		return;

	/* Preserve DBV 1 luminance (~1.85 nits) across arbitrary DC floors. */
	l_min_260 = samsung_oneplus_q48_gamma22(ctx->dc_base_min_pcc);
	l_min_q48 = div_u64(l_min_260 * SAMSUNG_ONEPLUS_MIN_DC_FLOOR + (floor >> 1),
			    floor);
	min_pcc = samsung_oneplus_q48_inv_gamma22(l_min_q48, 256U,
						  ctx->dc_base_min_pcc);
	l_min_q48 = samsung_oneplus_q48_gamma22(min_pcc);

	ctx->dc_min_pcc = min_pcc;
	ctx->dc_lut_floor_dbv = floor;
	ctx->dc_pcc_lut[0] = 0;
	ctx->dc_pcc_lut[1] = min_pcc;
	for (x = floor; x <= SAMSUNG_ONEPLUS_MAX_BRIGHTNESS; x++)
		ctx->dc_pcc_lut[x] = MSM_DPU_PCC_IDENTITY;

	prev_y = min_pcc;
	for (x = 2; x < floor; x++) {
		u64 l_x = l_min_q48 +
			  div_u64((BIT_ULL(48) - l_min_q48) * (x - 1),
				  floor - 1);
		u16 best = samsung_oneplus_q48_inv_gamma22(l_x, min_pcc,
							   MSM_DPU_PCC_IDENTITY);

		if (best < prev_y)
			best = prev_y;
		ctx->dc_pcc_lut[x] = best;
		prev_y = best;
	}
}

static void samsung_oneplus_init_dc_lut(struct samsung_oneplus_dsc *ctx,
					struct device *dev)
{
	static const s32 default_rgb_offset_ppm[3] = { 47000, -2000, 35300 };
	static const s32 default_60hz_offset_ppm[3] = { 31300, -1300, 23500 };
	u32 val, raw_offsets[3];

	ctx->dc_floor_dbv = ctx->s6e3fc2x01 ? SAMSUNG_ONEPLUS_MIN_DC_FLOOR :
					     SAMSUNG_ONEPLUS_DEFAULT_DC_FLOOR;
	if (!of_property_read_u32(dev->of_node, "samsung,dc-floor-dbv", &val))
		ctx->dc_floor_dbv = clamp_t(u32, val,
					    SAMSUNG_ONEPLUS_MIN_DC_FLOOR,
					    SAMSUNG_ONEPLUS_MAX_BRIGHTNESS);

	ctx->dc_base_min_pcc = SAMSUNG_ONEPLUS_DEFAULT_DC_MIN_PCC;
	if (!of_property_read_u32(dev->of_node, "samsung,dc-min-pcc", &val))
		ctx->dc_base_min_pcc = clamp_t(u32, val, 256U,
					       MSM_DPU_PCC_IDENTITY);

	if (!of_property_read_u32_array(dev->of_node, "samsung,dc-rgb-offset-ppm",
					raw_offsets, ARRAY_SIZE(raw_offsets))) {
		for (unsigned int i = 0; i < ARRAY_SIZE(raw_offsets); i++)
			ctx->dc_rgb_offset_ppm[i] =
				clamp_t(s32, (s32)raw_offsets[i],
					-SAMSUNG_ONEPLUS_MAX_RGB_OFFSET_PPM,
					SAMSUNG_ONEPLUS_MAX_RGB_OFFSET_PPM);
	} else {
		memcpy(ctx->dc_rgb_offset_ppm,
		       ctx->s6e3fc2x01 ? default_60hz_offset_ppm : default_rgb_offset_ppm,
		       sizeof(ctx->dc_rgb_offset_ppm));
	}

	if (!of_property_read_u32_array(dev->of_node,
					"samsung,dc-rgb-offset-60hz-ppm",
					raw_offsets, ARRAY_SIZE(raw_offsets))) {
		for (unsigned int i = 0; i < ARRAY_SIZE(raw_offsets); i++)
			ctx->dc_rgb_offset_60hz_ppm[i] =
				clamp_t(s32, (s32)raw_offsets[i],
					-SAMSUNG_ONEPLUS_MAX_RGB_OFFSET_PPM,
					SAMSUNG_ONEPLUS_MAX_RGB_OFFSET_PPM);
	} else {
		for (unsigned int i = 0; i < ARRAY_SIZE(ctx->dc_rgb_offset_60hz_ppm); i++)
			ctx->dc_rgb_offset_60hz_ppm[i] =
				div_s64((s64)ctx->dc_rgb_offset_ppm[i] * 2, 3);
	}

	ctx->dc_lut_floor_dbv = 0;
	samsung_oneplus_rebuild_dc_lut_locked(ctx, ctx->dc_floor_dbv);
}

static u16 samsung_oneplus_dc_effective_floor(const struct samsung_oneplus_dsc *ctx)
{
	u16 requested, thermal_cap;

	if (!ctx->dc_mode)
		return 0;

	requested = ctx->dc_mode == SAMSUNG_ONEPLUS_DC_MODE_FULL ?
		    SAMSUNG_ONEPLUS_MAX_BRIGHTNESS : ctx->dc_floor_dbv;
	thermal_cap = SAMSUNG_ONEPLUS_MAX_BRIGHTNESS -
		      min_t(u16, READ_ONCE(ctx->cooling_target),
			    SAMSUNG_ONEPLUS_MAX_BRIGHTNESS);
	if (thermal_cap < SAMSUNG_ONEPLUS_MIN_DC_FLOOR)
		return 0;

	return min(requested, thermal_cap);
}

static u16 samsung_oneplus_dc_channel_pcc(const struct samsung_oneplus_dsc *ctx,
					  u16 brightness, bool hz90,
					  unsigned int ch)
{
	const s32 *offsets = hz90 ? ctx->dc_rgb_offset_ppm :
				    ctx->dc_rgb_offset_60hz_ppm;
	u16 clamped = min_t(u16, brightness, SAMSUNG_ONEPLUS_MAX_BRIGHTNESS);
	u16 base = ctx->dc_pcc_lut[clamped];
	s64 adj_ppm, scaled;

	/* Keep mid/high luminance (DBV >= 260) D65 neutral across all floors. */
	if (clamped >= SAMSUNG_ONEPLUS_DC_DROOP_KNEE_DBV)
		return clamp_t(u16, base, 1, MSM_DPU_PCC_IDENTITY);

	adj_ppm = div_s64((s64)offsets[ch] *
			  (SAMSUNG_ONEPLUS_DC_DROOP_KNEE_DBV - clamped),
			  SAMSUNG_ONEPLUS_DC_DROOP_KNEE_DBV);
	scaled = div_s64((s64)base * (1000000LL + adj_ppm) + 500000LL,
			 1000000LL);
	return clamp_t(s64, scaled, 1, MSM_DPU_PCC_IDENTITY);
}

static bool
samsung_oneplus_dc_power_active(enum msm_dpu_panel_power_state power_state)
{
	return power_state == MSM_DPU_PANEL_ON ||
	       power_state == MSM_DPU_PANEL_DOZE_LP1 ||
	       power_state == MSM_DPU_PANEL_DOZE_LP2;
}

static bool
samsung_oneplus_dc_should_engage_state(const struct samsung_oneplus_dsc *ctx,
				       u16 brightness,
				       enum msm_dpu_panel_power_state power_state)
{
	u16 floor = samsung_oneplus_dc_effective_floor(ctx);

	return IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DC_DIMMING) &&
	       floor >= SAMSUNG_ONEPLUS_MIN_DC_FLOOR && ctx->prepared &&
	       brightness > 0 && brightness < floor &&
	       ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_OFF &&
	       !ctx->optical_hbm &&
	       READ_ONCE(ctx->aod_requested_mode) == 0 &&
	       samsung_oneplus_dc_power_active(power_state);
}

static bool samsung_oneplus_dc_should_engage(const struct samsung_oneplus_dsc *ctx,
					     u16 brightness)
{
	return samsung_oneplus_dc_should_engage_state(ctx, brightness,
						      READ_ONCE(ctx->power_state));
}

static struct msm_dpu_dc_dimming
samsung_oneplus_dc_target(struct samsung_oneplus_dsc *ctx, unsigned int vrefresh,
			  enum msm_dpu_panel_power_state power_state)
{
	u16 floor;
	bool hz90;

	lockdep_assert_held(&ctx->io_lock);

	if (!samsung_oneplus_dc_should_engage_state(ctx, ctx->brightness, power_state))
		return (struct msm_dpu_dc_dimming){};

	floor = samsung_oneplus_dc_effective_floor(ctx);
	samsung_oneplus_rebuild_dc_lut_locked(ctx, floor);
	hz90 = !ctx->s6e3fc2x01 &&
	       (vrefresh ? (vrefresh >= 75) : (ctx->control_display == 0x30));

	return (struct msm_dpu_dc_dimming) {
		.enable = true,
		.r_pcc = samsung_oneplus_dc_channel_pcc(ctx, ctx->brightness, hz90, 0),
		.g_pcc = samsung_oneplus_dc_channel_pcc(ctx, ctx->brightness, hz90, 1),
		.b_pcc = samsung_oneplus_dc_channel_pcc(ctx, ctx->brightness, hz90, 2),
	};
}

static void samsung_oneplus_dc_restore_if_pending(struct samsung_oneplus_dsc *ctx)
{
	guard(mutex)(&ctx->io_lock);
	if (ctx->dc_restore_pending && ctx->prepared &&
	    ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_OFF && !ctx->optical_hbm &&
	    !samsung_oneplus_dc_should_engage(ctx, ctx->brightness)) {
		if (!samsung_oneplus_dsc_write_brightness(ctx, ctx->brightness))
			ctx->dc_restore_pending = false;
	}
}

#define SAMSUNG_ONEPLUS_DC_COALESCE_MS	24

static void samsung_oneplus_queue_dc_update(struct samsung_oneplus_dsc *ctx,
					    bool coalesce)
{
	unsigned long delay = coalesce ?
			      msecs_to_jiffies(SAMSUNG_ONEPLUS_DC_COALESCE_MS) : 0;

	mod_delayed_work(system_wq, &ctx->dc_update_work, delay);
}

static bool samsung_oneplus_dc_sf_commit_active(struct samsung_oneplus_dsc *ctx)
{
	guard(mutex)(&ctx->sysfs_lock);
	if (!ctx->sysfs_connector || !ctx->dc_registered)
		return false;

	return msm_dpu_dc_dimming_commit_active(ctx->sysfs_connector);
}

static bool samsung_oneplus_dc_update_needed_locked(struct samsung_oneplus_dsc *ctx)
{
	struct msm_dpu_dc_dimming target;

	lockdep_assert_held(&ctx->io_lock);
	if (!ctx->dc_applied_valid)
		return true;

	target = samsung_oneplus_dc_target(ctx, ctx->dc_vrefresh,
					   READ_ONCE(ctx->power_state));
	if (!msm_dpu_dc_dimming_equal(ctx->dc_applied, target))
		return true;

	if (target.enable) {
		u16 floor = samsung_oneplus_dc_effective_floor(ctx);

		return floor && (!ctx->dbv_valid || ctx->applied_dbv != floor);
	}

	if (!ctx->prepared || ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF ||
	    ctx->optical_hbm)
		return false;

	return ctx->dc_restore_pending ||
	       (ctx->dbv_valid && ctx->applied_dbv != ctx->brightness);
}

static struct msm_dpu_dc_dimming
samsung_oneplus_read_dc(void *data, unsigned int vrefresh,
			enum msm_dpu_panel_power_state power_state)
{
	struct samsung_oneplus_dsc *ctx = data;

	guard(mutex)(&ctx->io_lock);
	if (vrefresh)
		ctx->dc_vrefresh = vrefresh;
	return samsung_oneplus_dc_target(ctx, vrefresh, power_state);
}

static int samsung_oneplus_prepare_dc(void *data, struct msm_dpu_dc_dimming dimming)
{
	struct samsung_oneplus_dsc *ctx = data;
	bool was_active;
	u16 floor;
	int ret = 0;

	guard(mutex)(&ctx->io_lock);
	ctx->dc_applied = dimming;
	ctx->dc_applied_valid = true;
	atomic64_set(&ctx->optical_pcc,
		     dimming.enable ?
		     ((1ULL << 48) | ((u64)dimming.r_pcc << 32) |
		      ((u64)dimming.g_pcc << 16) | dimming.b_pcc) : 0);

	if (dimming.enable) {
		floor = samsung_oneplus_dc_effective_floor(ctx);
		ctx->dc_restore_pending = false;
		WRITE_ONCE(ctx->dc_pcc_active, true);
		if (!floor) {
			ret = 0;
		} else if (ctx->dbv_valid && ctx->applied_dbv == floor) {
			ret = 0;
		} else if (ctx->dbv_valid && ctx->applied_dbv > floor) {
			/*
			 * Lower DBV before scanning out brighter PCC/GC when stepping
			 * down to a lower floor; raise DBV in finish_dc after transfer
			 * when stepping up to a higher floor to avoid a white flash.
			 */
			ret = samsung_oneplus_dsc_write_brightness(ctx, floor);
		} else {
			return 1;
		}
		if (!ret && !samsung_oneplus_dc_update_needed_locked(ctx))
			cancel_delayed_work(&ctx->dc_update_work);
		return ret;
	}

	was_active = ctx->dc_pcc_active;
	WRITE_ONCE(ctx->dc_pcc_active, false);

	if (!ctx->prepared || ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF ||
	    ctx->optical_hbm) {
		ctx->dc_restore_pending = false;
		cancel_delayed_work(&ctx->dc_update_work);
		return 0;
	}

	if (ctx->dc_restore_pending ||
	    (ctx->dbv_valid && ctx->applied_dbv != ctx->brightness)) {
		/*
		 * Wait for the identity PCC frame to land in panel GRAM before
		 * lowering DBV so DC-attenuated pixels are not scanned out at
		 * the lower hardware brightness.
		 */
		if (was_active && ctx->brightness > 0 && ctx->dbv_valid &&
		    ctx->brightness < ctx->applied_dbv) {
			ctx->dc_restore_pending = true;
			return 1;
		}
		ret = samsung_oneplus_dsc_write_brightness(ctx, ctx->brightness);
		if (!ret)
			ctx->dc_restore_pending = false;
	}

	if (!ret && !samsung_oneplus_dc_update_needed_locked(ctx))
		cancel_delayed_work(&ctx->dc_update_work);
	return ret;
}

static int samsung_oneplus_finish_dc(void *data, struct msm_dpu_dc_dimming dimming)
{
	struct samsung_oneplus_dsc *ctx = data;
	struct msm_dpu_dc_dimming target;
	u16 floor;
	int ret;

	guard(mutex)(&ctx->io_lock);
	if (!dimming.enable) {
		if (!ctx->prepared || ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF ||
		    ctx->optical_hbm) {
			ctx->dc_restore_pending = false;
			return 0;
		}
		if (samsung_oneplus_dc_should_engage(ctx, ctx->brightness)) {
			ctx->dc_restore_pending = false;
			samsung_oneplus_queue_dc_update(ctx, false);
			return 0;
		}
		if (ctx->dc_restore_pending ||
		    (ctx->dbv_valid && ctx->applied_dbv != ctx->brightness)) {
			ret = samsung_oneplus_dsc_write_brightness(ctx, ctx->brightness);
			if (!ret)
				ctx->dc_restore_pending = false;
			return ret;
		}
		return 0;
	}

	floor = samsung_oneplus_dc_effective_floor(ctx);
	target = samsung_oneplus_dc_target(ctx, 0, READ_ONCE(ctx->power_state));
	if (!target.enable || !floor) {
		samsung_oneplus_queue_dc_update(ctx, false);
		return 0;
	}

	ret = samsung_oneplus_dsc_write_brightness(ctx, floor);
	if (ret) {
		samsung_oneplus_dsc_write_brightness(ctx, ctx->brightness);
		return ret;
	}

	if (!msm_dpu_dc_dimming_equal(target, dimming))
		samsung_oneplus_queue_dc_update(ctx, false);

	return 0;
}

static const struct msm_dpu_dc_dimming_ops samsung_oneplus_dc_ops = {
	.read = samsung_oneplus_read_dc,
	.prepare = samsung_oneplus_prepare_dc,
	.finish = samsung_oneplus_finish_dc,
};

static void samsung_oneplus_dc_update_work(struct work_struct *work)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(to_delayed_work(work), struct samsung_oneplus_dsc,
			     dc_update_work);
	struct drm_connector *connector;
	struct drm_device *dev;
	bool needed;
	int ret;

	scoped_guard(mutex, &ctx->io_lock)
		needed = samsung_oneplus_dc_update_needed_locked(ctx);
	if (!needed)
		return;

	scoped_guard(mutex, &ctx->sysfs_lock) {
		connector = ctx->sysfs_connector;
		if (!connector || !ctx->dc_registered)
			return;
		dev = connector->dev;
		drm_dev_get(dev);
		drm_connector_get(connector);
	}

	ret = msm_dpu_update_dc_dimming(connector);
	if (ret && ret != -EAGAIN)
		dev_err_ratelimited(&ctx->dsi->dev, "failed to update DC dimming: %d\n", ret);
	samsung_oneplus_dc_restore_if_pending(ctx);
	drm_connector_put(connector);
	drm_dev_put(dev);
}

static ssize_t dimlayer_bl_en_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dimlayer_bl_en_attr);

	guard(mutex)(&ctx->io_lock);
	return sysfs_emit(buf, "%u\n", ctx->dc_mode);
}

static ssize_t dimlayer_bl_en_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dimlayer_bl_en_attr);
	struct drm_connector *connector = dev_get_drvdata(dev);
	u8 mode, prev_mode;
	bool enable;
	int ret;

	ret = kstrtou8(buf, 10, &mode);
	if (ret) {
		ret = kstrtobool(buf, &enable);
		if (ret)
			return ret;
		mode = enable ? SAMSUNG_ONEPLUS_DC_MODE_HYBRID :
				SAMSUNG_ONEPLUS_DC_MODE_OFF;
	} else if (mode > SAMSUNG_ONEPLUS_DC_MODE_FULL) {
		return -EINVAL;
	}

	guard(mutex)(&ctx->dc_request_lock);
	scoped_guard(mutex, &ctx->io_lock) {
		prev_mode = ctx->dc_mode;
		if (prev_mode == mode) {
			samsung_oneplus_sensor_report(&ctx->dc_sensor, mode != 0);
			return count;
		}
		WRITE_ONCE(ctx->dc_mode, mode);
		ctx->dc_restore_pending = !mode;
	}

	ret = msm_dpu_update_dc_dimming(connector);
	if (ret) {
		scoped_guard(mutex, &ctx->io_lock) {
			WRITE_ONCE(ctx->dc_mode, prev_mode);
			ctx->dc_restore_pending = !prev_mode;
		}
		samsung_oneplus_queue_dc_update(ctx, false);
		return ret;
	}

	samsung_oneplus_dc_restore_if_pending(ctx);
	samsung_oneplus_sensor_report(&ctx->dc_sensor, mode != 0);
	return count;
}

static ssize_t dc_floor_dbv_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dc_floor_dbv_attr);

	guard(mutex)(&ctx->io_lock);
	return sysfs_emit(buf, "%u\n", ctx->dc_floor_dbv);
}

static ssize_t dc_floor_dbv_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dc_floor_dbv_attr);
	struct drm_connector *connector = dev_get_drvdata(dev);
	u16 floor, prev_floor;
	bool active;
	int ret;

	ret = kstrtou16(buf, 10, &floor);
	if (ret)
		return ret;
	if (floor < SAMSUNG_ONEPLUS_MIN_DC_FLOOR ||
	    floor > SAMSUNG_ONEPLUS_MAX_BRIGHTNESS)
		return -EINVAL;

	guard(mutex)(&ctx->dc_request_lock);
	scoped_guard(mutex, &ctx->io_lock) {
		prev_floor = ctx->dc_floor_dbv;
		if (prev_floor == floor)
			return count;
		ctx->dc_floor_dbv = floor;
		active = ctx->dc_mode == SAMSUNG_ONEPLUS_DC_MODE_HYBRID;
		if (active) {
			u16 eff = samsung_oneplus_dc_effective_floor(ctx);

			if (eff)
				samsung_oneplus_rebuild_dc_lut_locked(ctx, eff);
			ctx->dc_restore_pending =
				!samsung_oneplus_dc_should_engage(ctx, ctx->brightness);
		}
	}

	if (!active)
		return count;

	ret = msm_dpu_update_dc_dimming(connector);
	if (ret) {
		scoped_guard(mutex, &ctx->io_lock) {
			u16 eff;

			ctx->dc_floor_dbv = prev_floor;
			eff = samsung_oneplus_dc_effective_floor(ctx);
			if (eff)
				samsung_oneplus_rebuild_dc_lut_locked(ctx, eff);
			ctx->dc_restore_pending = false;
		}
		samsung_oneplus_queue_dc_update(ctx, false);
		return ret;
	}

	samsung_oneplus_dc_restore_if_pending(ctx);
	return count;
}

static int samsung_oneplus_fingerprint_hbm(void *data, enum msm_dpu_fingerprint_scene scene,
					   bool enable)
{
	struct samsung_oneplus_dsc *ctx = data;
	bool doze = scene == MSM_DPU_FINGERPRINT_DOZE;
	int ret;

	guard(mutex)(&ctx->panel.follower_lock);
	if (enable && !gf9508_panel_sensor_available_locked(&ctx->panel))
		return -ENODEV;

	guard(mutex)(&ctx->io_lock);
	if (!enable) {
		doze = doze && READ_ONCE(ctx->aod_requested_mode) == 2;
		if (!ctx->optical_hbm) {
			if (ctx->dc_mode && ctx->prepared &&
			    (ctx->dc_pcc_active ||
			     samsung_oneplus_dc_should_engage(ctx, ctx->brightness)))
				samsung_oneplus_queue_dc_update(ctx, false);
			return 0;
		}

		ret = samsung_oneplus_dsc_hbm_restore(ctx, doze);
		if (ret) {
			samsung_oneplus_dsc_write_brightness(ctx, 0);
		} else {
			ctx->optical_hbm = false;
			if (ctx->dc_mode)
				samsung_oneplus_queue_dc_update(ctx, false);
		}
		return ret;
	}

	if (!ctx->prepared || (!doze && !ctx->brightness))
		return -EPIPE;
	if (doze && READ_ONCE(ctx->aod_requested_mode) != 2)
		return -EOPNOTSUPP;
	if (ctx->optical_hbm && ctx->optical_scene == scene &&
	    ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_ON)
		return 0;
	if (!ctx->optical_hbm && ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF)
		return -EBUSY;
	if (ctx->optical_hbm) {
		ret = samsung_oneplus_dsc_hbm_restore(ctx, doze);
		if (ret)
			return ret;
	}

	ctx->optical_hbm = true;
	ctx->optical_scene = scene;
	ret = samsung_oneplus_dsc_program_hbm(ctx, true, doze);
	if (ret) {
		if (samsung_oneplus_dsc_hbm_restore(ctx, doze))
			samsung_oneplus_dsc_write_brightness(ctx, 0);
		else
			ctx->optical_hbm = false;
		return ret;
	}

	ctx->hbm_state = SAMSUNG_ONEPLUS_HBM_ON;
	return 0;
}

static void samsung_oneplus_fingerprint_ready(void *data, bool ready)
{
	struct samsung_oneplus_dsc *ctx = data;

	guard(mutex)(&ctx->panel.follower_lock);
	guard(mutex)(&ctx->io_lock);
	ready = ready && ctx->prepared && ctx->optical_hbm &&
		ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_ON;
	if (ctx->optical_scene == MSM_DPU_FINGERPRINT_DOZE)
		ready = ready && READ_ONCE(ctx->aod_requested_mode) == 2;
	else
		ready = ready && ctx->brightness;
	ctx->optical_withdrawal_pending = false;
	gf9508_report_display_ready_locked(&ctx->panel, ready);
}

static void samsung_oneplus_fingerprint_withdraw_work(struct work_struct *work)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(work, struct samsung_oneplus_dsc, optical_withdraw_work);

	guard(mutex)(&ctx->panel.follower_lock);
	guard(mutex)(&ctx->io_lock);
	if (ctx->optical_withdrawal_pending) {
		ctx->optical_withdrawal_pending = false;
		gf9508_report_display_ready_locked(&ctx->panel, false);
	}
}

static const struct msm_dpu_fingerprint_panel_ops samsung_oneplus_fingerprint_ops = {
	.read_dim_alpha = samsung_oneplus_fingerprint_alpha,
	.set_hbm = samsung_oneplus_fingerprint_hbm,
	.report_ready = samsung_oneplus_fingerprint_ready,
};

static bool samsung_oneplus_fp_restore_ready(struct samsung_oneplus_dsc *ctx)
{
	return READ_ONCE(ctx->fp_dim_restore_pending) &&
	       READ_ONCE(ctx->prepared) && READ_ONCE(ctx->brightness) &&
	       READ_ONCE(ctx->power_state) == MSM_DPU_PANEL_ON;
}

static void samsung_oneplus_fp_restore_work(struct work_struct *work)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(work, struct samsung_oneplus_dsc, fp_restore_work);
	struct drm_connector *connector;
	struct drm_device *dev;
	bool restore;
	int ret;

	scoped_guard(mutex, &ctx->sysfs_lock) {
		connector = ctx->sysfs_connector;
		if (!connector || !ctx->fingerprint_registered)
			return;
		dev = connector->dev;
		drm_dev_get(dev);
		drm_connector_get(connector);
	}

	guard(mutex)(&ctx->fp_request_lock);
	scoped_guard(mutex, &ctx->io_lock) {
		restore = samsung_oneplus_fp_restore_ready(ctx);
		if (restore)
			WRITE_ONCE(ctx->fp_dim_restore_pending, false);
	}

	if (restore) {
		ret = msm_dpu_set_fingerprint_request(connector, MSM_DPU_FINGERPRINT_DIM, true);
		if (ret == -EAGAIN || ret == -EPIPE) {
			scoped_guard(mutex, &ctx->io_lock) {
				if (ctx->prepared && ctx->fp_dim_saved)
					WRITE_ONCE(ctx->fp_dim_restore_pending, true);
			}
		} else if (ret && ret != -ENODEV) {
			dev_err_ratelimited(&ctx->dsi->dev,
					    "failed to restore fingerprint dimming: %d\n", ret);
		}
	}

	drm_connector_put(connector);
	drm_dev_put(dev);
}

static ssize_t notify_dim_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, notify_dim_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->notify_dim_cmd));
}

static u64 samsung_oneplus_fp_contact(struct samsung_oneplus_dsc *ctx)
{
	lockdep_assert_held(&ctx->fp_request_lock);
	guard(mutex)(&ctx->panel.follower_lock);
	return gf9508_panel_contact_locked(&ctx->panel);
}

static ssize_t notify_dim_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, notify_dim_attr);
	struct drm_connector *connector = dev_get_drvdata(dev);
	enum msm_dpu_fingerprint_request request = MSM_DPU_FINGERPRINT_DIM;
	u64 contact;
	unsigned int command;
	int ret;

	ret = kstrtouint(buf, 10, &command);
	if (ret)
		return ret;

	guard(mutex)(&ctx->fp_request_lock);
	if (READ_ONCE(ctx->legacy_power) == SAMSUNG_ONEPLUS_POWER_OFF)
		command = 0;
	if (command == 2)
		request = MSM_DPU_FINGERPRINT_DIM_DOZE;
	else if (command == 5)
		request = MSM_DPU_FINGERPRINT_AUTH_DONE;
	else if (command > 1)
		return -EOPNOTSUPP;

	contact = samsung_oneplus_fp_contact(ctx);
	if (command == 1 && contact && contact == ctx->fp_completed_contact) {
		/* A late DIM belongs to the next wake, not the completed press. */
		guard(mutex)(&ctx->io_lock);
		ctx->fp_dim_saved = true;
		return count;
	}

	ret = msm_dpu_set_fingerprint_request(connector, request, command);
	if (ret)
		return ret;

	if (request == MSM_DPU_FINGERPRINT_AUTH_DONE)
		ctx->fp_completed_contact = contact;
	else if (!contact || command == 0)
		ctx->fp_completed_contact = 0;
	WRITE_ONCE(ctx->notify_dim_cmd, command);
	scoped_guard(mutex, &ctx->io_lock) {
		if (request == MSM_DPU_FINGERPRINT_DIM)
			ctx->fp_dim_saved = command;
		else if (request == MSM_DPU_FINGERPRINT_AUTH_DONE)
			ctx->fp_dim_saved = false;
		WRITE_ONCE(ctx->fp_dim_restore_pending, false);
	}
	return count;
}

static ssize_t notify_fppress_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, notify_fppress_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->notify_fppress_state));
}

static ssize_t notify_fppress_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, notify_fppress_attr);
	struct drm_connector *connector = dev_get_drvdata(dev);
	unsigned int enable;
	int ret;

	ret = kstrtouint(buf, 10, &enable);
	if (ret)
		return ret;
	if (enable > 1)
		return -EOPNOTSUPP;

	guard(mutex)(&ctx->fp_request_lock);
	if (enable && ctx->fp_completed_contact &&
	    samsung_oneplus_fp_contact(ctx) == ctx->fp_completed_contact)
		return count;

	ret = msm_dpu_set_fingerprint_request(connector, MSM_DPU_FINGERPRINT_PRESS, enable);
	if (ret)
		return ret;

	WRITE_ONCE(ctx->notify_fppress_state, enable);
	return count;
}

static ssize_t hbm_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct samsung_oneplus_dsc *ctx = container_of(attr, struct samsung_oneplus_dsc, hbm_attr);

	guard(mutex)(&ctx->io_lock);
	if (ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_UNKNOWN ||
	    ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_BRIGHTNESS_UNKNOWN)
		return -EIO;
	if (ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_ON)
		return sysfs_emit(buf, "5\n");
	if (ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_BRIGHTNESS)
		return sysfs_emit(buf, "%u\n", ctx->hbm_level ?: 1);

	return sysfs_emit(buf, "0\n");
}

static ssize_t hbm_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	static const u16 hbm_step_brightness[] = { 0, 1800, 2400, 3200, 4095 };
	struct samsung_oneplus_dsc *ctx = container_of(attr, struct samsung_oneplus_dsc, hbm_attr);
	unsigned int level;
	int ret;

	ret = kstrtouint(buf, 10, &level);
	if (ret)
		return ret;
	if (level > 5 || (ctx->s6e3fc2x01 && level && level < 5))
		return -EOPNOTSUPP;

	guard(mutex)(&ctx->io_lock);
	if (ctx->optical_hbm)
		return -EBUSY;
	if (!level) {
		ret = ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_OFF ? 0 :
			samsung_oneplus_dsc_hbm_off(ctx);
		if (ret)
			return ret;
		ctx->hbm_level = 0;
		WRITE_ONCE(ctx->force_screenfp, false);
		if (ctx->dc_mode &&
		    (ctx->dc_pcc_active ||
		     samsung_oneplus_dc_should_engage(ctx, ctx->brightness)))
			samsung_oneplus_queue_dc_update(ctx, false);
		return count;
	}

	if (!ctx->prepared || !ctx->brightness)
		return -EPIPE;

	if (level < 5) {
		u16 target = hbm_step_brightness[level];

		if (ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF &&
		    ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_BRIGHTNESS) {
			ret = samsung_oneplus_dsc_hbm_off(ctx);
			if (ret)
				return ret;
		}
		if (ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_OFF) {
			ctx->hbm_state = SAMSUNG_ONEPLUS_HBM_BRIGHTNESS_UNKNOWN;
			ret = samsung_oneplus_dsc_program_hbm(ctx, true, false);
			if (ret) {
				samsung_oneplus_dsc_hbm_off(ctx);
				return ret;
			}
		}
		ret = samsung_oneplus_dsc_write_brightness(ctx, target);
		if (ret) {
			samsung_oneplus_dsc_hbm_off(ctx);
			return ret;
		}
		ctx->hbm_state = SAMSUNG_ONEPLUS_HBM_BRIGHTNESS;
		ctx->hbm_level = level;
		ctx->hbm_brightness = target;
		if (ctx->dc_mode && ctx->dc_pcc_active)
			samsung_oneplus_queue_dc_update(ctx, false);
		return count;
	}

	if (ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_ON)
		return count;
	if (ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF) {
		ret = samsung_oneplus_dsc_hbm_off(ctx);
		if (ret)
			return ret;
	}

	ret = samsung_oneplus_dsc_program_hbm(ctx, true, false);
	if (ret) {
		samsung_oneplus_dsc_hbm_off(ctx);
		return ret;
	}

	ctx->hbm_state = SAMSUNG_ONEPLUS_HBM_ON;
	ctx->hbm_level = 5;
	if (ctx->dc_mode && ctx->dc_pcc_active)
		samsung_oneplus_queue_dc_update(ctx, false);
	return count;
}

static ssize_t hbm_brightness_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, hbm_brightness_attr);

	guard(mutex)(&ctx->io_lock);
	return sysfs_emit(buf, "%u\n", ctx->hbm_brightness);
}

/*
 * The stock Samsung panel has empty AOD entry and exit command sets.
 * Keep the OEM requests here and let the connector LP property control
 * the display controller's idle policy.
 */
static ssize_t aod_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct samsung_oneplus_dsc *ctx = container_of(attr, struct samsung_oneplus_dsc, aod_attr);

	return sysfs_emit(buf, "%d\n", READ_ONCE(ctx->aod_requested_mode));
}

static enum msm_dpu_panel_power_state
samsung_oneplus_aod_power_state(const struct samsung_oneplus_dsc *ctx, int mode)
{
	if (READ_ONCE(ctx->aod_disable))
		return MSM_DPU_PANEL_ON;
	if (mode == 1)
		return MSM_DPU_PANEL_DOZE_LP1;
	if (mode == 2)
		return MSM_DPU_PANEL_DOZE_LP2;
	return MSM_DPU_PANEL_ON;
}

static ssize_t aod_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx = container_of(attr, struct samsung_oneplus_dsc, aod_attr);
	int mode, ret;

	ret = kstrtoint(buf, 10, &mode);
	if (ret)
		return ret;

	WRITE_ONCE(ctx->aod_requested_mode, mode);
	if (READ_ONCE(ctx->prepared)) {
		samsung_oneplus_publish_power_state(ctx, samsung_oneplus_aod_power_state(ctx, mode));
		if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DC_DIMMING) &&
		    READ_ONCE(ctx->dc_mode))
			samsung_oneplus_queue_dc_update(ctx, false);
	}
	return count;
}

static ssize_t aod_disable_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, aod_disable_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->aod_disable));
}

static ssize_t aod_disable_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, aod_disable_attr);
	int val, ret;

	ret = kstrtoint(buf, 10, &val);
	if (ret)
		return ret;

	WRITE_ONCE(ctx->aod_disable, !!val);
	if (READ_ONCE(ctx->prepared)) {
		samsung_oneplus_publish_power_state(
			ctx, samsung_oneplus_aod_power_state(ctx, READ_ONCE(ctx->aod_requested_mode)));
		if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DC_DIMMING) &&
		    READ_ONCE(ctx->dc_mode))
			samsung_oneplus_queue_dc_update(ctx, false);
	}
	return count;
}

static ssize_t notify_aod_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct samsung_oneplus_dsc *ctx = container_of(attr, struct samsung_oneplus_dsc,
						      notify_aod_attr);

	return sysfs_emit(buf, "%d\n", READ_ONCE(ctx->aod_notification));
}

static ssize_t notify_aod_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx = container_of(attr, struct samsung_oneplus_dsc,
						      notify_aod_attr);
	int value, ret;

	ret = kstrtoint(buf, 10, &value);
	if (ret)
		return ret;

	WRITE_ONCE(ctx->aod_notification, value);
	return count;
}

static ssize_t dither_en_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dither_en_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->dither_enabled));
}

static ssize_t dither_en_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dither_en_attr);
	struct drm_connector *connector = dev_get_drvdata(dev);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	ret = msm_dpu_set_dither(connector, enable);
	if (ret && ret != -EOPNOTSUPP)
		return ret;

	WRITE_ONCE(ctx->dither_enabled, enable);
	return count;
}

static ssize_t acl_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, acl_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->acl_mode));
}

static ssize_t acl_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, acl_attr);
	unsigned int mode;
	u8 payload[2];
	int ret;

	ret = kstrtouint(buf, 10, &mode);
	if (ret)
		return ret;
	if (mode > 3)
		return -EINVAL;

	guard(mutex)(&ctx->io_lock);
	ctx->acl_mode = mode;
	if (ctx->prepared) {
		payload[0] = MIPI_DCS_WRITE_POWER_SAVE;
		payload[1] = mode;
		samsung_oneplus_mark_dsi_activity(ctx);
		ret = samsung_oneplus_dsc_write(ctx->dsi,
						MIPI_DSI_DCS_SHORT_WRITE_PARAM,
						0, payload, sizeof(payload));
		if (ret)
			return ret;
	}
	return count;
}

static ssize_t dim_alpha_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dim_alpha_attr);

	guard(mutex)(&ctx->io_lock);
	return sysfs_emit(buf, "%u\n", samsung_oneplus_effective_alpha(ctx));
}

static ssize_t dim_alpha_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dim_alpha_attr);
	unsigned int alpha;
	int ret;

	ret = kstrtouint(buf, 10, &alpha);
	if (ret)
		return ret;
	if (alpha > U8_MAX)
		return -EINVAL;

	WRITE_ONCE(ctx->dim_alpha_override, alpha);
	return count;
}

static int samsung_oneplus_set_fp_hbm(struct samsung_oneplus_dsc *ctx, bool enable)
{
	int ret;

	guard(mutex)(&ctx->io_lock);
	WRITE_ONCE(ctx->force_screenfp, enable);
	if (!ctx->prepared || ctx->optical_hbm)
		return 0;

	if (!enable) {
		if (ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_OFF)
			return 0;
		ret = samsung_oneplus_dsc_hbm_off(ctx);
		if (ret)
			return ret;
		ctx->hbm_level = 0;
		if (ctx->dc_mode &&
		    (ctx->dc_pcc_active ||
		     samsung_oneplus_dc_should_engage(ctx, ctx->brightness)))
			samsung_oneplus_queue_dc_update(ctx, false);
		return 0;
	}

	if (!ctx->brightness)
		return -EPIPE;
	if (ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_ON)
		return 0;
	if (ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF) {
		ret = samsung_oneplus_dsc_hbm_off(ctx);
		if (ret)
			return ret;
	}

	ret = samsung_oneplus_dsc_program_hbm(ctx, true, false);
	if (ret) {
		samsung_oneplus_dsc_hbm_off(ctx);
		return ret;
	}

	ctx->hbm_state = SAMSUNG_ONEPLUS_HBM_ON;
	ctx->hbm_level = 5;
	if (ctx->dc_mode && ctx->dc_pcc_active)
		samsung_oneplus_queue_dc_update(ctx, false);
	return 0;
}

static ssize_t force_screenfp_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, force_screenfp_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->force_screenfp));
}

static ssize_t force_screenfp_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, force_screenfp_attr);
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	ret = samsung_oneplus_set_fp_hbm(ctx, enable);
	return ret ?: count;
}

static ssize_t op_friginer_print_hbm_show(struct device *dev,
					  struct device_attribute *attr, char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, fp_hbm_attr);

	return sysfs_emit(buf,
			  "OP_FP mode = %u\n"
			  "0--finger-hbm mode(off)\n"
			  "1--finger-hbm mode(600)\n",
			  READ_ONCE(ctx->force_screenfp));
}

static ssize_t op_friginer_print_hbm_store(struct device *dev,
					   struct device_attribute *attr,
					   const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, fp_hbm_attr);
	int mode, ret;

	ret = kstrtoint(buf, 10, &mode);
	if (ret)
		return ret;

	ret = samsung_oneplus_set_fp_hbm(ctx, !!mode);
	return ret ?: count;
}

static const struct samsung_oneplus_dsc_cmd samsung_oneplus_night_on_cmds[] = {
	DSC_LONG(0, 0x81, 0x80),
	DSC_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_LONG(0, 0xb0, 0x02),
	DSC_DCS_LONG(0, 0x67, 0xbb, 0x0e, 0x04, 0x3e, 0xd8, 0x12,
		     0x09, 0x05, 0xea, 0x41, 0xe2, 0xd0, 0xe5, 0x09,
		     0xf6, 0xd0, 0xd0, 0x11, 0xf8, 0xfe, 0xdc),
	DSC_LONG(0, 0x67, 0x00, 0x00),
	DSC_LONG(0, 0xf0, 0xa5, 0xa5),
};

static int samsung_oneplus_dsc_set_night_mode(struct samsung_oneplus_dsc *ctx)
{
	static const u8 lock[] = { 0xf0, 0xa5, 0xa5 };
	int ret;

	lockdep_assert_held(&ctx->io_lock);

	ret = samsung_oneplus_dsc_send_cmd_set(ctx, samsung_oneplus_night_on_cmds,
					       ARRAY_SIZE(samsung_oneplus_night_on_cmds),
					       MIPI_DSI_MSG_USE_LPM);
	if (ret)
		samsung_oneplus_dsc_write(ctx->dsi, MIPI_DSI_GENERIC_LONG_WRITE,
					  MIPI_DSI_MSG_USE_LPM, lock, sizeof(lock));
	return ret;
}

static ssize_t night_mode_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, night_mode_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->night_mode));
}

static int samsung_oneplus_dsc_set_dci_p3(struct samsung_oneplus_dsc *ctx,
					  bool enable);

static ssize_t night_mode_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, night_mode_attr);
	int val, ret;
	bool enable;

	ret = kstrtoint(buf, 10, &val);
	if (ret)
		return ret;
	enable = !!val;

	guard(mutex)(&ctx->io_lock);
	if (ctx->prepared) {
		if (enable) {
			ret = samsung_oneplus_dsc_set_night_mode(ctx);
		} else if (READ_ONCE(ctx->night_mode)) {
			if (ctx->requested_seeds & BIT(ctx->selected_seed))
				ret = samsung_oneplus_dsc_set_seed(ctx,
								   ctx->selected_seed);
			else
				ret = samsung_oneplus_dsc_set_dci_p3(ctx, false);
		}
		if (ret)
			return ret;
	}
	WRITE_ONCE(ctx->night_mode, enable);
	return count;
}

static const struct samsung_oneplus_dsc_cmd samsung_oneplus_dci_p3_off_cmds[] = {
	DSC_LONG(0, 0xf0, 0x5a, 0x5a),
	DSC_LONG(0, 0x67, 0x00, 0x01),
	DSC_LONG(0, 0xf0, 0xa5, 0xa5),
};

static int samsung_oneplus_dsc_set_dci_p3(struct samsung_oneplus_dsc *ctx,
					  bool enable)
{
	static const u8 lock[] = { 0xf0, 0xa5, 0xa5 };
	int ret;

	lockdep_assert_held(&ctx->io_lock);

	if (enable)
		return samsung_oneplus_dsc_set_seed(ctx, SAMSUNG_ONEPLUS_SEED_P3);

	ret = samsung_oneplus_dsc_send_cmd_set(ctx, samsung_oneplus_dci_p3_off_cmds,
					       ARRAY_SIZE(samsung_oneplus_dci_p3_off_cmds),
					       MIPI_DSI_MSG_USE_LPM);
	if (ret)
		samsung_oneplus_dsc_write(ctx->dsi, MIPI_DSI_GENERIC_LONG_WRITE,
					  MIPI_DSI_MSG_USE_LPM, lock, sizeof(lock));
	return ret;
}

static ssize_t DCI_P3_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dci_p3_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->dci_p3_mode));
}

static ssize_t DCI_P3_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dci_p3_attr);
	int val, ret;
	bool enable;

	ret = kstrtoint(buf, 10, &val);
	if (ret)
		return ret;
	enable = !!val;

	guard(mutex)(&ctx->io_lock);
	if (ctx->prepared) {
		ret = samsung_oneplus_dsc_set_dci_p3(ctx, enable);
		if (ret)
			return ret;
	}
	WRITE_ONCE(ctx->dci_p3_mode, enable);
	if (enable) {
		WRITE_ONCE(ctx->srgb_mode, false);
		ctx->seed_command_custom = false;
	}
	return count;
}

static ssize_t SRGB_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, srgb_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->srgb_mode));
}

static ssize_t SRGB_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, srgb_attr);
	int val, ret;
	bool enable;

	ret = kstrtoint(buf, 10, &val);
	if (ret)
		return ret;
	enable = !!val;

	guard(mutex)(&ctx->io_lock);
	if (ctx->prepared) {
		if (enable)
			ret = samsung_oneplus_dsc_set_seed(ctx, SAMSUNG_ONEPLUS_SEED_SRGB);
		else if (READ_ONCE(ctx->srgb_mode))
			ret = samsung_oneplus_dsc_set_dci_p3(ctx, false);
		if (ret)
			return ret;
	}
	WRITE_ONCE(ctx->srgb_mode, enable);
	if (enable) {
		WRITE_ONCE(ctx->dci_p3_mode, false);
		ctx->seed_command_custom = false;
	}
	return count;
}

static int samsung_oneplus_parse_hex_bytes(const char *buf, size_t count,
					   u8 *out, size_t expected)
{
	size_t idx = 0;
	size_t pos = 0;

	while (pos < count && idx < expected) {
		int hi, lo;

		while (pos < count && (buf[pos] == ' ' || buf[pos] == '\t' ||
				       buf[pos] == '\r' || buf[pos] == '\n'))
			pos++;
		if (pos >= count)
			break;
		if (pos + 1 >= count)
			return -EINVAL;

		hi = hex_to_bin(buf[pos]);
		lo = hex_to_bin(buf[pos + 1]);
		if (hi < 0 || lo < 0)
			return -EINVAL;

		out[idx++] = (hi << 4) | lo;
		pos += 2;
		if (pos < count && buf[pos] != ' ' && buf[pos] != '\t' &&
		    buf[pos] != '\r' && buf[pos] != '\n')
			return -EINVAL;
	}

	while (pos < count && (buf[pos] == ' ' || buf[pos] == '\t' ||
			       buf[pos] == '\r' || buf[pos] == '\n'))
		pos++;

	return (idx == expected && pos == count) ? 0 : -EINVAL;
}

static int samsung_oneplus_emit_dsi_pkt(char *buf, int len, u8 type,
					const u8 *payload, size_t size)
{
	size_t i;

	len += sysfs_emit_at(buf, len, "%02X 01 00 00 00 %02X %02X ",
			     type, (unsigned int)(size >> 8),
			     (unsigned int)(size & 0xff));
	for (i = 0; i < size; i++)
		len += sysfs_emit_at(buf, len, "%02X ", payload[i]);
	len += sysfs_emit_at(buf, len, "\n");
	return len;
}

static ssize_t dsi_seed_command_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	static const u8 select[] = { 0x81, 0x80 };
	static const u8 unlock[] = { 0xf0, 0x5a, 0x5a };
	static const u8 offset[] = { 0xb0, 0x02 };
	static const u8 update[] = { 0x67, 0x00, 0x00 };
	static const u8 lock[] = { 0xf0, 0xa5, 0xa5 };
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dsi_seed_command_attr);
	int len = 0;

	guard(mutex)(&ctx->io_lock);
	len = samsung_oneplus_emit_dsi_pkt(buf, len, MIPI_DSI_GENERIC_LONG_WRITE,
					   select, sizeof(select));
	len = samsung_oneplus_emit_dsi_pkt(buf, len, MIPI_DSI_GENERIC_LONG_WRITE,
					   unlock, sizeof(unlock));
	len = samsung_oneplus_emit_dsi_pkt(buf, len, MIPI_DSI_GENERIC_LONG_WRITE,
					   offset, sizeof(offset));
	len = samsung_oneplus_emit_dsi_pkt(buf, len, MIPI_DSI_GENERIC_LONG_WRITE,
					   ctx->seed_command_matrix,
					   sizeof(ctx->seed_command_matrix));
	len = samsung_oneplus_emit_dsi_pkt(buf, len, MIPI_DSI_GENERIC_LONG_WRITE,
					   update, sizeof(update));
	len = samsung_oneplus_emit_dsi_pkt(buf, len, MIPI_DSI_GENERIC_LONG_WRITE,
					   lock, sizeof(lock));
	return len;
}

static ssize_t dsi_seed_command_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dsi_seed_command_attr);
	u8 matrix[SAMSUNG_ONEPLUS_SEED_MATRIX_SIZE];
	int ret;

	ret = samsung_oneplus_parse_hex_bytes(buf, count, matrix, sizeof(matrix));
	if (ret)
		return ret;

	/* S6E3HC2 requires register 0x67 as the first byte of the seed matrix. */
	matrix[0] = 0x67;

	guard(mutex)(&ctx->io_lock);
	memcpy(ctx->seed_command_matrix, matrix, sizeof(matrix));
	ctx->seed_command_custom = true;
	if (ctx->prepared) {
		ret = samsung_oneplus_dsc_send_seed_matrix(ctx,
							   ctx->seed_command_matrix,
							   MIPI_DSI_MSG_USE_LPM, 0);
		if (ret)
			return ret;
	}
	return count;
}

static ssize_t adaption_mode_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, adaption_mode_attr);

	return sysfs_emit(buf, "%d\n", READ_ONCE(ctx->adaption_mode));
}

static ssize_t adaption_mode_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, adaption_mode_attr);
	int val, ret;

	ret = kstrtoint(buf, 10, &val);
	if (ret)
		return ret;

	WRITE_ONCE(ctx->adaption_mode, val);
	return count;
}

static ssize_t dimming_speed_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dimming_speed_attr);

	return sysfs_emit(buf, "%d\n", READ_ONCE(ctx->dimming_speed));
}

static ssize_t dimming_speed_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dimming_speed_attr);
	int val, ret;

	ret = kstrtoint(buf, 10, &val);
	if (ret)
		return ret;

	WRITE_ONCE(ctx->dimming_speed, val);
	return count;
}

static ssize_t oneplus_mode_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, oneplus_mode_attr);

	return sysfs_emit(buf, "%d\n", READ_ONCE(ctx->oneplus_mode));
}

static ssize_t oneplus_mode_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, oneplus_mode_attr);
	int val, ret;

	ret = kstrtoint(buf, 10, &val);
	if (ret)
		return ret;

	WRITE_ONCE(ctx->oneplus_mode, val);
	return count;
}

static ssize_t dp_en_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dp_en_attr);

	return sysfs_emit(buf, "%d\n", READ_ONCE(ctx->dp_en));
}

static ssize_t dp_en_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, dp_en_attr);
	int val, ret;

	ret = kstrtoint(buf, 10, &val);
	if (ret)
		return ret;

	WRITE_ONCE(ctx->dp_en, val);
	return count;
}

static ssize_t osc_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, osc_attr);

	return sysfs_emit(buf, "%d\n", READ_ONCE(ctx->osc_mode));
}

static ssize_t osc_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, osc_attr);
	int val, ret;

	ret = kstrtoint(buf, 10, &val);
	if (ret)
		return ret;

	WRITE_ONCE(ctx->osc_mode, val);
	return count;
}

static ssize_t dynamic_dsi_clock_show(struct kobject *kobj,
				      struct kobj_attribute *attr, char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc,
			     dynamic_dsi_clock_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->dynamic_dsi_clock));
}

static ssize_t dynamic_dsi_clock_store(struct kobject *kobj,
				       struct kobj_attribute *attr,
				       const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc,
			     dynamic_dsi_clock_attr);
	unsigned int clk_rate;
	int ret;

	ret = kstrtouint(buf, 10, &clk_rate);
	if (ret)
		return ret;

	if (!clk_rate)
		clk_rate = ctx->s6e3fc2x01 ? S6E3FC2X01_DSI_CLK_HZ : S6E3HC2_DSI_CLK_HZ;
	WRITE_ONCE(ctx->dynamic_dsi_clock, clk_rate);
	return count;
}

static void samsung_oneplus_remove_dsi_clock_sysfs(void *data)
{
	struct samsung_oneplus_dsc *ctx = data;

	if (!ctx->dsi_display_kobj)
		return;

	sysfs_remove_file(ctx->dsi_display_kobj,
			  &ctx->dynamic_dsi_clock_attr.attr);
	kobject_put(ctx->dsi_display_kobj);
	ctx->dsi_display_kobj = NULL;
}

static void samsung_oneplus_init_dsi_clock_sysfs(struct samsung_oneplus_dsc *ctx)
{
	struct device_node *soc __free(device_node) = of_find_node_by_path("/soc");
	struct platform_device *soc_pdev __free(platform_device_put) = NULL;
	int ret;

	if (!soc)
		return;

	soc_pdev = of_find_device_by_node(soc);
	if (!soc_pdev)
		return;

	ctx->dsi_display_kobj =
		kobject_create_and_add("soc:qcom,dsi-display-primary",
				       &soc_pdev->dev.kobj);
	if (!ctx->dsi_display_kobj)
		return;

	ctx->dynamic_dsi_clock_attr = (struct kobj_attribute)
		__ATTR(dynamic_dsi_clock, 0644,
		       dynamic_dsi_clock_show, dynamic_dsi_clock_store);
	sysfs_attr_init(&ctx->dynamic_dsi_clock_attr.attr);

	ret = sysfs_create_file(ctx->dsi_display_kobj,
				&ctx->dynamic_dsi_clock_attr.attr);
	if (ret) {
		kobject_put(ctx->dsi_display_kobj);
		ctx->dsi_display_kobj = NULL;
		return;
	}

	ret = devm_add_action_or_reset(&ctx->dsi->dev,
				       samsung_oneplus_remove_dsi_clock_sysfs,
				       ctx);
	if (ret)
		dev_warn(&ctx->dsi->dev,
			 "failed to register dynamic_dsi_clock cleanup: %d\n", ret);
}

static ssize_t auth_status_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, auth_status_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->auth_status));
}

static ssize_t auth_status_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, auth_status_attr);
	unsigned int status;
	int ret;

	ret = kstrtouint(buf, 10, &status);
	if (ret)
		return ret;
	if (status > SAMSUNG_ONEPLUS_FP_AUTH_CANCEL)
		return -EINVAL;

	guard(mutex)(&ctx->fp_request_lock);
	guard(mutex)(&ctx->io_lock);
	WRITE_ONCE(ctx->auth_status, status);
	if (status == SAMSUNG_ONEPLUS_FP_AUTH_CANCEL) {
		ctx->fp_dim_saved = false;
		WRITE_ONCE(ctx->fp_dim_restore_pending, false);
	}
	return count;
}

static ssize_t power_status_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, power_status_attr);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ctx->legacy_power));
}

static ssize_t power_status_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, power_status_attr);
	unsigned int state;
	int ret;

	ret = kstrtouint(buf, 10, &state);
	if (ret)
		return ret;
	if (state > SAMSUNG_ONEPLUS_POWER_DOZE_SUSPEND)
		return -EINVAL;

	/* A HAL override only gates notify_dim. */
	WRITE_ONCE(ctx->legacy_power, state);
	return count;
}

/* LCDINFO_PRE sets a 16-byte return size in LP before the HS read. */
static ssize_t samsung_oneplus_dsc_read_info(struct mipi_dsi_device *dsi, u8 cmd,
					     void *data, size_t len)
{
	unsigned long mode_flags = dsi->mode_flags;
	ssize_t ret;

	ret = mipi_dsi_set_maximum_return_packet_size(dsi, 16);
	if (ret)
		return ret;

	usleep_range(5000, 6000);
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_read(dsi, cmd, data, len);
	dsi->mode_flags = mode_flags;

	return ret;
}

static void samsung_oneplus_read_serial_locked(struct samsung_oneplus_dsc *ctx)
{
	static const u8 unlock[] = { 0xf0, 0x5a, 0x5a };
	static const u8 lock[] = { 0xf0, 0xa5, 0xa5 };
	unsigned long saved_flags;
	u8 raw[16] = {};
	ssize_t ret;

	lockdep_assert_held(&ctx->io_lock);
	if (ctx->serial_valid || !ctx->prepared)
		return;

	samsung_oneplus_mark_dsi_activity(ctx);
	saved_flags = ctx->dsi->mode_flags;
	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	if (ctx->s6e3fc2x01) {
		ret = mipi_dsi_dcs_read(ctx->dsi, 0xa1, raw, sizeof(raw));
	} else {
		ret = samsung_oneplus_dsc_write(ctx->dsi, MIPI_DSI_DCS_LONG_WRITE,
						MIPI_DSI_MSG_USE_LPM, unlock, sizeof(unlock));
		if (!ret)
			ret = samsung_oneplus_dsc_read_info(ctx->dsi, 0xa1, raw, sizeof(raw));
		samsung_oneplus_dsc_write(ctx->dsi, MIPI_DSI_DCS_LONG_WRITE,
					  MIPI_DSI_MSG_USE_LPM, lock, sizeof(lock));
	}
	ctx->dsi->mode_flags = saved_flags;

	/* Byte 12 carries the production year and month on both panels. */
	if (ret == sizeof(raw) && raw[11]) {
		unsigned int year, mon, day, hour, min, sec;

		/* Extract 1-based bytes 11..16 (raw[10..15]). */
		ctx->serial_number = ((u64)raw[10] << 40) |
				     ((u64)raw[11] << 32) |
				     ((u64)raw[12] << 24) |
				     ((u64)raw[13] << 16) |
				     ((u64)raw[14] << 8) |
				     raw[15];

		year = 2011 + ((raw[11] >> 4) & 0x0f);
		if (year == 2011)
			year = 0;
		mon = raw[11] & 0x0f;
		if (mon < 1 || mon > 12)
			mon = 0;
		day = raw[12] & 0x3f;
		if (day < 1 || day > 31)
			day = 0;
		hour = raw[13] & 0x3f;
		if (hour > 23)
			hour = 0;
		min = raw[14] & 0x3f;
		if (min > 59)
			min = 0;
		sec = raw[15] & 0x3f;
		if (sec > 59)
			sec = 0;

		ctx->serial_number_at = (u64)year * 10000000000ULL +
					(u64)mon  * 100000000ULL +
					(u64)day  * 1000000ULL +
					(u64)hour * 10000ULL +
					(u64)min  * 100ULL +
					(u64)sec;
		ctx->serial_valid = true;
	}
}

static ssize_t panel_serial_number_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, serial_number_attr);

	guard(mutex)(&ctx->io_lock);
	samsung_oneplus_read_serial_locked(ctx);

	return sysfs_emit(buf, "Get panel serial number: %016llX\n",
			  ctx->serial_number);
}

static ssize_t panel_serial_number_AT_show(struct device *dev,
					   struct device_attribute *attr, char *buf)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, serial_number_at_attr);

	guard(mutex)(&ctx->io_lock);
	samsung_oneplus_read_serial_locked(ctx);

	return sysfs_emit(buf, "%llu\n", ctx->serial_number_at);
}

static ssize_t hbm_brightness_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(attr, struct samsung_oneplus_dsc, hbm_brightness_attr);
	unsigned int level;
	int ret;

	ret = kstrtouint(buf, 10, &level);
	if (ret)
		return ret;
	if (level > (ctx->s6e3fc2x01 ? SAMSUNG_ONEPLUS_MAX_BRIGHTNESS : 4095))
		return -ERANGE;

	guard(mutex)(&ctx->io_lock);
	/* The Android attribute reports the last request, even with HBM idle. */
	ctx->hbm_brightness = level;
	if (ctx->optical_hbm)
		return count;
	if (!ctx->prepared || ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_ON)
		return count;

	if (ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF &&
	    ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_BRIGHTNESS) {
		ret = samsung_oneplus_dsc_hbm_off(ctx);
		if (ret)
			goto report_error;
	}

	if (ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_OFF) {
		ctx->hbm_state = SAMSUNG_ONEPLUS_HBM_BRIGHTNESS_UNKNOWN;
		ret = samsung_oneplus_dsc_program_hbm(ctx, true, false);
		if (ret)
			goto restore_brightness;
	}

	ret = samsung_oneplus_dsc_write_brightness(ctx, level);
	if (ret)
		goto restore_brightness;

	ctx->hbm_state = SAMSUNG_ONEPLUS_HBM_BRIGHTNESS;
	if (ctx->dc_mode && ctx->dc_pcc_active)
		samsung_oneplus_queue_dc_update(ctx, false);
	return count;

restore_brightness:
	samsung_oneplus_dsc_hbm_off(ctx);
report_error:
	dev_err_ratelimited(dev, "failed to set HBM brightness %u: %d\n",
			    level, ret);
	return count;
}

static int samsung_oneplus_dsc_set_loading_effect(struct samsung_oneplus_dsc *ctx,
						  bool enable)
{
	static const u8 lock[] = { 0xf0, 0xa5, 0xa5 };
	const u8 reg1[] = { 0x95, enable ? 0x81 : 0xa1 };
	const u8 reg2[] = { 0x95, enable ? 0xff : 0x28, enable ? 0x6d : 0x28 };
	const struct samsung_oneplus_dsc_cmd commands[] = {
		DSC_LONG(0, 0xf0, 0x5a, 0x5a),
		DSC_LONG(0, 0xb0, 0x01),
		{ MIPI_DSI_GENERIC_LONG_WRITE, 0, sizeof(reg1), reg1 },
		DSC_LONG(0, 0xb0, 0x14),
		{ MIPI_DSI_GENERIC_LONG_WRITE, 0, sizeof(reg2), reg2 },
		{ MIPI_DSI_GENERIC_LONG_WRITE, 0, sizeof(lock), lock },
	};
	int ret;

	lockdep_assert_held(&ctx->io_lock);

	/* Keep the vendor's long packet type for two-byte payloads. */
	ret = samsung_oneplus_dsc_send_cmd_set(ctx, commands, ARRAY_SIZE(commands),
					       MIPI_DSI_MSG_USE_LPM);
	if (ret)
		samsung_oneplus_dsc_write(ctx->dsi, MIPI_DSI_GENERIC_LONG_WRITE,
					  MIPI_DSI_MSG_USE_LPM, lock, sizeof(lock));
	return ret;
}

static ssize_t native_display_loading_effect_mode_show(struct device *dev,
						       struct device_attribute *attr,
						       char *buf)
{
	struct samsung_oneplus_dsc *ctx;

	ctx = container_of(attr, struct samsung_oneplus_dsc, loading_effect_attr);
	guard(mutex)(&ctx->io_lock);
	if (ctx->prepared && !ctx->loading_effect_applied)
		return -EIO;
	return sysfs_emit(buf, "%d\n", ctx->loading_effect);
}

static ssize_t native_display_loading_effect_mode_store(struct device *dev,
							struct device_attribute *attr,
							const char *buf, size_t count)
{
	struct samsung_oneplus_dsc *ctx;
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	ctx = container_of(attr, struct samsung_oneplus_dsc, loading_effect_attr);
	guard(mutex)(&ctx->io_lock);
	if (ctx->prepared) {
		ret = samsung_oneplus_dsc_set_loading_effect(ctx, enable);
		ctx->loading_effect_applied = !ret;
		if (ret)
			return ret;
	}

	ctx->loading_effect = enable;
	ctx->loading_effect_requested = true;
	return count;
}

static const struct drm_display_mode s6e3fc2x01_mode = {
	/* Four 1037 Mbps lanes carrying RGB888 in command mode. */
	.clock = S6E3FC2X01_DSI_CLK_HZ / 1000 * 4 / 24,
	.hdisplay = 1080,
	.hsync_start = 1080 + 72,
	.hsync_end = 1080 + 72 + 16,
	.htotal = 1080 + 72 + 16 + 36,
	.vdisplay = 2340,
	.vsync_start = 2340 + 32,
	.vsync_end = 2340 + 32 + 4,
	.vtotal = 2340 + 32 + 4 + 18,
	.width_mm = 68,
	.height_mm = 145,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static const struct drm_display_mode samsung_oneplus_dsc_60hz_mode = {
	.clock = (1440 + 16 + 8 + 8) * (3120 + 400 + 28 + 1156) * 60 / 1000,
	.hdisplay = 1440,
	.hsync_start = 1440 + 16,
	.hsync_end = 1440 + 16 + 8,
	.htotal = 1440 + 16 + 8 + 8,
	.vdisplay = 3120,
	.vsync_start = 3120 + 400,
	.vsync_end = 3120 + 400 + 28,
	.vtotal = 3120 + 400 + 28 + 1156,
	.width_mm = 71,
	.height_mm = 154,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

/* The shorter vertical blanking keeps the 90 Hz pixel clock at 60 Hz's rate. */
static const struct drm_display_mode samsung_oneplus_dsc_90hz_mode = {
	.clock = (1440 + 16 + 8 + 8) * (3120 + 4 + 4 + 8) * 90 / 1000,
	.hdisplay = 1440,
	.hsync_start = 1440 + 16,
	.hsync_end = 1440 + 16 + 8,
	.htotal = 1440 + 16 + 8 + 8,
	.vdisplay = 3120,
	.vsync_start = 3120 + 4,
	.vsync_end = 3120 + 4 + 4,
	.vtotal = 3120 + 4 + 4 + 8,
	.width_mm = 71,
	.height_mm = 154,
	.type = DRM_MODE_TYPE_DRIVER,
};

/* The panel DCS decoder configuration precedes the standard DSC PPS. */
static const u8 samsung_oneplus_dsc_decoder_config[] = {
	0x0a, 0x10, 0x00, 0x00, 0x89, 0x30, 0x80, 0x0c,
	0x30, 0x05, 0xa0, 0x00, 0x41, 0x02, 0xd0, 0x02,
	0xd0, 0x02, 0x00, 0x02, 0xc2, 0x00, 0x20, 0x06,
	0x58, 0x00, 0x0a, 0x00, 0x0f, 0x01, 0xe0, 0x01,
	0x2d, 0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20,
	0x00, 0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a,
	0x38, 0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79,
	0x7b, 0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09,
	0x40, 0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19,
	0xf8, 0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a,
	0xb6, 0x2a, 0xf4, 0x2a, 0xf4, 0x4b, 0x34, 0x63,
	0x74, 0x00,
};

static int samsung_oneplus_dsc_send_pps(struct samsung_oneplus_dsc *ctx)
{
	struct drm_dsc_picture_parameter_set pps;

	samsung_oneplus_mark_dsi_activity(ctx);
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	return samsung_oneplus_dsc_write(ctx->dsi, MIPI_DSI_PICTURE_PARAMETER_SET,
					 MIPI_DSI_MSG_USE_LPM, (const u8 *)&pps, sizeof(pps));
}

static int samsung_oneplus_gamma_apply(struct samsung_oneplus_dsc *ctx, u8 control_display);

static bool samsung_oneplus_dsc_mode_supported(const struct drm_display_mode *mode)
{
	return drm_mode_match(mode, &samsung_oneplus_dsc_60hz_mode,
			      DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK) ||
	       drm_mode_match(mode, &samsung_oneplus_dsc_90hz_mode,
			      DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK);
}

static bool samsung_oneplus_can_seamless_switch(void *data,
						const struct drm_display_mode *old_mode,
						const struct drm_display_mode *new_mode)
{
	struct samsung_oneplus_dsc *ctx = data;

	return !ctx->s6e3fc2x01 && READ_ONCE(ctx->prepared) && old_mode && new_mode &&
	       samsung_oneplus_dsc_mode_supported(old_mode) &&
	       samsung_oneplus_dsc_mode_supported(new_mode);
}

static int samsung_oneplus_seamless_switch(void *data,
					   const struct drm_display_mode *mode)
{
	static const u8 lock[] = { 0xf0, 0xa5, 0xa5 };
	struct samsung_oneplus_dsc *ctx = data;
	unsigned int vrefresh;
	u8 new_ctrl;
	int ret;

	if (ctx->s6e3fc2x01)
		return -EOPNOTSUPP;

	if (drm_mode_match(mode, &samsung_oneplus_dsc_90hz_mode,
			   DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK))
		new_ctrl = 0x30;
	else if (drm_mode_match(mode, &samsung_oneplus_dsc_60hz_mode,
				DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK))
		new_ctrl = 0x20;
	else
		return -EINVAL;

	vrefresh = new_ctrl == 0x30 ? 90 : 60;

	guard(mutex)(&ctx->io_lock);
	if (!ctx->prepared)
		return -EPIPE;
	if (ctx->control_display == new_ctrl)
		return 0;

	/* OxygenOS 12 loads the PPS before the high-speed timing commands. */
	ret = samsung_oneplus_dsc_send_pps(ctx);
	if (ret < 0)
		return ret;

	{
		const u8 control_display[2] = {
			MIPI_DCS_WRITE_CONTROL_DISPLAY,
			new_ctrl,
		};
		const struct samsung_oneplus_dsc_cmd switch_cmds[] = {
			DSC_LONG(0, 0xf0, 0x5a, 0x5a),
			DSC_CMD(MIPI_DSI_COMPRESSION_MODE, 0, 0x01),
			DSC_SHORT(0, 0xc3, 0x00),
			DSC_LONG(0, MIPI_DCS_SET_COLUMN_ADDRESS,
				  0x00, 0x00, 0x05, 0x9f),
			DSC_LONG(0, MIPI_DCS_SET_PAGE_ADDRESS,
				  0x00, 0x00, 0x0c, 0x2f),
			{ MIPI_DSI_DCS_LONG_WRITE, 0,
			  sizeof(samsung_oneplus_dsc_decoder_config),
			  samsung_oneplus_dsc_decoder_config },
			{ MIPI_DSI_DCS_SHORT_WRITE_PARAM, 0,
			  sizeof(control_display), control_display },
			{ MIPI_DSI_GENERIC_LONG_WRITE, 0, sizeof(lock), lock },
		};

		ret = samsung_oneplus_dsc_send_cmd_set_mode(ctx, switch_cmds,
							    ARRAY_SIZE(switch_cmds),
							    0, false);
		if (ret) {
			samsung_oneplus_dsc_write(ctx->dsi, MIPI_DSI_GENERIC_LONG_WRITE,
						  0, lock, sizeof(lock));
			return ret;
		}
	}

	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_GAMMA) &&
	    ctx->gamma_state == SAMSUNG_ONEPLUS_GAMMA_READY) {
		ret = samsung_oneplus_gamma_apply(ctx, new_ctrl);
		if (ret) {
			dev_warn(&ctx->dsi->dev,
				 "failed to apply refresh gamma: %d\n", ret);
			return ret;
		}
	}

	WRITE_ONCE(ctx->control_display, new_ctrl);
	samsung_oneplus_publish_vrefresh(ctx, vrefresh);
	return 0;
}

static void samsung_oneplus_lp_mode_changed(void *data,
					    enum msm_dpu_panel_power_state state)
{
	struct samsung_oneplus_dsc *ctx = data;

	samsung_oneplus_publish_power_state(ctx, state);
	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_FOD) &&
	    samsung_oneplus_fp_restore_ready(ctx))
		schedule_work(&ctx->fp_restore_work);
}

static const struct msm_dpu_panel_ops samsung_oneplus_panel_ops = {
	.can_seamless_switch = samsung_oneplus_can_seamless_switch,
	.seamless_switch = samsung_oneplus_seamless_switch,
	.lp_mode_changed = samsung_oneplus_lp_mode_changed,
};

static void samsung_oneplus_esd_report(struct samsung_oneplus_dsc *ctx,
				       struct drm_connector *connector)
{
	lockdep_assert_held(&ctx->io_lock);

	if (ctx->esd_state != SAMSUNG_ONEPLUS_ESD_REPORTED && connector &&
	    msm_dpu_report_panel_dead(connector))
		ctx->esd_state = SAMSUNG_ONEPLUS_ESD_REPORTED;
}

static bool samsung_oneplus_esd_skip_idle(struct samsung_oneplus_dsc *ctx)
{
	struct device *host_dev;

	lockdep_assert_held(&ctx->io_lock);

	host_dev = ctx->dsi->host ? ctx->dsi->host->dev : NULL;
	if (!host_dev || pm_runtime_active(host_dev) ||
	    atomic_read(&ctx->dsi_activity_pending)) {
		ctx->idle_esd_verified = false;
		return false;
	}

	return ctx->idle_esd_verified &&
	       ctx->esd_state == SAMSUNG_ONEPLUS_ESD_CHECK;
}

static bool samsung_oneplus_esd_check(struct samsung_oneplus_dsc *ctx,
				      struct drm_connector *connector)
{
	struct device *host_dev;
	bool host_active;
	u8 mode = 0;
	ssize_t ret;

	guard(mutex)(&ctx->io_lock);
	if (!samsung_oneplus_esd_active(ctx) || ctx->optical_hbm ||
	    ctx->force_screenfp || ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_ON ||
	    ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_BRIGHTNESS) {
		if (ctx->esd_state == SAMSUNG_ONEPLUS_ESD_CONFIRM)
			ctx->esd_state = SAMSUNG_ONEPLUS_ESD_CHECK;
		return false;
	}

	if (samsung_oneplus_esd_skip_idle(ctx))
		return false;

	host_dev = ctx->dsi->host ? ctx->dsi->host->dev : NULL;
	host_active = !host_dev || pm_runtime_active(host_dev);
	atomic_set(&ctx->dsi_activity_pending, 0);

	ret = mipi_dsi_dcs_read(ctx->dsi, MIPI_DCS_GET_POWER_MODE, &mode, sizeof(mode));
	if (ret == 1 && mode == SAMSUNG_ONEPLUS_ESD_POWER_MODE) {
		ctx->esd_state = SAMSUNG_ONEPLUS_ESD_CHECK;
		ctx->idle_esd_verified = !host_active &&
					 !atomic_read(&ctx->dsi_activity_pending);
		return false;
	}
	ctx->idle_esd_verified = false;

	switch (ctx->esd_state) {
	case SAMSUNG_ONEPLUS_ESD_CHECK:
		ctx->esd_state = SAMSUNG_ONEPLUS_ESD_CONFIRM;
		return false;
	case SAMSUNG_ONEPLUS_ESD_CONFIRM:
		dev_warn_ratelimited(&ctx->dsi->dev,
				     "ESD check failed: power mode 0x%02x (%zd)\n",
				     mode, ret);
		return true;
	case SAMSUNG_ONEPLUS_ESD_ATTEMPTED:
		samsung_oneplus_esd_report(ctx, connector);
		return false;
	case SAMSUNG_ONEPLUS_ESD_REPORTED:
		return false;
	}

	return false;
}

static int samsung_oneplus_esd_poll(struct samsung_oneplus_dsc *ctx,
				    struct drm_connector *connector,
				    struct drm_modeset_acquire_ctx *acquire)
{
	struct drm_device *dev = connector->dev;
	struct drm_crtc_state *crtc_state;
	struct drm_atomic_commit *state;
	struct drm_crtc *crtc;
	int ret;

	ret = drm_modeset_lock(&dev->mode_config.connection_mutex, acquire);
	if (ret)
		return ret;

	if (!READ_ONCE(dev->registered) || !connector->state ||
	    connector->state->legacy_lp_mode != DRM_CONNECTOR_LEGACY_LP_ON)
		return 0;

	crtc = connector->state->crtc;
	if (!crtc)
		return 0;

	ret = drm_modeset_lock(&crtc->mutex, acquire);
	if (ret)
		return ret;

	crtc_state = crtc->state;
	if (!crtc_state->active || crtc_state->self_refresh_active ||
	    crtc_state->connector_mask != drm_connector_mask(connector) ||
	    (crtc_state->commit && !completion_done(&crtc_state->commit->hw_done)) ||
	    !samsung_oneplus_esd_check(ctx, connector))
		return 0;

	state = drm_atomic_commit_alloc(dev);
	if (!state)
		return -ENOMEM;

	state->acquire_ctx = acquire;
	crtc_state = drm_atomic_get_crtc_state(state, crtc);
	if (IS_ERR(crtc_state)) {
		ret = PTR_ERR(crtc_state);
		goto put_commit;
	}

	/* Retrain this connector even when the current mode can switch seamlessly. */
	crtc_state->connectors_changed = true;
	ret = drm_atomic_commit(state);
	if (!ret) {
		guard(mutex)(&ctx->io_lock);
		if (ctx->prepared) {
			u8 mode = 0;
			ssize_t dcs_ret;

			dcs_ret = mipi_dsi_dcs_read(ctx->dsi,
						    MIPI_DCS_GET_POWER_MODE,
						    &mode, sizeof(mode));
			ctx->esd_state = SAMSUNG_ONEPLUS_ESD_ATTEMPTED;
			if (dcs_ret != 1 ||
			    mode != SAMSUNG_ONEPLUS_ESD_POWER_MODE) {
				dev_warn_ratelimited(&ctx->dsi->dev,
						     "ESD recovery failed: power mode 0x%02x (%zd)\n",
						     mode, dcs_ret);
				samsung_oneplus_esd_report(ctx, connector);
			}
		} else {
			samsung_oneplus_esd_report(ctx, connector);
		}
	}

put_commit:
	drm_atomic_commit_put(state);
	return ret;
}

static void samsung_oneplus_esd_work(struct work_struct *work)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(to_delayed_work(work), struct samsung_oneplus_dsc, esd_work);
	struct drm_modeset_acquire_ctx acquire;
	struct drm_connector *connector = NULL;
	struct drm_device *dev;
	bool skip_idle;
	int ret, idx;

	if (!samsung_oneplus_esd_active(ctx))
		return;

	scoped_guard(mutex, &ctx->io_lock)
		skip_idle = samsung_oneplus_esd_skip_idle(ctx);
	if (skip_idle)
		goto requeue;

	scoped_guard(mutex, &ctx->sysfs_lock) {
		if (ctx->panel_ops_registered && ctx->sysfs_connector) {
			connector = ctx->sysfs_connector;
			drm_dev_get(connector->dev);
			drm_connector_get(connector);
		}
	}
	if (!connector)
		goto requeue;

	dev = connector->dev;
	if (drm_dev_enter(dev, &idx)) {
		drm_modeset_acquire_init(&acquire, 0);
		do {
			ret = samsung_oneplus_esd_poll(ctx, connector, &acquire);
			if (ret != -EDEADLK)
				break;
			ret = drm_modeset_backoff(&acquire);
		} while (!ret);
		drm_modeset_drop_locks(&acquire);
		drm_modeset_acquire_fini(&acquire);
		drm_dev_exit(idx);
		if (ret)
			dev_err_ratelimited(&ctx->dsi->dev, "ESD recovery failed: %d\n", ret);
	}

	drm_connector_put(connector);
	drm_dev_put(dev);
requeue:
	samsung_oneplus_queue_esd(ctx);
}

static void samsung_oneplus_dsc_remove_connector_attrs(struct samsung_oneplus_dsc *ctx)
{
	struct drm_connector *connector = ctx->sysfs_connector;
	struct drm_device *drm;

	lockdep_assert_held(&ctx->sysfs_lock);
	if (!connector)
		return;

	drm = connector->dev;
	scoped_guard(mutex, &connector->mutex) {
		if (connector->kdev)
			sysfs_remove_group(&connector->kdev->kobj, &ctx->connector_group);
	}
	if (ctx->panel_ops_registered)
		msm_dpu_unregister_panel_ops(connector);
	if (ctx->fingerprint_registered)
		msm_dpu_unregister_fingerprint_panel(connector);
	if (ctx->dc_registered)
		msm_dpu_unregister_dc_dimming_panel(connector);
	ctx->panel_ops_registered = false;
	ctx->fingerprint_registered = false;
	ctx->dc_registered = false;
	memset(&ctx->connector_attrs[ctx->fixed_attrs], 0,
	       (ARRAY_SIZE(ctx->connector_attrs) - ctx->fixed_attrs) *
	       sizeof(*ctx->connector_attrs));
	ctx->sysfs_connector = NULL;
	drm_connector_put(connector);
	drm_dev_put(drm);
}

static void samsung_oneplus_dsc_stop_connector_attrs(void *data)
{
	struct samsung_oneplus_dsc *ctx = data;

	WRITE_ONCE(ctx->esd_ready, false);
	disable_delayed_work_sync(&ctx->esd_work);

	guard(mutex)(&ctx->sysfs_lock);
	ctx->shutting_down = true;
	samsung_oneplus_dsc_remove_connector_attrs(ctx);
}

static void samsung_oneplus_dsc_connector_attrs(struct samsung_oneplus_dsc *ctx,
						struct drm_connector *connector)
{
	unsigned int attrs = ctx->fixed_attrs;
	int ret;

	guard(mutex)(&ctx->sysfs_lock);
	if (ctx->shutting_down || ctx->sysfs_connector == connector)
		return;

	samsung_oneplus_dsc_remove_connector_attrs(ctx);
	guard(mutex)(&connector->mutex);
	if (!connector->kdev)
		return;

	if (!msm_dpu_register_panel_ops(connector, &samsung_oneplus_panel_ops, ctx))
		ctx->panel_ops_registered = true;
	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_FOD) &&
	    !msm_dpu_register_fingerprint_panel(connector, &samsung_oneplus_fingerprint_ops, ctx)) {
		ctx->fingerprint_registered = true;
		ctx->connector_attrs[attrs++] = &ctx->notify_dim_attr.attr;
		ctx->connector_attrs[attrs++] = &ctx->notify_fppress_attr.attr;
	}
	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DC_DIMMING) &&
	    !msm_dpu_register_dc_dimming_panel(connector, &samsung_oneplus_dc_ops, ctx)) {
		ctx->dc_registered = true;
		ctx->connector_attrs[attrs++] = &ctx->dimlayer_bl_en_attr.attr;
		ctx->connector_attrs[attrs++] = &ctx->dc_floor_dbv_attr.attr;
	}

	ret = sysfs_create_group(&connector->kdev->kobj, &ctx->connector_group);
	if (ret) {
		dev_warn(&ctx->dsi->dev, "failed to add connector attributes: %d\n", ret);
		if (ctx->panel_ops_registered)
			msm_dpu_unregister_panel_ops(connector);
		if (ctx->fingerprint_registered)
			msm_dpu_unregister_fingerprint_panel(connector);
		if (ctx->dc_registered)
			msm_dpu_unregister_dc_dimming_panel(connector);
		ctx->panel_ops_registered = false;
		ctx->fingerprint_registered = false;
		ctx->dc_registered = false;
		memset(&ctx->connector_attrs[ctx->fixed_attrs], 0,
		       (ARRAY_SIZE(ctx->connector_attrs) - ctx->fixed_attrs) *
		       sizeof(*ctx->connector_attrs));
		return;
	}

	drm_dev_get(connector->dev);
	drm_connector_get(connector);
	ctx->sysfs_connector = connector;
}

static int samsung_oneplus_dsc_read_stage(struct samsung_oneplus_dsc *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	ssize_t ret;
	u8 stage;

	lockdep_assert_held(&ctx->io_lock);

	/* Retry before programming C5 while the panel is leaving sleep. */
	for (int i = 0; i < 2; i++) {
		struct mipi_dsi_multi_context read_ctx = { .dsi = dsi };
		struct mipi_dsi_multi_context lock_ctx = { .dsi = dsi };

		mipi_dsi_dcs_write_seq_multi(&read_ctx, 0xf0, 0x5a, 0x5a);
		ret = read_ctx.accum_err ?: samsung_oneplus_dsc_read_info(dsi, 0xdb, &stage, 1);
		mipi_dsi_dcs_write_seq_multi(&lock_ctx, 0xf0, 0xa5, 0xa5);
		if (lock_ctx.accum_err)
			return lock_ctx.accum_err;
		if (ret == 1)
			break;
	}

	if (ret != 1) {
		dev_warn(&dsi->dev, "Panel stage read returned %zd, using standard OSC\n", ret);
		return 0;
	}

	switch (stage) {
	case 0x99: /* EVT2 */
	case 0x10: /* PVT */
	case 0x11: /* PVT with crosstalk improvement */
		ctx->oscillator = SAMSUNG_ONEPLUS_OSC_113MHZ;
		break;
	default:
		ctx->oscillator = SAMSUNG_ONEPLUS_OSC_STANDARD;
		break;
	}

	return 0;
}

static int samsung_oneplus_read_hs(struct mipi_dsi_device *dsi, u8 cmd, void *data, size_t len)
{
	unsigned long mode_flags = dsi->mode_flags;
	ssize_t ret;

	/* The stock controller submits these reads directly in high speed. */
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_read(dsi, cmd, data, len);
	dsi->mode_flags = mode_flags;
	if (ret < 0)
		return ret;
	return (size_t)ret == len ? 0 : -EIO;
}

static bool samsung_oneplus_gamma_supported(u8 production)
{
	switch (production & 0x0f) {
	case 0x0c:
	case 0x0d:
	case 0x0e:
		return true;
	default:
		return false;
	}
}

static int samsung_oneplus_gamma_read_production(struct mipi_dsi_device *dsi, u8 *production)
{
	struct mipi_dsi_multi_context io = { .dsi = dsi };
	struct mipi_dsi_multi_context lock = { .dsi = dsi };
	int ret;

	mipi_dsi_dcs_write_seq_multi(&io, 0xf0, 0x5a, 0x5a);
	ret = io.accum_err ?: samsung_oneplus_dsc_read_info(dsi, 0xdc, production, 1);
	mipi_dsi_dcs_write_seq_multi(&lock, 0xf0, 0xa5, 0xa5);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;

	return lock.accum_err;
}

static int samsung_oneplus_gamma_read_flash(struct mipi_dsi_device *dsi, u16 offset, u8 *value)
{
	struct mipi_dsi_multi_context io = { .dsi = dsi };
	struct mipi_dsi_multi_context lock = { .dsi = dsi };
	const u8 address[] = { 0xc1, 0x0a, offset >> 8, offset & 0xff };
	unsigned long mode_flags = dsi->mode_flags;
	u8 data[13];
	int ret;

	mipi_dsi_generic_write_seq_multi(&io, 0xf0, 0x5a, 0x5a);
	mipi_dsi_generic_write_seq_multi(&io, 0xf1, 0xf1, 0xa2);
	mipi_dsi_generic_write_seq_multi(&io, 0xc1, 0x00, 0x00, 0x00, 0x06,
					 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x05);
	mipi_dsi_dcs_write_seq_multi(&io, 0xc0, 0x03);
	mipi_dsi_generic_write_seq_multi(&io, 0xc1, 0x00, 0x00, 0x00, 0x01,
					 0x40, 0x02, 0x00, 0x00, 0x00, 0x00, 0x10);
	mipi_dsi_dcs_write_seq_multi(&io, 0xc0, 0x03);
	mipi_dsi_generic_write_seq_multi(&io, 0xc1, 0x00, 0x00, 0x00, 0x6b,
					 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00,
					 0x05, 0x01);
	mipi_dsi_dcs_write_seq_multi(&io, 0xb0, 0x07);
	/* The stock direct DCS address write uses high speed. */
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_write_buffer_multi(&io, address, sizeof(address));
	dsi->mode_flags = mode_flags;
	mipi_dsi_dcs_write_seq_multi(&io, 0xc0, 0x03);
	mipi_dsi_dcs_write_seq_multi(&io, 0xb0, 0x08);
	ret = io.accum_err ?: samsung_oneplus_read_hs(dsi, 0xfb, data, sizeof(data));
	mipi_dsi_generic_write_seq_multi(&lock, 0xf0, 0xa5, 0xa5);
	if (ret || lock.accum_err)
		return ret ?: lock.accum_err;

	*value = data[12];

	return 0;
}

static int samsung_oneplus_gamma_read_otp(struct mipi_dsi_device *dsi, bool hz90, u8 *gamma)
{
	struct mipi_dsi_multi_context io = { .dsi = dsi };
	struct mipi_dsi_multi_context lock = { .dsi = dsi };
	u8 b3[SAMSUNG_ONEPLUS_GAMMA_B3 + 2];
	int ret;

	mipi_dsi_generic_write_seq_multi(&io, 0xf0, 0x5a, 0x5a);
	ret = io.accum_err ?: mipi_dsi_set_maximum_return_packet_size(dsi,
								    SAMSUNG_ONEPLUS_GAMMA_C8);
	if (ret)
		goto relock;
	if (!hz90)
		usleep_range(5000, 6000);
	ret = samsung_oneplus_read_hs(dsi, 0xc8, gamma, SAMSUNG_ONEPLUS_GAMMA_C8);
	if (ret)
		goto relock;
	ret = mipi_dsi_set_maximum_return_packet_size(dsi, SAMSUNG_ONEPLUS_GAMMA_C9);
	if (ret)
		goto relock;
	ret = samsung_oneplus_read_hs(dsi, 0xc9, gamma + SAMSUNG_ONEPLUS_GAMMA_C8,
				      SAMSUNG_ONEPLUS_GAMMA_C9);
	if (ret)
		goto relock;
	ret = mipi_dsi_set_maximum_return_packet_size(dsi, sizeof(b3));
	if (ret)
		goto relock;
	ret = samsung_oneplus_read_hs(dsi, 0xb3, b3, sizeof(b3));
	if (ret)
		goto relock;
	memcpy(gamma + SAMSUNG_ONEPLUS_GAMMA_C8 + SAMSUNG_ONEPLUS_GAMMA_C9,
	       b3 + 2, SAMSUNG_ONEPLUS_GAMMA_B3);
	if (!memchr_inv(gamma, 0, SAMSUNG_ONEPLUS_GAMMA_OTP_SIZE) ||
	    !memchr_inv(gamma, 0xff, SAMSUNG_ONEPLUS_GAMMA_OTP_SIZE))
		ret = -EBADMSG;

relock:
	mipi_dsi_generic_write_seq_multi(&lock, 0xf0, 0xa5, 0xa5);

	return ret ?: lock.accum_err;
}

static bool samsung_oneplus_gamma_flash_valid(const u8 *flash)
{
	u32 sum = 0;

	for (unsigned int i = 0; i < 449; i++)
		sum += flash[i];

	return memchr_inv(flash, 0, SAMSUNG_ONEPLUS_GAMMA_OTP_SIZE) &&
	       sum == get_unaligned_be16(flash + 450);
}

static void samsung_oneplus_gamma_stop(void *data)
{
	struct samsung_oneplus_dsc *ctx = data;

	scoped_guard(mutex, &ctx->io_lock)
		ctx->gamma_state = SAMSUNG_ONEPLUS_GAMMA_UNAVAILABLE;
	cancel_delayed_work_sync(&ctx->gamma_work);
}

static void samsung_oneplus_dsc_restore_color(struct samsung_oneplus_dsc *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	int ret;

	lockdep_assert_held(&ctx->io_lock);

	if (ctx->dci_p3_mode) {
		ret = samsung_oneplus_dsc_set_dci_p3(ctx, true);
		if (ret)
			dev_warn(dev, "Failed to restore DCI-P3 mode: %d\n", ret);
	}

	if (ctx->srgb_mode) {
		ret = samsung_oneplus_dsc_set_seed(ctx, SAMSUNG_ONEPLUS_SEED_SRGB);
		if (ret)
			dev_warn(dev, "Failed to restore sRGB mode: %d\n", ret);
	}

	if (ctx->requested_seeds & BIT(ctx->selected_seed)) {
		ret = samsung_oneplus_dsc_set_seed(ctx, ctx->selected_seed);
		ctx->seed_applied = !ret;
		if (ret)
			dev_warn(dev, "Failed to restore color profile: %d\n", ret);
	}

	if (ctx->seed_command_custom) {
		ret = samsung_oneplus_dsc_send_seed_matrix(ctx,
							   ctx->seed_command_matrix,
							   MIPI_DSI_MSG_USE_LPM, 0);
		if (ret)
			dev_warn(dev, "Failed to restore custom seed matrix: %d\n", ret);
	}

	if (ctx->night_mode) {
		ret = samsung_oneplus_dsc_set_night_mode(ctx);
		if (ret)
			dev_warn(dev, "Failed to restore night mode: %d\n", ret);
	}

	if (ctx->loading_effect_requested) {
		ret = samsung_oneplus_dsc_set_loading_effect(ctx, ctx->loading_effect);
		ctx->loading_effect_applied = !ret;
		if (ret)
			dev_err(dev, "Failed to restore loading effect: %d\n", ret);
	}
}

static void samsung_oneplus_gamma_capture(struct work_struct *work)
{
	struct samsung_oneplus_dsc *ctx =
		container_of(to_delayed_work(work), struct samsung_oneplus_dsc, gamma_work);
	struct mipi_dsi_device *dsi = ctx->dsi;
	unsigned long mode_flags;
	unsigned int end;
	int ret = 0;
	u8 production;

	guard(mutex)(&ctx->io_lock);
	if (!ctx->prepared || !ctx->brightness || ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF ||
	    READ_ONCE(ctx->aod_requested_mode) || ctx->gamma_state == SAMSUNG_ONEPLUS_GAMMA_READY ||
	    ctx->gamma_state == SAMSUNG_ONEPLUS_GAMMA_UNAVAILABLE)
		return;

	mode_flags = dsi->mode_flags;
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	if (ctx->gamma_state == SAMSUNG_ONEPLUS_GAMMA_IDLE) {
		ret = samsung_oneplus_gamma_read_production(dsi, &production);
		if (ret || !samsung_oneplus_gamma_supported(production)) {
			ctx->gamma_state = SAMSUNG_ONEPLUS_GAMMA_UNAVAILABLE;
			goto out;
		}
		ctx->gamma_state = SAMSUNG_ONEPLUS_GAMMA_COLLECTING;
	}

	/* Each address is a complete locked transaction. Yield between batches. */
	end = min_t(unsigned int, ctx->gamma_next + 8, sizeof(ctx->gamma_flash));
	for (; ctx->gamma_next < end; ctx->gamma_next++) {
		ret = samsung_oneplus_gamma_read_flash(dsi, ctx->gamma_next,
						       &ctx->gamma_flash[ctx->gamma_next]);
		if (ret)
			goto failed;
	}
	if (ctx->gamma_next < sizeof(ctx->gamma_flash)) {
		queue_delayed_work(system_power_efficient_wq, &ctx->gamma_work, 1);
		goto out;
	}

	if (!samsung_oneplus_gamma_flash_valid(ctx->gamma_flash)) {
		ret = -EBADMSG;
		goto failed;
	}
	ret = samsung_oneplus_gamma_read_otp(dsi, ctx->control_display == 0x30, ctx->gamma_otp);
	if (ret)
		goto failed;

	ctx->gamma_state = SAMSUNG_ONEPLUS_GAMMA_READY;
	goto restore_color;

failed:
	ctx->gamma_state = SAMSUNG_ONEPLUS_GAMMA_UNAVAILABLE;
restore_color:
	/* The HAL can select a profile before or between flash read batches. */
	samsung_oneplus_dsc_restore_color(ctx);
out:
	dsi->mode_flags = mode_flags;
	if (ret)
		dev_warn(&dsi->dev, "failed to capture refresh gamma: %d\n", ret);
}

static int samsung_oneplus_gamma_apply(struct samsung_oneplus_dsc *ctx, u8 control_display)
{
	static const u8 lock[] = { 0xf0, 0xa5, 0xa5 };
	const u8 *gamma = control_display == 0x30 ? ctx->gamma_otp : ctx->gamma_flash;
	u8 c8_pkt[1 + SAMSUNG_ONEPLUS_GAMMA_C8];
	u8 c9_pkt[1 + SAMSUNG_ONEPLUS_GAMMA_C9];
	u8 b3_pkt[1 + SAMSUNG_ONEPLUS_GAMMA_B3];
	const struct samsung_oneplus_dsc_cmd gamma_cmds[] = {
		DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
		{ MIPI_DSI_DCS_LONG_WRITE, 0, sizeof(c8_pkt), c8_pkt },
		{ MIPI_DSI_DCS_LONG_WRITE, 0, sizeof(c9_pkt), c9_pkt },
		DSC_SHORT(0, 0xb0, 0x02),
		{ MIPI_DSI_DCS_LONG_WRITE, 0, sizeof(b3_pkt), b3_pkt },
		{ MIPI_DSI_DCS_LONG_WRITE, 0, sizeof(lock), lock },
	};
	int ret;

	lockdep_assert_held(&ctx->io_lock);

	c8_pkt[0] = 0xc8;
	memcpy(c8_pkt + 1, gamma, SAMSUNG_ONEPLUS_GAMMA_C8);
	gamma += SAMSUNG_ONEPLUS_GAMMA_C8;

	c9_pkt[0] = 0xc9;
	memcpy(c9_pkt + 1, gamma, SAMSUNG_ONEPLUS_GAMMA_C9);
	gamma += SAMSUNG_ONEPLUS_GAMMA_C9;

	b3_pkt[0] = 0xb3;
	memcpy(b3_pkt + 1, gamma, SAMSUNG_ONEPLUS_GAMMA_B3);

	ret = samsung_oneplus_dsc_send_cmd_set_mode(ctx, gamma_cmds,
						    ARRAY_SIZE(gamma_cmds), 0, false);
	if (ret)
		samsung_oneplus_dsc_write(ctx->dsi, MIPI_DSI_DCS_LONG_WRITE,
					  0, lock, sizeof(lock));
	return ret;
}

static int samsung_oneplus_dsc_on(struct samsung_oneplus_dsc *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u8 control_display[] = { MIPI_DCS_WRITE_CONTROL_DISPLAY,
				 ctx->control_display };
	u8 oscillator_config[] = {
		0xc5, ctx->oscillator == SAMSUNG_ONEPLUS_OSC_113MHZ ? 0x08 : 0x09,
		0x10, 0xb4, 0x24, 0xfb,
	};

	samsung_oneplus_mark_dsi_activity(ctx);
	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_compression_mode_multi(&dsi_ctx, true);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc3, 0x00);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx,
					samsung_oneplus_dsc_decoder_config,
					sizeof(samsung_oneplus_dsc_decoder_config));
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 10000, 11000);
	if (!dsi_ctx.accum_err && ctx->oscillator == SAMSUNG_ONEPLUS_OSC_UNREAD) {
		int ret = samsung_oneplus_dsc_read_stage(ctx);

		if (ret)
			return ret;
		oscillator_config[1] = ctx->oscillator == SAMSUNG_ONEPLUS_OSC_113MHZ ?
				       0x08 : 0x09;
	}
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0x0000, 0x059f);
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0x0000, 0x0c2f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9,
				     0x01, 0xc0, 0x3c, 0x0b, 0x00, 0x00, 0x00,
				     0x11, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x45);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0x48);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x1e);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, oscillator_config,
					sizeof(oscillator_config));
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc5,
				     0x04, 0xff, 0x00, 0x01, 0x64);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x86);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xeb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0xd3);
	/* Stock "normal transition": 0x20 at 60 Hz, 0x30 at 90 Hz. */
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, control_display,
					sizeof(control_display));
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int samsung_oneplus_dsc_off(struct samsung_oneplus_dsc *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	if (ctx->s6e3fc2x01)
		return samsung_oneplus_dsc_send_cmd_set_mode(ctx, s6e3fc2x01_off,
							       ARRAY_SIZE(s6e3fc2x01_off), 0,
							       false);

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 10000, 11000);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int samsung_oneplus_dsc_start(struct samsung_oneplus_dsc *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	int ret;

	lockdep_assert_held(&ctx->io_lock);
	samsung_oneplus_dsc_reset(ctx);

	if (ctx->s6e3fc2x01) {
		ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
		return samsung_oneplus_dsc_send_cmd_set(ctx, s6e3fc2x01_on,
							  ARRAY_SIZE(s6e3fc2x01_on),
							  MIPI_DSI_MSG_USE_LPM);
	}

	ret = samsung_oneplus_dsc_on(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
	return ret;
}

static void samsung_oneplus_dsc_release_supplies(struct samsung_oneplus_dsc *ctx)
{
	lockdep_assert_held(&ctx->io_lock);

	for (int i = ARRAY_SIZE(samsung_oneplus_dsc_supplies) - 1; i >= 0; i--) {
		int ret;

		if (!(ctx->supply_votes & BIT(i)))
			continue;

		ret = regulator_disable(ctx->supplies[i].consumer);
		if (ret) {
			dev_warn(&ctx->dsi->dev, "failed to disable %s: %d\n",
				 ctx->supplies[i].supply, ret);
			return;
		}
		ctx->supply_votes &= ~BIT(i);
	}
}

static void samsung_oneplus_dsc_drop_supply_votes(void *data)
{
	struct samsung_oneplus_dsc *ctx = data;

	guard(mutex)(&ctx->io_lock);
	samsung_oneplus_dsc_release_supplies(ctx);
}

static int samsung_oneplus_dsc_vote_supply(struct samsung_oneplus_dsc *ctx,
					   unsigned int i, bool inherit)
{
	int ret;

	lockdep_assert_held(&ctx->io_lock);
	if (ctx->supply_votes & BIT(i))
		return 0;

	if (inherit) {
		ret = regulator_enable_if_enabled(ctx->supplies[i].consumer);
		if (ret <= 0)
			return ret ?: -ENODATA;
	} else {
		ret = regulator_enable(ctx->supplies[i].consumer);
		if (ret)
			return ret;
	}

	ctx->supply_votes |= BIT(i);
	return 0;
}

static void samsung_oneplus_dsc_adopt_boot_supplies(struct samsung_oneplus_dsc *ctx)
{
	guard(mutex)(&ctx->io_lock);

	if (ctx->prepared || !msm_dsi_has_boot_link(ctx->dsi->host))
		return;

	for (unsigned int i = 0; i < ARRAY_SIZE(samsung_oneplus_dsc_supplies); i++) {
		if (samsung_oneplus_dsc_vote_supply(ctx, i, true)) {
			samsung_oneplus_dsc_release_supplies(ctx);
			return;
		}
	}
}

static int samsung_oneplus_dsc_prepare_locked(struct samsung_oneplus_dsc *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	int ret;

	lockdep_assert_held(&ctx->io_lock);
	ret = samsung_oneplus_dsc_vote_supply(ctx, 0, false);
	if (ret < 0) {
		dev_err(dev, "Failed to enable vddio regulator: %d\n", ret);
		return ret;
	}
	/* The stock cold sequence has two 20 ms waits before asserting POC. */
	msleep(ctx->supply_votes & BIT(1) ? 20 : 40);

	ret = samsung_oneplus_dsc_vote_supply(ctx, 1, false);
	if (ret < 0) {
		dev_err(dev, "Failed to enable avdd regulator: %d\n", ret);
		goto disable_supplies;
	}
	msleep(5);

	u8 new_ctrl = samsung_oneplus_dsc_control_display(ctx);

	WRITE_ONCE(ctx->control_display, new_ctrl);
	ret = samsung_oneplus_dsc_start(ctx);
	if (ret)
		goto disable_supplies;
	if (ctx->s6e3fc2x01)
		goto panel_ready;

	/* Reset restores the native 90 Hz OTP table. */
	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_GAMMA) && new_ctrl == 0x20 &&
	    ctx->gamma_state == SAMSUNG_ONEPLUS_GAMMA_READY) {
		ret = samsung_oneplus_gamma_apply(ctx, new_ctrl);
		if (ret) {
			dev_warn(dev, "failed to apply refresh gamma: %d\n", ret);
			ctx->gamma_state = SAMSUNG_ONEPLUS_GAMMA_UNAVAILABLE;
			ret = samsung_oneplus_dsc_start(ctx);
			if (ret)
				goto disable_supplies;
		}
	}

	ret = samsung_oneplus_dsc_send_pps(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to transmit DSC PPS: %d\n", ret);
		goto disable_supplies;
	}

	ctx->loading_effect_applied = true;
	samsung_oneplus_dsc_restore_color(ctx);

	if (ctx->acl_mode) {
		u8 payload[2] = { MIPI_DCS_WRITE_POWER_SAVE, ctx->acl_mode };

		ret = samsung_oneplus_dsc_write(ctx->dsi,
						MIPI_DSI_DCS_SHORT_WRITE_PARAM,
						0, payload, sizeof(payload));
		if (ret)
			dev_warn(dev, "Failed to restore ACL mode: %d\n", ret);
	}

panel_ready:
	WRITE_ONCE(ctx->applied_dbv, 0);
	WRITE_ONCE(ctx->dbv_valid, false);
	WRITE_ONCE(ctx->dc_pcc_active, false);
	atomic64_set(&ctx->optical_pcc, 0);
	ctx->dc_applied_valid = false;
	ctx->dc_restore_pending = false;
	if (ctx->auth_status == SAMSUNG_ONEPLUS_FP_AUTH_RESUME)
		ctx->fp_dim_saved = true;
	WRITE_ONCE(ctx->fp_dim_restore_pending, ctx->fp_dim_saved);
	WRITE_ONCE(ctx->auth_status, SAMSUNG_ONEPLUS_FP_AUTH_IDLE);
	WRITE_ONCE(ctx->prepared, true);
	samsung_oneplus_publish_vrefresh(ctx, new_ctrl == 0x30 ? 90 : 60);
	return 0;

disable_supplies:
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	samsung_oneplus_dsc_release_supplies(ctx);
	return ret;
}

static int samsung_oneplus_dsc_prepare(struct drm_panel *panel)
{
	struct samsung_oneplus_dsc *ctx = to_samsung_oneplus_dsc(panel);
	enum msm_dpu_panel_power_state pwr;
	int ret;

	scoped_guard(mutex, &ctx->io_lock) {
		ret = samsung_oneplus_dsc_prepare_locked(ctx);
		if (ret) {
			/* A failed prepare stops status polling. */
			samsung_oneplus_esd_report(ctx, ctx->connector);
			return ret;
		}
		if (ctx->esd_state == SAMSUNG_ONEPLUS_ESD_ATTEMPTED ||
		    ctx->esd_state == SAMSUNG_ONEPLUS_ESD_REPORTED)
			ctx->esd_state = SAMSUNG_ONEPLUS_ESD_CHECK;
		pwr = samsung_oneplus_aod_power_state(ctx, READ_ONCE(ctx->aod_requested_mode));
	}

	samsung_oneplus_publish_power_state(ctx, pwr);
	return 0;
}

static int samsung_oneplus_dsc_unprepare(struct drm_panel *panel)
{
	struct samsung_oneplus_dsc *ctx = to_samsung_oneplus_dsc(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	scoped_guard(mutex, &ctx->io_lock) {
		if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_GAMMA)) {
			cancel_delayed_work(&ctx->gamma_work);
			if (ctx->gamma_state == SAMSUNG_ONEPLUS_GAMMA_COLLECTING) {
				ctx->gamma_state = SAMSUNG_ONEPLUS_GAMMA_IDLE;
				ctx->gamma_next = 0;
			}
		}
		WRITE_ONCE(ctx->brightness, 0);
		if (ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF) {
			ret = samsung_oneplus_dsc_hbm_off(ctx);
			if (ret)
				dev_warn(dev, "Failed to turn off HBM: %d\n", ret);
		}
		WRITE_ONCE(ctx->prepared, false);
		if (ctx->esd_state == SAMSUNG_ONEPLUS_ESD_CONFIRM)
			ctx->esd_state = SAMSUNG_ONEPLUS_ESD_CHECK;
		WRITE_ONCE(ctx->fp_dim_restore_pending, false);
		ret = samsung_oneplus_dsc_off(ctx);
		if (ret < 0)
			dev_err(dev, "Failed to turn off panel: %d\n", ret);

		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		samsung_oneplus_dsc_release_supplies(ctx);
		msleep(20);
		ctx->hbm_state = SAMSUNG_ONEPLUS_HBM_OFF;
		ctx->hbm_level = 0;
		WRITE_ONCE(ctx->force_screenfp, false);
		WRITE_ONCE(ctx->notify_dim_cmd, 0);
		WRITE_ONCE(ctx->notify_fppress_state, 0);
		ctx->optical_hbm = false;
		WRITE_ONCE(ctx->applied_dbv, 0);
		WRITE_ONCE(ctx->dbv_valid, false);
		WRITE_ONCE(ctx->dc_pcc_active, false);
		atomic64_set(&ctx->optical_pcc, 0);
		ctx->dc_applied_valid = false;
		ctx->dc_restore_pending = false;
	}

	samsung_oneplus_publish_power_state(ctx, MSM_DPU_PANEL_OFF);
	return 0;
}

static u8 samsung_oneplus_dsc_control_display(struct samsung_oneplus_dsc *ctx)
{
	struct drm_connector *connector = ctx->connector;

	if (ctx->s6e3fc2x01)
		return 0x20;

	/* Default to 60 Hz when the connector has no active mode. */
	if (connector && connector->state && connector->state->crtc &&
	    drm_mode_match(&connector->state->crtc->state->mode,
			   &samsung_oneplus_dsc_90hz_mode,
			   DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK))
		return 0x30;
	return 0x20;
}

/*
 * The OnePlus 7 Pro composer uses the EDID from dsi_connector_get_modes()
 * in the 4.14 DSI driver to identify the built-in display. Both detailed
 * timings use the 187.2 MHz DSC transfer clock for an 8 ms frame transfer.
 * Keep the fixed scanout modes and panel dimensions authoritative.
 */
static const u8 s6e3hc2_edid[EDID_LENGTH] = {
	0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x44,
	0x6d, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x1b, 0x10,
	0x01, 0x03, 0x80, 0x50, 0x2d, 0x78, 0x0a, 0x0d, 0xc9,
	0xa0, 0x57, 0x47, 0x98, 0x27, 0x12, 0x48, 0x4c, 0x00,
	0x00, 0x00, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
	/* QHD at 90 Hz, then QHD at 60 Hz */
	0x20, 0x49, 0xa0, 0x20, 0x50, 0x30, 0x10, 0xc0, 0x10,
	0x08, 0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x20, 0x49, 0xa0, 0x20, 0x50, 0x30, 0x30, 0xc6, 0x10,
	0x08, 0x0c, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	/* Unused descriptor, followed by the legacy panel name string */
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0xfe, 0x00, 0x73, 0x61, 0x6d, 0x73,
	0x75, 0x6e, 0x67, 0x20, 0x64, 0x73, 0x63, 0x20, 0x63,
	0x00, 0xa6,
};

static int s6e3hc2_update_edid(struct drm_connector *connector)
{
	const struct drm_edid *edid;
	int ret;

	edid = drm_edid_alloc(s6e3hc2_edid, sizeof(s6e3hc2_edid));
	if (!edid)
		return -ENOMEM;

	ret = drm_edid_connector_update(connector, edid);
	drm_edid_free(edid);

	return ret;
}

static int samsung_oneplus_dsc_get_modes(struct drm_panel *panel,
					 struct drm_connector *connector)
{
	static const struct drm_display_mode * const qhd_modes[] = {
		&samsung_oneplus_dsc_60hz_mode,
		&samsung_oneplus_dsc_90hz_mode,
	};
	static const struct drm_display_mode * const fhd_modes[] = {
		&s6e3fc2x01_mode,
	};
	struct samsung_oneplus_dsc *ctx = to_samsung_oneplus_dsc(panel);
	const struct drm_display_mode * const *modes = ctx->s6e3fc2x01 ? fhd_modes : qhd_modes;
	unsigned int count = ctx->s6e3fc2x01 ? ARRAY_SIZE(fhd_modes) : ARRAY_SIZE(qhd_modes);
	struct drm_display_mode *mode;
	unsigned int i;

	ctx->connector = connector;
	samsung_oneplus_dsc_connector_attrs(ctx, connector);
	if (!ctx->s6e3fc2x01 && !connector->edid_blob_ptr) {
		int ret = s6e3hc2_update_edid(connector);

		if (ret)
			dev_warn_ratelimited(&ctx->dsi->dev,
					     "failed to publish panel EDID: %d\n", ret);
	}

	for (i = 0; i < count; i++) {
		mode = drm_mode_duplicate(connector->dev, modes[i]);
		if (!mode)
			break;
		mode->flags |= connector->dev->mode_config.extra_mode_flags &
			       DRM_MODE_FLAG_CMD_MODE_PANEL;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}
	connector->display_info.width_mm = modes[0]->width_mm;
	connector->display_info.height_mm = modes[0]->height_mm;
	return i;
}

static const struct drm_panel_funcs samsung_oneplus_dsc_panel_funcs = {
	.prepare = samsung_oneplus_dsc_prepare,
	.unprepare = samsung_oneplus_dsc_unprepare,
	.get_modes = samsung_oneplus_dsc_get_modes,
};

static int samsung_oneplus_dsc_bl_get_brightness(struct backlight_device *bl)
{
	struct samsung_oneplus_dsc *ctx = bl_get_data(bl);

	return min(backlight_get_brightness(bl),
		   bl->props.max_brightness - READ_ONCE(ctx->cooling_target));
}

static int samsung_oneplus_dsc_bl_update_status(struct backlight_device *bl)
{
	struct samsung_oneplus_dsc *ctx = bl_get_data(bl);
	u16 brightness = samsung_oneplus_dsc_bl_get_brightness(bl);
	u16 prev_brightness;
	bool sf_active = false;
	int ret;

	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DC_DIMMING) &&
	    READ_ONCE(ctx->dc_mode))
		sf_active = samsung_oneplus_dc_sf_commit_active(ctx);

	guard(mutex)(&ctx->io_lock);
	samsung_oneplus_sensor_report(&ctx->bl_sensor, brightness);
	prev_brightness = ctx->brightness;
	WRITE_ONCE(ctx->brightness, brightness);
	samsung_oneplus_queue_esd(ctx);
	if (!ctx->prepared) {
		ctx->dc_restore_pending = false;
		return 0;
	}

	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_FOD) &&
	    samsung_oneplus_fp_restore_ready(ctx))
		schedule_work(&ctx->fp_restore_work);

	/* Panel enable and disable can already hold the follower lock. */
	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_FOD) &&
	    !ctx->brightness && ctx->optical_hbm &&
	    ctx->optical_scene == MSM_DPU_FINGERPRINT_NORMAL) {
		ctx->optical_withdrawal_pending = true;
		schedule_work(&ctx->optical_withdraw_work);
	}

	if (ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_ON &&
	    (ctx->brightness || (ctx->optical_hbm &&
				ctx->optical_scene == MSM_DPU_FINGERPRINT_DOZE)))
		return 0;

	if (ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF) {
		ret = samsung_oneplus_dsc_hbm_off(ctx);
		if (!ret)
			ctx->optical_hbm = false;
		if (ctx->dc_mode)
			samsung_oneplus_queue_dc_update(ctx, sf_active);
	} else if (samsung_oneplus_dc_should_engage(ctx, brightness)) {
		u16 floor = samsung_oneplus_dc_effective_floor(ctx);

		samsung_oneplus_rebuild_dc_lut_locked(ctx, floor);
		ctx->dc_restore_pending = false;
		if (ctx->dbv_valid && ctx->applied_dbv == floor) {
			if (prev_brightness != brightness)
				samsung_oneplus_queue_dc_update(ctx, sf_active);
			return 0;
		}
		if (ctx->dc_pcc_active ||
		    (ctx->dbv_valid && ctx->applied_dbv > floor))
			ret = 0;
		else
			ret = samsung_oneplus_dsc_write_brightness(ctx, brightness);
		samsung_oneplus_queue_dc_update(ctx, sf_active);
	} else if (brightness > 0 && ctx->dc_pcc_active) {
		ctx->dc_restore_pending = true;
		samsung_oneplus_queue_dc_update(ctx, sf_active);
		ret = 0;
	} else {
		ctx->dc_restore_pending = false;
		ret = samsung_oneplus_dsc_write_brightness(ctx, brightness);
	}

	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_GAMMA) && !ret && brightness &&
	    (ctx->gamma_state == SAMSUNG_ONEPLUS_GAMMA_IDLE ||
	     ctx->gamma_state == SAMSUNG_ONEPLUS_GAMMA_COLLECTING)) {
		if (ctx->gamma_armed)
			queue_delayed_work(system_power_efficient_wq, &ctx->gamma_work, 0);
		ctx->gamma_armed = true;
	}

	return ret;
}

static const struct backlight_ops samsung_oneplus_dsc_bl_ops = {
	.update_status = samsung_oneplus_dsc_bl_update_status,
	.get_brightness = samsung_oneplus_dsc_bl_get_brightness,
};

static struct backlight_device *
samsung_oneplus_dsc_create_backlight(struct samsung_oneplus_dsc *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	struct device *parent = ctx->dsi->host && ctx->dsi->host->dev &&
				ctx->dsi->host->dev->parent ?
				ctx->dsi->host->dev->parent : dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 200,
		.max_brightness = SAMSUNG_ONEPLUS_MAX_BRIGHTNESS,
	};

	return devm_backlight_device_register(dev, "panel0-backlight", parent, ctx,
					      &samsung_oneplus_dsc_bl_ops, &props);
}

static int samsung_oneplus_bl_get_max_state(struct thermal_cooling_device *cdev,
					    unsigned long *state)
{
	*state = SAMSUNG_ONEPLUS_MAX_BRIGHTNESS;
	return 0;
}

static int samsung_oneplus_bl_get_cur_state(struct thermal_cooling_device *cdev,
					    unsigned long *state)
{
	struct samsung_oneplus_dsc *ctx = cdev->devdata;

	*state = READ_ONCE(ctx->cooling_state);
	return 0;
}

static int samsung_oneplus_bl_set_cur_state(struct thermal_cooling_device *cdev,
					    unsigned long state)
{
	struct samsung_oneplus_dsc *ctx = cdev->devdata;
	struct backlight_device *bl = ctx->panel.backlight;
	int ret;

	if (state > SAMSUNG_ONEPLUS_MAX_BRIGHTNESS)
		return -EINVAL;

	/* Keep the latest user request while a temperature cap is active. */
	guard(mutex)(&bl->ops_lock);
	if (ctx->cooling_target == state && ctx->cooling_state == state)
		return 0;
	WRITE_ONCE(ctx->cooling_target, state);
	ret = backlight_update_status(bl);
	if (!ret)
		WRITE_ONCE(ctx->cooling_state, state);

	return ret;
}

static const struct thermal_cooling_device_ops samsung_oneplus_bl_cooling_ops = {
	.get_max_state = samsung_oneplus_bl_get_max_state,
	.get_cur_state = samsung_oneplus_bl_get_cur_state,
	.set_cur_state = samsung_oneplus_bl_set_cur_state,
};

static void samsung_oneplus_bl_register_cooling(struct samsung_oneplus_dsc *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	struct thermal_cooling_device *cdev;

	if (!IS_ENABLED(CONFIG_THERMAL_OF) || !of_property_present(dev->of_node, "#cooling-cells"))
		return;

	cdev = devm_thermal_of_cooling_device_register(dev, 0, dev_name(&ctx->panel.backlight->dev),
						       ctx, &samsung_oneplus_bl_cooling_ops);
	if (IS_ERR(cdev))
		dev_warn(dev, "cannot register backlight cooler: %pe\n", cdev);
}

static int samsung_oneplus_dc_status_show(struct seq_file *m, void *v)
{
	struct samsung_oneplus_dsc *ctx = m->private;

	seq_printf(m, "%u\n", !!READ_ONCE(ctx->dc_mode));
	return 0;
}

static int samsung_oneplus_fresh_rate_show(struct seq_file *m, void *v)
{
	struct samsung_oneplus_dsc *ctx = m->private;

	seq_printf(m, "%u\n", READ_ONCE(ctx->control_display) == 0x30 ? 90 : 60);
	return 0;
}

static int samsung_oneplus_brightness_show(struct seq_file *m, void *v)
{
	struct samsung_oneplus_dsc *ctx = m->private;

	seq_printf(m, "%u\n", READ_ONCE(ctx->brightness));
	return 0;
}

static int samsung_oneplus_optical_state_show(struct seq_file *m, void *v)
{
	struct samsung_oneplus_dsc *ctx = m->private;
	enum msm_dpu_panel_power_state ps = READ_ONCE(ctx->power_state);
	enum samsung_oneplus_hbm_state hbm_state = READ_ONCE(ctx->hbm_state);
	bool prepared = READ_ONCE(ctx->prepared);
	bool optical_hbm = READ_ONCE(ctx->optical_hbm);
	u32 bl = READ_ONCE(ctx->brightness);
	u32 dc_mode = READ_ONCE(ctx->dc_mode);
	u32 fps = READ_ONCE(ctx->control_display) == 0x30 ? 90 : 60;
	u64 pcc_val = atomic64_read(&ctx->optical_pcc);
	u64 roi_gen = 0;
	bool roi_sec = false;
	u32 pwr, hbm, dbv, pcc_en, r_pcc, g_pcc, b_pcc;

	if (ps == MSM_DPU_PANEL_OFF ||
	    (!prepared && !msm_dsi_has_boot_link(ctx->dsi->host)))
		pwr = 0;
	else if (ps == MSM_DPU_PANEL_ON)
		pwr = 1;
	else
		pwr = 2;

	if (pwr == 0)
		hbm = 0;
	else if (optical_hbm || hbm_state == SAMSUNG_ONEPLUS_HBM_ON)
		hbm = 5;
	else if (hbm_state == SAMSUNG_ONEPLUS_HBM_BRIGHTNESS ||
		 hbm_state == SAMSUNG_ONEPLUS_HBM_BRIGHTNESS_UNKNOWN)
		hbm = clamp_t(u32, READ_ONCE(ctx->hbm_level) ?: 1U, 1U, 4U);
	else
		hbm = 0;

	if (pwr == 0)
		dbv = 0;
	else if (hbm == 5)
		dbv = 4095;
	else if (READ_ONCE(ctx->dbv_valid))
		dbv = READ_ONCE(ctx->applied_dbv);
	else
		dbv = bl;

	if (pwr != 0 && hbm == 0 && READ_ONCE(ctx->dc_pcc_active) &&
	    (pcc_val >> 48)) {
		pcc_en = 1;
		r_pcc = (pcc_val >> 32) & 0xffffU;
		g_pcc = (pcc_val >> 16) & 0xffffU;
		b_pcc = pcc_val & 0xffffU;
	} else {
		pcc_en = 0;
		r_pcc = MSM_DPU_PCC_IDENTITY;
		g_pcc = MSM_DPU_PCC_IDENTITY;
		b_pcc = MSM_DPU_PCC_IDENTITY;
	}

	oneplus_sm8150_dpu_read_roi_state(&roi_gen, &roi_sec);

	seq_printf(m,
		   "bl=%u dbv=%u dc_mode=%u pcc_en=%u r_pcc=%u g_pcc=%u b_pcc=%u hbm=%u fps=%u pwr=%u roi_gen=%llu roi_sec=%u\n",
		   bl, dbv, dc_mode, pcc_en, r_pcc, g_pcc, b_pcc,
		   hbm, fps, pwr, roi_gen, roi_sec ? 1U : 0U);
	return 0;
}

static ssize_t samsung_oneplus_sensor_event_num_read(struct file *file,
						     char __user *user_buf,
						     size_t count, loff_t *ppos)
{
	struct samsung_oneplus_sensor_chan *chan = pde_data(file_inode(file));
	struct input_handle *handle;
	char name[32] = {};
	bool found = false;

	if (!chan || !chan->input)
		return 0;

	scoped_guard(mutex, &chan->input->mutex) {
		list_for_each_entry(handle, &chan->input->h_list, d_node) {
			if (!strncmp(handle->name, "event", 5)) {
				strscpy(name, handle->name, sizeof(name));
				found = true;
				break;
			}
		}
	}
	if (!found)
		return 0;

	return simple_read_from_buffer(user_buf, count, ppos, name, strlen(name));
}

static const struct proc_ops samsung_oneplus_sensor_event_num_ops = {
	.proc_read = samsung_oneplus_sensor_event_num_read,
	.proc_lseek = default_llseek,
};

static ssize_t samsung_oneplus_sensor_enable_read(struct file *file,
						  char __user *user_buf,
						  size_t count, loff_t *ppos)
{
	struct samsung_oneplus_sensor_chan *chan = pde_data(file_inode(file));
	char page[4];
	int len;

	if (!chan)
		return 0;

	len = scnprintf(page, sizeof(page), "%d\n", READ_ONCE(chan->report_enabled));
	return simple_read_from_buffer(user_buf, count, ppos, page, len);
}

static ssize_t samsung_oneplus_sensor_enable_write(struct file *file,
						   const char __user *buffer,
						   size_t count, loff_t *ppos)
{
	struct samsung_oneplus_sensor_chan *chan = pde_data(file_inode(file));
	char buf[8] = {};
	size_t len = min(count, sizeof(buf) - 1);

	if (!chan || !len)
		return count;
	if (copy_from_user(buf, buffer, len))
		return -EFAULT;

	if (buf[0] == '0')
		WRITE_ONCE(chan->report_enabled, false);
	else if (buf[0] == '1')
		WRITE_ONCE(chan->report_enabled, true);

	return count;
}

static const struct proc_ops samsung_oneplus_sensor_enable_ops = {
	.proc_read = samsung_oneplus_sensor_enable_read,
	.proc_write = samsung_oneplus_sensor_enable_write,
	.proc_lseek = default_llseek,
};

static int samsung_oneplus_init_sensor_input(struct device *dev,
					     struct samsung_oneplus_sensor_chan *chan,
					     const char *name)
{
	struct input_dev *input;
	int ret;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = name;
	input_set_capability(input, EV_MSC, MSC_RAW);

	ret = input_register_device(input);
	if (ret)
		return ret;

	chan->input = input;
	return 0;
}

static void samsung_oneplus_remove_sensor_proc(void *data)
{
	struct samsung_oneplus_dsc *ctx = data;

	proc_remove(ctx->bl_sensor.dir);
	proc_remove(ctx->fps_sensor.dir);
	proc_remove(ctx->dc_sensor.dir);
}

static void samsung_oneplus_init_sensor_proc(struct samsung_oneplus_dsc *ctx)
{
	ctx->dc_sensor.dir = proc_mkdir("dc_for_sensor", NULL);
	if (ctx->dc_sensor.dir) {
		proc_create_single_data("dc_status", 0444, ctx->dc_sensor.dir,
					samsung_oneplus_dc_status_show, ctx);
		proc_create_data("dc_mode_event_num", 0444, ctx->dc_sensor.dir,
				 &samsung_oneplus_sensor_event_num_ops,
				 &ctx->dc_sensor);
		proc_create_data("dc_mode_report_enable", 0666, ctx->dc_sensor.dir,
				 &samsung_oneplus_sensor_enable_ops,
				 &ctx->dc_sensor);
	}

	ctx->fps_sensor.dir = proc_mkdir("fresh_rate_for_sensor", NULL);
	if (ctx->fps_sensor.dir) {
		proc_create_single_data("fresh_rate", 0444, ctx->fps_sensor.dir,
					samsung_oneplus_fresh_rate_show, ctx);
		proc_create_data("fresh_rate_event_num", 0444, ctx->fps_sensor.dir,
				 &samsung_oneplus_sensor_event_num_ops,
				 &ctx->fps_sensor);
		proc_create_data("fresh_rate_enable", 0666, ctx->fps_sensor.dir,
				 &samsung_oneplus_sensor_enable_ops,
				 &ctx->fps_sensor);
	}

	ctx->bl_sensor.dir = proc_mkdir("brightness_for_sensor", NULL);
	if (ctx->bl_sensor.dir) {
		proc_create_single_data("brightness", 0444, ctx->bl_sensor.dir,
					samsung_oneplus_brightness_show, ctx);
		proc_create_single_data("optical_state", 0444, ctx->bl_sensor.dir,
					samsung_oneplus_optical_state_show, ctx);
		proc_create_data("brightness_event_num", 0444, ctx->bl_sensor.dir,
				 &samsung_oneplus_sensor_event_num_ops,
				 &ctx->bl_sensor);
		proc_create_data("brightness_enable", 0666, ctx->bl_sensor.dir,
				 &samsung_oneplus_sensor_enable_ops,
				 &ctx->bl_sensor);
	}
}

#define OPLUS_PANEL_IOCTL_BASE			'o'
#define OPLUS_PANEL_NR_SET_POWER		0x01
#define OPLUS_PANEL_NR_GET_POWER		0x02
#define OPLUS_PANEL_NR_SET_SEED			0x03
#define OPLUS_PANEL_NR_GET_SEED			0x04
#define OPLUS_PANEL_NR_GET_PANELID		0x05
#define OPLUS_PANEL_NR_SET_FFL			0x06
#define OPLUS_PANEL_NR_GET_FFL			0x07
#define OPLUS_PANEL_NR_SET_AOD			0x08
#define OPLUS_PANEL_NR_GET_AOD			0x09
#define OPLUS_PANEL_NR_SET_MAX_BRIGHTNESS	0x0A
#define OPLUS_PANEL_NR_GET_MAX_BRIGHTNESS	0x0B
#define OPLUS_PANEL_NR_GET_PANELINFO		0x0C
#define OPLUS_PANEL_NR_GET_CCD			0x0D
#define OPLUS_PANEL_NR_GET_SERIAL_NUMBER	0x0E
#define OPLUS_PANEL_NR_SET_HBM			0x0F
#define OPLUS_PANEL_NR_GET_HBM			0x10
#define OPLUS_PANEL_NR_SET_DIM_ALPHA		0x11
#define OPLUS_PANEL_NR_GET_DIM_ALPHA		0x12
#define OPLUS_PANEL_NR_SET_DIM_DC_ALPHA		0x13
#define OPLUS_PANEL_NR_GET_DIM_DC_ALPHA		0x14
#define OPLUS_PANEL_NR_SET_POWER_STATUS		0x18
#define OPLUS_PANEL_NR_GET_POWER_STATUS		0x19
#define OPLUS_PANEL_NR_SET_CLOSEBL_FLAG		0x1B
#define OPLUS_PANEL_NR_GET_CLOSEBL_FLAG		0x1C
#define OPLUS_PANEL_NR_SET_DIMLAYER_HBM		0x1F
#define OPLUS_PANEL_NR_GET_DIMLAYER_HBM		0x20
#define OPLUS_PANEL_NR_SET_DIMLAYER_BL_EN	0x21
#define OPLUS_PANEL_NR_GET_DIMLAYER_BL_EN	0x22
#define OPLUS_PANEL_NR_SET_FP_PRESS		0x29
#define OPLUS_PANEL_NR_GET_OPLUS_BRIGHTNESS	0x2B
#define OPLUS_PANEL_NR_GET_OPLUS_BRIGHTNESS_ALT	0x35
#define OPLUS_PANEL_NR_SET_CABC_STATUS		0x59
#define OPLUS_PANEL_NR_GET_CABC_STATUS		0x5A
#define OPLUS_PANEL_NR_SET_PWM_TURBO		0x66
#define OPLUS_PANEL_NR_GET_PWM_TURBO		0x67
#define OPLUS_PANEL_NR_SET_PWM_PULSE		0x72
#define OPLUS_PANEL_NR_GET_PWM_PULSE		0x73

struct oplus_panel_vol_set {
	u32 panel_id;
	u32 panel_vol;
};

struct oplus_panel_vol_get {
	u32 panel_id;
	u32 panel_min;
	u32 panel_cur;
	u32 panel_max;
};

struct oplus_panel_id {
	u32 da;
	u32 db;
	u32 dc;
};

struct oplus_panel_info {
	char version[32];
	char manufacture[32];
};

struct oplus_panel_serial_number {
	u32 date;
	u32 precise_time;
};

static DEFINE_MUTEX(oplus_display_lock);
static DEFINE_SPINLOCK(oplus_fp_state_lock);
static struct samsung_oneplus_dsc *oplus_active_ctx;
static struct kobject *oplus_display_kobj;

static struct {
	u32 seed;
	u32 hbm;
	u32 ffl;
	u32 aod;
	u32 aod_light_mode;
	u32 max_brightness;
	u32 dim_alpha;
	u32 dim_dc_alpha;
	u32 dimlayer_hbm;
	u32 dimlayer_bl_en;
	u32 dimlayer_set_bl;
	u32 fp_press;
	u32 panel_blank;
	u32 power_status;
	u32 closebl_flag;
	u32 cabc_status;
	u32 osc_clock;
	u32 panel_vol[4];
} oplus_state = {
	.max_brightness = SAMSUNG_ONEPLUS_MAX_BRIGHTNESS,
	.power_status = MSM_DPU_PANEL_ON,
	.osc_clock = 113000,
	.panel_vol = { 1800000, 1800000, 3000000, 3000000 },
};

static int oplus_fp_x;
static int oplus_fp_y;
static int oplus_fp_touch_state;

void oplus_display_notify_fp_state(int x, int y, int touch_state)
{
	unsigned long flags;
	bool changed;

	spin_lock_irqsave(&oplus_fp_state_lock, flags);
	changed = (oplus_fp_x != x) || (oplus_fp_y != y) ||
		  (oplus_fp_touch_state != touch_state);
	oplus_fp_x = x;
	oplus_fp_y = y;
	oplus_fp_touch_state = touch_state;
	spin_unlock_irqrestore(&oplus_fp_state_lock, flags);

	/* Touch IRQs may run before the display bridge has registered. */
	if (changed && kernel_kobj)
		sysfs_notify(kernel_kobj, "oplus_display", "fp_state");
}
EXPORT_SYMBOL_GPL(oplus_display_notify_fp_state);

static void samsung_oneplus_oplus_bind(struct samsung_oneplus_dsc *ctx)
{
	guard(mutex)(&oplus_display_lock);
	oplus_active_ctx = ctx;
}

static void samsung_oneplus_oplus_unbind(void *data)
{
	struct samsung_oneplus_dsc *ctx = data;

	guard(mutex)(&oplus_display_lock);
	if (oplus_active_ctx == ctx)
		oplus_active_ctx = NULL;
}

static struct drm_connector *
oplus_get_connector_ref(struct samsung_oneplus_dsc *ctx,
			struct drm_device **out_dev)
{
	struct drm_connector *connector;

	if (!ctx)
		return NULL;

	guard(mutex)(&ctx->sysfs_lock);
	connector = ctx->sysfs_connector;
	if (!connector)
		return NULL;

	*out_dev = connector->dev;
	drm_dev_get(*out_dev);
	drm_connector_get(connector);
	return connector;
}

static int oplus_apply_seed(u32 val)
{
	struct samsung_oneplus_dsc *ctx;
	enum samsung_oneplus_seed_mode mode;
	bool loading_effect = false;
	int ret = 0;

	guard(mutex)(&oplus_display_lock);
	oplus_state.seed = val;
	ctx = oplus_active_ctx;
	if (!ctx)
		return 0;
	if (ctx->s6e3fc2x01)
		return -EOPNOTSUPP;

	switch (val) {
	case 0:
		mode = SAMSUNG_ONEPLUS_SEED_P3;
		loading_effect = true;
		break;
	case 1:
		mode = SAMSUNG_ONEPLUS_SEED_SRGB;
		break;
	case 2:
		mode = SAMSUNG_ONEPLUS_SEED_P3;
		break;
	case 3:
		mode = SAMSUNG_ONEPLUS_SEED_CUSTOM_SRGB;
		break;
	case 4:
		mode = SAMSUNG_ONEPLUS_SEED_WIDE;
		break;
	default:
		mode = SAMSUNG_ONEPLUS_SEED_SRGB;
		break;
	}

	guard(mutex)(&ctx->io_lock);
	if (ctx->prepared) {
		ret = samsung_oneplus_dsc_set_seed(ctx, mode);
		ctx->seed_applied = !ret;
		if (!ret) {
			ret = samsung_oneplus_dsc_set_loading_effect(ctx, loading_effect);
			ctx->loading_effect_applied = !ret;
		}
		if (ret)
			return ret;
	}
	ctx->selected_seed = mode;
	ctx->requested_seeds |= BIT(mode);
	ctx->seed_command_custom = false;
	WRITE_ONCE(ctx->srgb_mode, false);
	ctx->loading_effect = loading_effect;
	ctx->loading_effect_requested = true;
	return 0;
}

static int oplus_apply_hbm(u32 val)
{
	struct samsung_oneplus_dsc *ctx;
	int ret = 0;

	guard(mutex)(&oplus_display_lock);
	oplus_state.hbm = val;
	ctx = oplus_active_ctx;
	if (!ctx)
		return 0;

	guard(mutex)(&ctx->io_lock);
	if (ctx->optical_hbm)
		return 0;

	if (!val) {
		if (ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF) {
			ret = samsung_oneplus_dsc_hbm_off(ctx);
			if (ret)
				return ret;
		}
		ctx->hbm_level = 0;
		WRITE_ONCE(ctx->force_screenfp, false);
		if (ctx->dc_mode &&
		    (ctx->dc_pcc_active ||
		     samsung_oneplus_dc_should_engage(ctx, ctx->brightness)))
			samsung_oneplus_queue_dc_update(ctx, false);
		return 0;
	}

	if (!ctx->prepared || !ctx->brightness)
		return 0;
	if (ctx->hbm_state == SAMSUNG_ONEPLUS_HBM_ON)
		return 0;
	if (ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF) {
		ret = samsung_oneplus_dsc_hbm_off(ctx);
		if (ret)
			return ret;
	}

	ret = samsung_oneplus_dsc_program_hbm(ctx, true, false);
	if (ret) {
		samsung_oneplus_dsc_hbm_off(ctx);
		return ret;
	}
	ctx->hbm_state = SAMSUNG_ONEPLUS_HBM_ON;
	ctx->hbm_level = 5;
	if (ctx->dc_mode && ctx->dc_pcc_active)
		samsung_oneplus_queue_dc_update(ctx, false);
	return 0;
}

static u32 oplus_read_hbm(void)
{
	struct samsung_oneplus_dsc *ctx;

	guard(mutex)(&oplus_display_lock);
	ctx = oplus_active_ctx;
	if (!ctx)
		return oplus_state.hbm;

	guard(mutex)(&ctx->io_lock);
	return ctx->hbm_state != SAMSUNG_ONEPLUS_HBM_OFF ? (ctx->hbm_level ?: 1) : 0;
}

static int oplus_apply_dimlayer_bl_en(u32 val)
{
	struct samsung_oneplus_dsc *ctx;
	struct drm_connector *connector;
	struct drm_device *drm_dev = NULL;
	u8 mode, prev_mode;
	int ret = 0;

	if (val > SAMSUNG_ONEPLUS_DC_MODE_FULL)
		return -EINVAL;
	mode = val;

	guard(mutex)(&oplus_display_lock);
	ctx = oplus_active_ctx;
	if (!ctx) {
		oplus_state.dimlayer_bl_en = mode;
		return 0;
	}

	connector = oplus_get_connector_ref(ctx, &drm_dev);
	scoped_guard(mutex, &ctx->dc_request_lock) {
		scoped_guard(mutex, &ctx->io_lock) {
			prev_mode = ctx->dc_mode;
			if (prev_mode == mode) {
				oplus_state.dimlayer_bl_en = mode;
				samsung_oneplus_sensor_report(&ctx->dc_sensor,
							      mode != 0);
				goto out_put;
			}
			WRITE_ONCE(ctx->dc_mode, mode);
			ctx->dc_restore_pending =
				!samsung_oneplus_dc_should_engage(ctx,
								  ctx->brightness);
		}
		if (connector && ctx->dc_registered) {
			ret = msm_dpu_update_dc_dimming(connector);
			if (ret) {
				scoped_guard(mutex, &ctx->io_lock) {
					WRITE_ONCE(ctx->dc_mode, prev_mode);
					ctx->dc_restore_pending =
						!samsung_oneplus_dc_should_engage(ctx,
										  ctx->brightness);
				}
				samsung_oneplus_queue_dc_update(ctx, false);
				goto out_put;
			}
		}
		oplus_state.dimlayer_bl_en = mode;
		samsung_oneplus_dc_restore_if_pending(ctx);
		samsung_oneplus_sensor_report(&ctx->dc_sensor, mode != 0);
	}

out_put:
	if (connector) {
		drm_connector_put(connector);
		drm_dev_put(drm_dev);
	}
	return ret;
}

static u32 oplus_read_dimlayer_bl_en(void)
{
	struct samsung_oneplus_dsc *ctx;

	guard(mutex)(&oplus_display_lock);
	ctx = oplus_active_ctx;
	if (!ctx)
		return oplus_state.dimlayer_bl_en;
	return READ_ONCE(ctx->dc_mode);
}

static int oplus_apply_dimlayer_hbm(u32 val)
{
	struct samsung_oneplus_dsc *ctx;
	struct drm_connector *connector;
	struct drm_device *drm_dev = NULL;
	enum msm_dpu_fingerprint_request req;
	int ret = 0;

	guard(mutex)(&oplus_display_lock);
	oplus_state.dimlayer_hbm = !!val;
	ctx = oplus_active_ctx;
	if (!ctx)
		return 0;

	connector = oplus_get_connector_ref(ctx, &drm_dev);
	if (!connector)
		return 0;

	scoped_guard(mutex, &ctx->fp_request_lock) {
		if (val) {
			bool doze = READ_ONCE(ctx->power_state) == MSM_DPU_PANEL_DOZE_LP1 ||
				    READ_ONCE(ctx->power_state) == MSM_DPU_PANEL_DOZE_LP2 ||
				    READ_ONCE(ctx->aod_requested_mode) == 2;

			req = doze ? MSM_DPU_FINGERPRINT_DIM_DOZE : MSM_DPU_FINGERPRINT_DIM;
			ret = msm_dpu_set_fingerprint_request(connector, req, true);
		} else {
			req = MSM_DPU_FINGERPRINT_DIM;
			ret = msm_dpu_set_fingerprint_request(connector, req, false);
		}
		if (!ret) {
			scoped_guard(mutex, &ctx->io_lock) {
				ctx->fp_dim_saved = val && req == MSM_DPU_FINGERPRINT_DIM;
				WRITE_ONCE(ctx->fp_dim_restore_pending, false);
			}
		}
	}

	drm_connector_put(connector);
	drm_dev_put(drm_dev);
	return ret;
}

static int oplus_apply_fp_press(u32 val)
{
	struct samsung_oneplus_dsc *ctx;
	struct drm_connector *connector;
	struct drm_device *drm_dev = NULL;
	int ret = 0;

	guard(mutex)(&oplus_display_lock);
	oplus_state.fp_press = !!val;
	ctx = oplus_active_ctx;
	if (!ctx)
		return 0;

	connector = oplus_get_connector_ref(ctx, &drm_dev);
	if (!connector)
		return 0;

	ret = msm_dpu_set_fingerprint_request(connector, MSM_DPU_FINGERPRINT_PRESS,
					      !!val);
	drm_connector_put(connector);
	drm_dev_put(drm_dev);
	return ret;
}

static int oplus_apply_aod(u32 val)
{
	struct samsung_oneplus_dsc *ctx;

	guard(mutex)(&oplus_display_lock);
	oplus_state.aod = val;
	ctx = oplus_active_ctx;
	if (!ctx)
		return 0;

	WRITE_ONCE(ctx->aod_requested_mode, (int)val);
	if (READ_ONCE(ctx->prepared)) {
		samsung_oneplus_publish_power_state(ctx,
						    samsung_oneplus_aod_power_state(ctx, (int)val));
		if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DC_DIMMING) &&
		    READ_ONCE(ctx->dc_mode))
			samsung_oneplus_queue_dc_update(ctx, false);
	}
	return 0;
}

static int oplus_apply_cabc(u32 val)
{
	struct samsung_oneplus_dsc *ctx;
	u8 payload[2];
	int ret = 0;

	if (val > 3)
		return -EINVAL;

	guard(mutex)(&oplus_display_lock);
	oplus_state.cabc_status = val;
	ctx = oplus_active_ctx;
	if (!ctx)
		return 0;
	if (ctx->s6e3fc2x01)
		return -EOPNOTSUPP;

	guard(mutex)(&ctx->io_lock);
	ctx->acl_mode = val;
	if (ctx->prepared) {
		payload[0] = MIPI_DCS_WRITE_POWER_SAVE;
		payload[1] = val;
		ret = samsung_oneplus_dsc_write(ctx->dsi,
						MIPI_DSI_DCS_SHORT_WRITE_PARAM,
						0, payload, sizeof(payload));
	}
	return ret;
}

static int oplus_apply_osc_clock(u32 val)
{
	struct samsung_oneplus_dsc *ctx;
	enum samsung_oneplus_oscillator osc;
	int ret = 0;

	if (val == 0 || val == 90250)
		osc = SAMSUNG_ONEPLUS_OSC_STANDARD;
	else if (val == 1 || val == 113000)
		osc = SAMSUNG_ONEPLUS_OSC_113MHZ;
	else
		return -EINVAL;

	guard(mutex)(&oplus_display_lock);
	oplus_state.osc_clock = osc == SAMSUNG_ONEPLUS_OSC_113MHZ ? 113000 : 90250;
	ctx = oplus_active_ctx;
	if (!ctx)
		return 0;
	if (ctx->s6e3fc2x01)
		return -EOPNOTSUPP;

	guard(mutex)(&ctx->io_lock);
	ctx->oscillator = osc;
	if (ctx->prepared) {
		const u8 osc_cfg[] = {
			0xc5, osc == SAMSUNG_ONEPLUS_OSC_113MHZ ? 0x08 : 0x09,
			0x10, 0xb4, 0x24, 0xfb,
		};
		const struct samsung_oneplus_dsc_cmd cmds[] = {
			DSC_DCS_LONG(0, 0xf0, 0x5a, 0x5a),
			DSC_DCS_LONG(0, 0xfc, 0x5a, 0x5a),
			DSC_SHORT(0, 0xb0, 0x1e),
			{ MIPI_DSI_DCS_LONG_WRITE, 0, sizeof(osc_cfg), osc_cfg },
			DSC_DCS_LONG(0, 0xf0, 0xa5, 0xa5),
			DSC_DCS_LONG(0, 0xfc, 0xa5, 0xa5),
		};

		ret = samsung_oneplus_dsc_send_cmd_set(ctx, cmds, ARRAY_SIZE(cmds), 0);
	}
	return ret;
}

static int oplus_read_panel_id(struct oplus_panel_id *id)
{
	struct samsung_oneplus_dsc *ctx;
	u8 data[3];
	int ret;

	guard(mutex)(&oplus_display_lock);
	ctx = oplus_active_ctx;
	if (!ctx)
		return -ENODEV;

	guard(mutex)(&ctx->io_lock);
	if (!ctx->prepared || READ_ONCE(ctx->power_state) != MSM_DPU_PANEL_ON)
		return -EINVAL;

	for (unsigned int i = 0; i < ARRAY_SIZE(data); i++) {
		ret = samsung_oneplus_read_hs(ctx->dsi, 0xda + i, &data[i], 1);
		if (ret)
			return ret;
	}

	id->da = data[0];
	id->db = data[1];
	id->dc = data[2];
	return 0;
}

static long oplus_display_ioctl(struct file *filp, unsigned int cmd,
				unsigned long arg)
{
	void __user *uarg = (void __user *)arg;
	u32 val = 0;
	int ret = 0;

	if (_IOC_TYPE(cmd) != OPLUS_PANEL_IOCTL_BASE)
		return -ENOTTY;

	switch (_IOC_NR(cmd)) {
	case OPLUS_PANEL_NR_SET_POWER: {
		struct oplus_panel_vol_set vol;

		if (copy_from_user(&vol, uarg, sizeof(vol)))
			return -EFAULT;
		if (vol.panel_id >= ARRAY_SIZE(oplus_state.panel_vol))
			return -EINVAL;
		guard(mutex)(&oplus_display_lock);
		oplus_state.panel_vol[vol.panel_id] = vol.panel_vol;
		return 0;
	}
	case OPLUS_PANEL_NR_GET_POWER: {
		struct oplus_panel_vol_get vol;

		if (copy_from_user(&vol, uarg, sizeof(vol)))
			return -EFAULT;
		if (vol.panel_id >= ARRAY_SIZE(oplus_state.panel_vol))
			return -EINVAL;
		scoped_guard(mutex, &oplus_display_lock) {
			vol.panel_cur = oplus_state.panel_vol[vol.panel_id];
			vol.panel_min = vol.panel_cur;
			vol.panel_max = vol.panel_cur;
		}
		return copy_to_user(uarg, &vol, sizeof(vol)) ? -EFAULT : 0;
	}
	case OPLUS_PANEL_NR_SET_SEED:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		return oplus_apply_seed(val);
	case OPLUS_PANEL_NR_GET_SEED:
		scoped_guard(mutex, &oplus_display_lock)
			val = oplus_state.seed;
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_GET_PANELID: {
		struct oplus_panel_id pid;

		ret = oplus_read_panel_id(&pid);
		if (ret)
			return ret;

		return copy_to_user(uarg, &pid, sizeof(pid)) ? -EFAULT : 0;
	}
	case OPLUS_PANEL_NR_SET_FFL:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		scoped_guard(mutex, &oplus_display_lock)
			oplus_state.ffl = val;
		return 0;
	case OPLUS_PANEL_NR_GET_FFL:
		scoped_guard(mutex, &oplus_display_lock)
			val = oplus_state.ffl;
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_SET_AOD:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		return oplus_apply_aod(val);
	case OPLUS_PANEL_NR_GET_AOD:
		scoped_guard(mutex, &oplus_display_lock)
			val = oplus_active_ctx ?
			      (u32)READ_ONCE(oplus_active_ctx->aod_requested_mode) :
			      oplus_state.aod;
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_SET_MAX_BRIGHTNESS:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		scoped_guard(mutex, &oplus_display_lock)
			oplus_state.max_brightness = clamp_t(u32, val, 1,
							     SAMSUNG_ONEPLUS_MAX_BRIGHTNESS);
		return 0;
	case OPLUS_PANEL_NR_GET_MAX_BRIGHTNESS:
		scoped_guard(mutex, &oplus_display_lock)
			val = oplus_state.max_brightness;
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_GET_PANELINFO: {
		struct oplus_panel_info info = {};

		scoped_guard(mutex, &oplus_display_lock) {
			if (!oplus_active_ctx)
				return -ENODEV;

			strscpy(info.version, oplus_active_ctx->s6e3fc2x01 ?
				"S6E3FC2" : "S6E3HC2");
		}
		strscpy(info.manufacture, "samsung");
		return copy_to_user(uarg, &info, sizeof(info)) ? -EFAULT : 0;
	}
	case OPLUS_PANEL_NR_GET_CCD:
		val = 0;
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_GET_SERIAL_NUMBER: {
		struct oplus_panel_serial_number sn = {};

		scoped_guard(mutex, &oplus_display_lock) {
			if (oplus_active_ctx) {
				guard(mutex)(&oplus_active_ctx->io_lock);
				samsung_oneplus_read_serial_locked(oplus_active_ctx);
				sn.date = (u32)(oplus_active_ctx->serial_number >> 16);
				sn.precise_time = (u32)(oplus_active_ctx->serial_number & 0xffff);
			}
		}
		return copy_to_user(uarg, &sn, sizeof(sn)) ? -EFAULT : 0;
	}
	case OPLUS_PANEL_NR_SET_HBM:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		return oplus_apply_hbm(val);
	case OPLUS_PANEL_NR_GET_HBM:
		val = oplus_read_hbm();
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_SET_DIM_ALPHA:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		scoped_guard(mutex, &oplus_display_lock) {
			oplus_state.dim_alpha = min_t(u32, val, U8_MAX);
			if (oplus_active_ctx)
				WRITE_ONCE(oplus_active_ctx->dim_alpha_override,
					   oplus_state.dim_alpha);
		}
		return 0;
	case OPLUS_PANEL_NR_GET_DIM_ALPHA:
		scoped_guard(mutex, &oplus_display_lock) {
			if (oplus_active_ctx) {
				guard(mutex)(&oplus_active_ctx->io_lock);
				val = samsung_oneplus_effective_alpha(oplus_active_ctx);
			} else {
				val = oplus_state.dim_alpha;
			}
		}
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_SET_DIM_DC_ALPHA:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		scoped_guard(mutex, &oplus_display_lock)
			oplus_state.dim_dc_alpha = min_t(u32, val, U8_MAX);
		return 0;
	case OPLUS_PANEL_NR_GET_DIM_DC_ALPHA:
		scoped_guard(mutex, &oplus_display_lock)
			val = oplus_state.dim_dc_alpha;
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_SET_POWER_STATUS:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		scoped_guard(mutex, &oplus_display_lock)
			oplus_state.power_status = val;
		return 0;
	case OPLUS_PANEL_NR_GET_POWER_STATUS:
		scoped_guard(mutex, &oplus_display_lock)
			val = oplus_active_ctx ?
			      READ_ONCE(oplus_active_ctx->power_state) :
			      oplus_state.power_status;
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_SET_CLOSEBL_FLAG:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		scoped_guard(mutex, &oplus_display_lock)
			oplus_state.closebl_flag = !!val;
		return 0;
	case OPLUS_PANEL_NR_GET_CLOSEBL_FLAG:
		scoped_guard(mutex, &oplus_display_lock)
			val = oplus_state.closebl_flag;
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_SET_DIMLAYER_HBM:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		return oplus_apply_dimlayer_hbm(val);
	case OPLUS_PANEL_NR_GET_DIMLAYER_HBM:
		scoped_guard(mutex, &oplus_display_lock)
			val = oplus_state.dimlayer_hbm;
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_SET_DIMLAYER_BL_EN:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		return oplus_apply_dimlayer_bl_en(val);
	case OPLUS_PANEL_NR_GET_DIMLAYER_BL_EN:
		val = oplus_read_dimlayer_bl_en();
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_SET_FP_PRESS:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		return oplus_apply_fp_press(val);
	case OPLUS_PANEL_NR_GET_OPLUS_BRIGHTNESS:
	case OPLUS_PANEL_NR_GET_OPLUS_BRIGHTNESS_ALT:
		scoped_guard(mutex, &oplus_display_lock)
			val = oplus_active_ctx ?
			      READ_ONCE(oplus_active_ctx->brightness) : 200;
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_SET_CABC_STATUS:
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		return oplus_apply_cabc(val);
	case OPLUS_PANEL_NR_GET_CABC_STATUS:
		scoped_guard(mutex, &oplus_display_lock)
			val = oplus_active_ctx ?
			      READ_ONCE(oplus_active_ctx->acl_mode) :
			      oplus_state.cabc_status;
		return copy_to_user(uarg, &val, sizeof(val)) ? -EFAULT : 0;
	case OPLUS_PANEL_NR_SET_PWM_TURBO:
	case OPLUS_PANEL_NR_GET_PWM_TURBO:
	case OPLUS_PANEL_NR_SET_PWM_PULSE:
	case OPLUS_PANEL_NR_GET_PWM_PULSE:
		return -ENOTTY;
	default:
		ret = -ENOTTY;
		break;
	}

	return ret;
}

static const struct file_operations oplus_display_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = oplus_display_ioctl,
	.compat_ioctl = oplus_display_ioctl,
};

static struct miscdevice oplus_display_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "oplus_display",
	.fops = &oplus_display_fops,
	.mode = 0660,
};

static ssize_t oplus_hbm_show(struct kobject *kobj, struct kobj_attribute *attr,
			      char *buf)
{
	return sysfs_emit(buf, "%u\n", oplus_read_hbm());
}

static ssize_t oplus_hbm_store(struct kobject *kobj, struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	ret = oplus_apply_hbm(val);
	return ret ?: count;
}

static ssize_t oplus_seed_show(struct kobject *kobj, struct kobj_attribute *attr,
			       char *buf)
{
	guard(mutex)(&oplus_display_lock);
	return sysfs_emit(buf, "%u\n", oplus_state.seed);
}

static ssize_t oplus_seed_store(struct kobject *kobj, struct kobj_attribute *attr,
				const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	ret = oplus_apply_seed(val);
	return ret ?: count;
}

static ssize_t oplus_panel_serial_number_show(struct kobject *kobj,
					      struct kobj_attribute *attr,
					      char *buf)
{
	u64 sn = 0;

	scoped_guard(mutex, &oplus_display_lock) {
		if (oplus_active_ctx) {
			guard(mutex)(&oplus_active_ctx->io_lock);
			samsung_oneplus_read_serial_locked(oplus_active_ctx);
			sn = oplus_active_ctx->serial_number;
		}
	}
	return sysfs_emit(buf, "Get panel serial number: %016llX\n", sn);
}

static ssize_t oplus_dimlayer_bl_en_show(struct kobject *kobj,
					 struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", oplus_read_dimlayer_bl_en());
}

static ssize_t oplus_dimlayer_bl_en_store(struct kobject *kobj,
					  struct kobj_attribute *attr,
					  const char *buf, size_t count)
{
	u32 val;
	bool enable;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret) {
		ret = kstrtobool(buf, &enable);
		if (ret)
			return ret;
		val = enable ? SAMSUNG_ONEPLUS_DC_MODE_HYBRID :
			       SAMSUNG_ONEPLUS_DC_MODE_OFF;
	}
	ret = oplus_apply_dimlayer_bl_en(val);
	return ret ?: count;
}

static ssize_t oplus_dimlayer_hbm_show(struct kobject *kobj,
				       struct kobj_attribute *attr, char *buf)
{
	guard(mutex)(&oplus_display_lock);
	return sysfs_emit(buf, "%u\n", oplus_state.dimlayer_hbm);
}

static ssize_t oplus_dimlayer_hbm_store(struct kobject *kobj,
					struct kobj_attribute *attr,
					const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	ret = oplus_apply_dimlayer_hbm(val);
	return ret ?: count;
}

static ssize_t oplus_dimlayer_set_bl_show(struct kobject *kobj,
					  struct kobj_attribute *attr, char *buf)
{
	guard(mutex)(&oplus_display_lock);
	return sysfs_emit(buf, "%u\n", oplus_state.dimlayer_set_bl);
}

static ssize_t oplus_dimlayer_set_bl_store(struct kobject *kobj,
					   struct kobj_attribute *attr,
					   const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	guard(mutex)(&oplus_display_lock);
	oplus_state.dimlayer_set_bl = min_t(u32, val, SAMSUNG_ONEPLUS_MAX_BRIGHTNESS);
	return count;
}

static ssize_t oplus_dim_alpha_show(struct kobject *kobj,
				    struct kobj_attribute *attr, char *buf)
{
	u32 alpha;

	scoped_guard(mutex, &oplus_display_lock) {
		if (oplus_active_ctx) {
			guard(mutex)(&oplus_active_ctx->io_lock);
			alpha = samsung_oneplus_effective_alpha(oplus_active_ctx);
		} else {
			alpha = oplus_state.dim_alpha;
		}
	}
	return sysfs_emit(buf, "%u\n", alpha);
}

static ssize_t oplus_dim_alpha_store(struct kobject *kobj,
				     struct kobj_attribute *attr,
				     const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	if (val > U8_MAX)
		return -EINVAL;
	guard(mutex)(&oplus_display_lock);
	oplus_state.dim_alpha = val;
	if (oplus_active_ctx)
		WRITE_ONCE(oplus_active_ctx->dim_alpha_override, val);
	return count;
}

static ssize_t oplus_dim_dc_alpha_show(struct kobject *kobj,
				       struct kobj_attribute *attr, char *buf)
{
	guard(mutex)(&oplus_display_lock);
	return sysfs_emit(buf, "%u\n", oplus_state.dim_dc_alpha);
}

static ssize_t oplus_dim_dc_alpha_store(struct kobject *kobj,
					struct kobj_attribute *attr,
					const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	if (val > U8_MAX)
		return -EINVAL;
	guard(mutex)(&oplus_display_lock);
	oplus_state.dim_dc_alpha = val;
	return count;
}

static ssize_t oplus_notify_fppress_show(struct kobject *kobj,
					 struct kobj_attribute *attr, char *buf)
{
	guard(mutex)(&oplus_display_lock);
	return sysfs_emit(buf, "%u\n", oplus_state.fp_press);
}

static ssize_t oplus_notify_fppress_store(struct kobject *kobj,
					  struct kobj_attribute *attr,
					  const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	ret = oplus_apply_fp_press(val);
	return ret ?: count;
}

static ssize_t oplus_notify_panel_blank_show(struct kobject *kobj,
					     struct kobj_attribute *attr,
					     char *buf)
{
	guard(mutex)(&oplus_display_lock);
	return sysfs_emit(buf, "%u\n", oplus_state.panel_blank);
}

static ssize_t oplus_notify_panel_blank_store(struct kobject *kobj,
					      struct kobj_attribute *attr,
					      const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	guard(mutex)(&oplus_display_lock);
	oplus_state.panel_blank = val;
	return count;
}

static ssize_t oplus_aod_show(struct kobject *kobj, struct kobj_attribute *attr,
			      char *buf)
{
	guard(mutex)(&oplus_display_lock);
	return sysfs_emit(buf, "%u\n",
			  oplus_active_ctx ?
			  (u32)READ_ONCE(oplus_active_ctx->aod_requested_mode) :
			  oplus_state.aod);
}

static ssize_t oplus_aod_store(struct kobject *kobj, struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	ret = oplus_apply_aod(val);
	return ret ?: count;
}

static ssize_t oplus_aod_light_mode_set_show(struct kobject *kobj,
					     struct kobj_attribute *attr,
					     char *buf)
{
	guard(mutex)(&oplus_display_lock);
	return sysfs_emit(buf, "%u\n", oplus_state.aod_light_mode);
}

static ssize_t oplus_aod_light_mode_set_store(struct kobject *kobj,
					      struct kobj_attribute *attr,
					      const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	guard(mutex)(&oplus_display_lock);
	oplus_state.aod_light_mode = val;
	return count;
}

static ssize_t oplus_power_status_show(struct kobject *kobj,
				       struct kobj_attribute *attr, char *buf)
{
	guard(mutex)(&oplus_display_lock);
	return sysfs_emit(buf, "%u\n",
			  oplus_active_ctx ?
			  READ_ONCE(oplus_active_ctx->power_state) :
			  oplus_state.power_status);
}

static ssize_t oplus_power_status_store(struct kobject *kobj,
					struct kobj_attribute *attr,
					const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	guard(mutex)(&oplus_display_lock);
	oplus_state.power_status = val;
	return count;
}

static ssize_t oplus_max_brightness_show(struct kobject *kobj,
					 struct kobj_attribute *attr, char *buf)
{
	guard(mutex)(&oplus_display_lock);
	return sysfs_emit(buf, "%u\n", oplus_state.max_brightness);
}

static ssize_t oplus_max_brightness_store(struct kobject *kobj,
					  struct kobj_attribute *attr,
					  const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	guard(mutex)(&oplus_display_lock);
	oplus_state.max_brightness = clamp_t(u32, val, 1,
					     SAMSUNG_ONEPLUS_MAX_BRIGHTNESS);
	return count;
}

static ssize_t oplus_ffl_set_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	guard(mutex)(&oplus_display_lock);
	return sysfs_emit(buf, "%u\n", oplus_state.ffl);
}

static ssize_t oplus_ffl_set_store(struct kobject *kobj,
				   struct kobj_attribute *attr,
				   const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	guard(mutex)(&oplus_display_lock);
	oplus_state.ffl = val;
	return count;
}

static ssize_t oplus_osc_clock_show(struct kobject *kobj,
				    struct kobj_attribute *attr, char *buf)
{
	guard(mutex)(&oplus_display_lock);
	return sysfs_emit(buf, "%u\n", oplus_state.osc_clock);
}

static ssize_t oplus_osc_clock_store(struct kobject *kobj,
				     struct kobj_attribute *attr,
				     const char *buf, size_t count)
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	ret = oplus_apply_osc_clock(val);
	return ret ?: count;
}

static ssize_t oplus_fp_state_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	unsigned long flags;
	int x, y, down;

	spin_lock_irqsave(&oplus_fp_state_lock, flags);
	x = oplus_fp_x;
	y = oplus_fp_y;
	down = oplus_fp_touch_state;
	spin_unlock_irqrestore(&oplus_fp_state_lock, flags);

	return sysfs_emit(buf, "%d,%d,%d\n", x, y, down);
}

static struct kobj_attribute oplus_attr_hbm =
	__ATTR(hbm, 0664, oplus_hbm_show, oplus_hbm_store);
static struct kobj_attribute oplus_attr_seed =
	__ATTR(seed, 0664, oplus_seed_show, oplus_seed_store);
static struct kobj_attribute oplus_attr_serial =
	__ATTR(panel_serial_number, 0444, oplus_panel_serial_number_show, NULL);
static struct kobj_attribute oplus_attr_dimlayer_bl_en =
	__ATTR(dimlayer_bl_en, 0664, oplus_dimlayer_bl_en_show,
	       oplus_dimlayer_bl_en_store);
static struct kobj_attribute oplus_attr_dimlayer_hbm =
	__ATTR(dimlayer_hbm, 0664, oplus_dimlayer_hbm_show,
	       oplus_dimlayer_hbm_store);
static struct kobj_attribute oplus_attr_dimlayer_set_bl =
	__ATTR(dimlayer_set_bl, 0664, oplus_dimlayer_set_bl_show,
	       oplus_dimlayer_set_bl_store);
static struct kobj_attribute oplus_attr_dim_alpha =
	__ATTR(dim_alpha, 0664, oplus_dim_alpha_show, oplus_dim_alpha_store);
static struct kobj_attribute oplus_attr_dim_dc_alpha =
	__ATTR(dim_dc_alpha, 0664, oplus_dim_dc_alpha_show,
	       oplus_dim_dc_alpha_store);
static struct kobj_attribute oplus_attr_notify_fppress =
	__ATTR(notify_fppress, 0664, oplus_notify_fppress_show,
	       oplus_notify_fppress_store);
static struct kobj_attribute oplus_attr_notify_panel_blank =
	__ATTR(notify_panel_blank, 0664, oplus_notify_panel_blank_show,
	       oplus_notify_panel_blank_store);
static struct kobj_attribute oplus_attr_aod =
	__ATTR(aod, 0664, oplus_aod_show, oplus_aod_store);
static struct kobj_attribute oplus_attr_aod_light_mode =
	__ATTR(aod_light_mode_set, 0664, oplus_aod_light_mode_set_show,
	       oplus_aod_light_mode_set_store);
static struct kobj_attribute oplus_attr_power_status =
	__ATTR(power_status, 0664, oplus_power_status_show,
	       oplus_power_status_store);
static struct kobj_attribute oplus_attr_max_brightness =
	__ATTR(max_brightness, 0664, oplus_max_brightness_show,
	       oplus_max_brightness_store);
static struct kobj_attribute oplus_attr_ffl_set =
	__ATTR(ffl_set, 0664, oplus_ffl_set_show, oplus_ffl_set_store);
static struct kobj_attribute oplus_attr_osc_clock =
	__ATTR(osc_clock, 0664, oplus_osc_clock_show, oplus_osc_clock_store);
static struct kobj_attribute oplus_attr_dynamic_osc_clock =
	__ATTR(dynamic_osc_clock, 0664, oplus_osc_clock_show,
	       oplus_osc_clock_store);
static struct kobj_attribute oplus_attr_fp_state =
	__ATTR(fp_state, 0444, oplus_fp_state_show, NULL);

static struct attribute *oplus_display_attrs[] = {
	&oplus_attr_hbm.attr,
	&oplus_attr_seed.attr,
	&oplus_attr_serial.attr,
	&oplus_attr_dimlayer_bl_en.attr,
	&oplus_attr_dimlayer_hbm.attr,
	&oplus_attr_dimlayer_set_bl.attr,
	&oplus_attr_dim_alpha.attr,
	&oplus_attr_dim_dc_alpha.attr,
	&oplus_attr_notify_fppress.attr,
	&oplus_attr_notify_panel_blank.attr,
	&oplus_attr_aod.attr,
	&oplus_attr_aod_light_mode.attr,
	&oplus_attr_power_status.attr,
	&oplus_attr_max_brightness.attr,
	&oplus_attr_ffl_set.attr,
	&oplus_attr_osc_clock.attr,
	&oplus_attr_dynamic_osc_clock.attr,
	&oplus_attr_fp_state.attr,
	NULL,
};

static const struct attribute_group oplus_display_attr_group = {
	.attrs = oplus_display_attrs,
};

static int __init oplus_display_bridge_init(void)
{
	int ret;

	ret = misc_register(&oplus_display_misc);
	if (ret)
		return ret;

	oplus_display_kobj = kobject_create_and_add("oplus_display", kernel_kobj);
	if (!oplus_display_kobj) {
		misc_deregister(&oplus_display_misc);
		return -ENOMEM;
	}

	ret = sysfs_create_group(oplus_display_kobj, &oplus_display_attr_group);
	if (ret) {
		kobject_put(oplus_display_kobj);
		oplus_display_kobj = NULL;
		misc_deregister(&oplus_display_misc);
		return ret;
	}

	return 0;
}

static void oplus_display_bridge_exit(void)
{
	if (oplus_display_kobj) {
		sysfs_remove_group(oplus_display_kobj, &oplus_display_attr_group);
		kobject_put(oplus_display_kobj);
		oplus_display_kobj = NULL;
	}
	misc_deregister(&oplus_display_misc);
}

static void s6e3fc2x01_init_attrs(struct samsung_oneplus_dsc *ctx)
{
	struct attribute *attrs[] = {
		&ctx->hbm_attr.attr,
		&ctx->hbm_brightness_attr.attr,
		&ctx->aod_attr.attr,
		&ctx->notify_aod_attr.attr,
		&ctx->dither_en_attr.attr,
		&ctx->dim_alpha_attr.attr,
		&ctx->force_screenfp_attr.attr,
		&ctx->auth_status_attr.attr,
		&ctx->power_status_attr.attr,
		&ctx->serial_number_attr.attr,
		&ctx->serial_number_at_attr.attr,
		&ctx->aod_disable_attr.attr,
		&ctx->fp_hbm_attr.attr,
		&ctx->dp_en_attr.attr,
	};

	ctx->fixed_attrs = ARRAY_SIZE(attrs);
	memset(ctx->connector_attrs, 0, sizeof(ctx->connector_attrs));
	memcpy(ctx->connector_attrs, attrs, sizeof(attrs));
}

static int samsung_oneplus_dsc_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	enum samsung_oneplus_seed_mode mode;
	struct samsung_oneplus_dsc *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct samsung_oneplus_dsc, panel,
				   &samsung_oneplus_dsc_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev,
					    ARRAY_SIZE(samsung_oneplus_dsc_supplies),
					    samsung_oneplus_dsc_supplies,
					    &ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	ctx->s6e3fc2x01 = of_device_is_compatible(dev->of_node, "samsung,s6e3fc2x01-oneplus-7");
	samsung_oneplus_init_dc_lut(ctx, dev);
	mutex_init(&ctx->io_lock);
	mutex_init(&ctx->sysfs_lock);
	mutex_init(&ctx->dc_request_lock);
	mutex_init(&ctx->fp_request_lock);
	ctx->loading_effect = true;
	ctx->loading_effect_attr = (struct device_attribute)
		__ATTR_RW(native_display_loading_effect_mode);
	sysfs_attr_init(&ctx->loading_effect_attr.attr);
	ctx->hbm_attr = (struct device_attribute)__ATTR_RW(hbm);
	sysfs_attr_init(&ctx->hbm_attr.attr);
	ctx->hbm_brightness_attr = (struct device_attribute)__ATTR_RW(hbm_brightness);
	sysfs_attr_init(&ctx->hbm_brightness_attr.attr);
	ctx->connector_attrs[0] = &ctx->loading_effect_attr.attr;
	ctx->connector_attrs[1] = &ctx->hbm_attr.attr;
	ctx->connector_attrs[2] = &ctx->hbm_brightness_attr.attr;
	for (mode = SAMSUNG_ONEPLUS_SEED_SRGB; mode < SAMSUNG_ONEPLUS_SEED_COUNT;
	     mode++) {
		struct samsung_oneplus_seed_attr *seed = &ctx->seed_attrs[mode - 1];

		seed->ctx = ctx;
		seed->mode = mode;
		seed->attr = (struct device_attribute){
			.attr = {
				.name = samsung_oneplus_seeds[mode].name,
				.mode = 0644,
			},
			.show = seed_show,
			.store = seed_store,
		};
		sysfs_attr_init(&seed->attr.attr);
		ctx->connector_attrs[mode + 2] = &seed->attr.attr;
	}
	ctx->aod_attr = (struct device_attribute)__ATTR_RW(aod);
	sysfs_attr_init(&ctx->aod_attr.attr);
	ctx->notify_aod_attr = (struct device_attribute)__ATTR_RW(notify_aod);
	sysfs_attr_init(&ctx->notify_aod_attr.attr);
	ctx->dither_en_attr = (struct device_attribute)__ATTR_RW(dither_en);
	sysfs_attr_init(&ctx->dither_en_attr.attr);
	ctx->acl_attr = (struct device_attribute)__ATTR_RW(acl);
	sysfs_attr_init(&ctx->acl_attr.attr);
	ctx->dim_alpha_attr = (struct device_attribute)__ATTR_RW(dim_alpha);
	sysfs_attr_init(&ctx->dim_alpha_attr.attr);
	ctx->force_screenfp_attr = (struct device_attribute)__ATTR_RW(force_screenfp);
	sysfs_attr_init(&ctx->force_screenfp_attr.attr);
	ctx->auth_status_attr = (struct device_attribute)__ATTR_RW(auth_status);
	sysfs_attr_init(&ctx->auth_status_attr.attr);
	ctx->power_status_attr = (struct device_attribute)__ATTR_RW(power_status);
	sysfs_attr_init(&ctx->power_status_attr.attr);
	ctx->serial_number_attr = (struct device_attribute)__ATTR_RO(panel_serial_number);
	sysfs_attr_init(&ctx->serial_number_attr.attr);
	ctx->serial_number_at_attr = (struct device_attribute)__ATTR_RO(panel_serial_number_AT);
	sysfs_attr_init(&ctx->serial_number_at_attr.attr);
	ctx->night_mode_attr = (struct device_attribute)__ATTR_RW(night_mode);
	sysfs_attr_init(&ctx->night_mode_attr.attr);
	ctx->dci_p3_attr = (struct device_attribute)__ATTR_RW(DCI_P3);
	sysfs_attr_init(&ctx->dci_p3_attr.attr);
	ctx->aod_disable_attr = (struct device_attribute)__ATTR_RW(aod_disable);
	sysfs_attr_init(&ctx->aod_disable_attr.attr);
	ctx->fp_hbm_attr = (struct device_attribute)__ATTR_RW(op_friginer_print_hbm);
	sysfs_attr_init(&ctx->fp_hbm_attr.attr);
	ctx->srgb_attr = (struct device_attribute)__ATTR_RW(SRGB);
	sysfs_attr_init(&ctx->srgb_attr.attr);
	ctx->adaption_mode_attr = (struct device_attribute)__ATTR_RW(adaption_mode);
	sysfs_attr_init(&ctx->adaption_mode_attr.attr);
	ctx->dimming_speed_attr = (struct device_attribute)__ATTR_RW(dimming_speed);
	sysfs_attr_init(&ctx->dimming_speed_attr.attr);
	ctx->dsi_seed_command_attr = (struct device_attribute)__ATTR_RW(dsi_seed_command);
	sysfs_attr_init(&ctx->dsi_seed_command_attr.attr);
	ctx->oneplus_mode_attr = (struct device_attribute)__ATTR_RW(oneplus_mode);
	sysfs_attr_init(&ctx->oneplus_mode_attr.attr);
	ctx->dp_en_attr = (struct device_attribute)__ATTR_RW(dp_en);
	sysfs_attr_init(&ctx->dp_en_attr.attr);
	ctx->osc_attr = (struct device_attribute)__ATTR_RW(osc);
	sysfs_attr_init(&ctx->osc_attr.attr);
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 2] = &ctx->aod_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 3] = &ctx->notify_aod_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 4] = &ctx->dither_en_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 5] = &ctx->acl_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 6] = &ctx->dim_alpha_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 7] = &ctx->force_screenfp_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 8] = &ctx->auth_status_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 9] = &ctx->power_status_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 10] = &ctx->serial_number_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 11] = &ctx->serial_number_at_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 12] = &ctx->night_mode_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 13] = &ctx->dci_p3_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 14] = &ctx->aod_disable_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 15] = &ctx->fp_hbm_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 16] = &ctx->srgb_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 17] = &ctx->adaption_mode_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 18] = &ctx->dimming_speed_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 19] = &ctx->dsi_seed_command_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 20] = &ctx->oneplus_mode_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 21] = &ctx->dp_en_attr.attr;
	ctx->connector_attrs[SAMSUNG_ONEPLUS_SEED_COUNT + 22] = &ctx->osc_attr.attr;
	ctx->notify_dim_attr = (struct device_attribute)__ATTR_RW(notify_dim);
	ctx->notify_fppress_attr = (struct device_attribute)__ATTR_RW(notify_fppress);
	sysfs_attr_init(&ctx->notify_dim_attr.attr);
	sysfs_attr_init(&ctx->notify_fppress_attr.attr);
	ctx->dimlayer_bl_en_attr = (struct device_attribute)__ATTR_RW(dimlayer_bl_en);
	sysfs_attr_init(&ctx->dimlayer_bl_en_attr.attr);
	ctx->dc_floor_dbv_attr = (struct device_attribute)__ATTR_RW(dc_floor_dbv);
	sysfs_attr_init(&ctx->dc_floor_dbv_attr.attr);
	ctx->fixed_attrs = SAMSUNG_ONEPLUS_FIXED_ATTR_COUNT;
	if (ctx->s6e3fc2x01)
		s6e3fc2x01_init_attrs(ctx);
	ctx->connector_group.attrs = ctx->connector_attrs;
	ctx->control_display = 0x20;
	ctx->power_state = MSM_DPU_PANEL_ON;
	ctx->legacy_power = SAMSUNG_ONEPLUS_POWER_ON;
	ctx->dynamic_dsi_clock = ctx->s6e3fc2x01 ? S6E3FC2X01_DSI_CLK_HZ : S6E3HC2_DSI_CLK_HZ;
	memcpy(ctx->seed_command_matrix, samsung_oneplus_default_seed_matrix,
	       sizeof(ctx->seed_command_matrix));

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_FOD)) {
		ret = devm_work_autocancel(dev, &ctx->fp_restore_work,
					   samsung_oneplus_fp_restore_work);
		if (ret)
			return ret;
		ret = devm_work_autocancel(dev, &ctx->optical_withdraw_work,
					   samsung_oneplus_fingerprint_withdraw_work);
		if (ret)
			return ret;
	}

	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_DC_DIMMING)) {
		ret = devm_delayed_work_autocancel(dev, &ctx->dc_update_work,
						   samsung_oneplus_dc_update_work);
		if (ret)
			return ret;
	}

	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_GAMMA)) {
		enum oem_boot_mode boot_mode = get_boot_mode();

		INIT_DELAYED_WORK(&ctx->gamma_work, samsung_oneplus_gamma_capture);
		if (ctx->s6e3fc2x01 || !oneplus_sm8150_machine() ||
		    boot_mode == MSM_BOOT_MODE__FACTORY ||
		    boot_mode == MSM_BOOT_MODE__RF || boot_mode == MSM_BOOT_MODE__WLAN)
			ctx->gamma_state = SAMSUNG_ONEPLUS_GAMMA_UNAVAILABLE;
	}

	ctx->panel.backlight = samsung_oneplus_dsc_create_backlight(ctx);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	if (ctx->s6e3fc2x01) {
		samsung_oneplus_publish_vrefresh(ctx, 60);
	} else {
		dsi->mode_flags |= MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;
		/* Both modes use the same two-slice DSC stream. */
		ctx->dsc.dsc_version_major = 1;
		ctx->dsc.dsc_version_minor = 1;
		ctx->dsc.slice_height = 65;
		ctx->dsc.slice_width = 720;
		ctx->dsc.slice_count = 2;
		ctx->dsc.bits_per_component = 8;
		ctx->dsc.bits_per_pixel = 8 << 4;
		ctx->dsc.block_pred_enable = true;
		dsi->dsc = &ctx->dsc;
	}

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret < 0)
		return ret;

	ret = devm_add_action_or_reset(dev, samsung_oneplus_dsc_drop_supply_votes, ctx);
	if (ret)
		return ret;

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");

	if (IS_ENABLED(CONFIG_DRM_PANEL_SAMSUNG_ONEPLUS_GAMMA)) {
		ret = devm_add_action_or_reset(dev, samsung_oneplus_gamma_stop, ctx);
		if (ret)
			return ret;
	}

	ret = samsung_oneplus_init_sensor_input(dev, &ctx->dc_sensor,
						"oneplus,dc_mode");
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to register DC sensor input\n");

	ret = samsung_oneplus_init_sensor_input(dev, &ctx->fps_sensor,
						"oneplus,fresh_rate");
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to register refresh sensor input\n");

	ret = samsung_oneplus_init_sensor_input(dev, &ctx->bl_sensor,
						"oneplus,brightness");
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to register brightness sensor input\n");

	samsung_oneplus_init_sensor_proc(ctx);
	ret = devm_add_action_or_reset(dev, samsung_oneplus_remove_sensor_proc, ctx);
	if (ret)
		return ret;

	if (oneplus_sm8150_machine())
		samsung_oneplus_init_dsi_clock_sysfs(ctx);

	atomic_set(&ctx->dsi_activity_pending, 1);
	INIT_DEFERRABLE_WORK(&ctx->esd_work, samsung_oneplus_esd_work);
	ret = devm_add_action_or_reset(dev, samsung_oneplus_dsc_stop_connector_attrs, ctx);
	if (ret)
		return ret;

	samsung_oneplus_dsc_adopt_boot_supplies(ctx);
	samsung_oneplus_oplus_bind(ctx);
	ret = devm_add_action_or_reset(dev, samsung_oneplus_oplus_unbind, ctx);
	if (ret)
		return ret;

	WRITE_ONCE(ctx->esd_ready, true);
	samsung_oneplus_queue_esd(ctx);
	samsung_oneplus_bl_register_cooling(ctx);
	return 0;
}

static const struct of_device_id samsung_oneplus_dsc_of_match[] = {
	{ .compatible = "samsung,oneplus-dsc" },
	{ .compatible = "samsung,s6e3fc2x01-oneplus-7" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, samsung_oneplus_dsc_of_match);

static struct mipi_dsi_driver samsung_oneplus_dsc_driver = {
	.probe = samsung_oneplus_dsc_probe,
	.driver = {
		.name = "panel-samsung-oneplus-dsc",
		.of_match_table = samsung_oneplus_dsc_of_match,
	},
};

static int __init samsung_oneplus_dsc_module_init(void)
{
	int ret;

	ret = oplus_display_bridge_init();
	if (ret)
		return ret;

	ret = mipi_dsi_driver_register(&samsung_oneplus_dsc_driver);
	if (ret)
		oplus_display_bridge_exit();
	return ret;
}
module_init(samsung_oneplus_dsc_module_init);

static void __exit samsung_oneplus_dsc_module_exit(void)
{
	mipi_dsi_driver_unregister(&samsung_oneplus_dsc_driver);
	oplus_display_bridge_exit();
}
module_exit(samsung_oneplus_dsc_module_exit);

MODULE_AUTHOR("hotdog-linux-bringup contributors");
MODULE_DESCRIPTION("OnePlus Samsung S6E3HC2 and S6E3FC2X01 AMOLED panels");
MODULE_LICENSE("GPL");
