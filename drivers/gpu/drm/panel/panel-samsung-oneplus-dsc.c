// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 hotdog-linux-bringup contributors
// Generated with linux-mdss-dsi-panel-driver-generator from vendor device tree:
//   Copyright (c) 2015-2017, The Linux Foundation. All rights reserved.

#include <linux/backlight.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/kstrtox.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

struct samsung_oneplus_dsc {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio;
	/* The active connector state supplies the mode during prepare. */
	struct drm_connector *connector;
	struct mutex io_lock; /* Serialize panel lifecycle and DSI commands. */
	struct mutex sysfs_lock; /* Protect the connector attribute's lifetime. */
	struct device_attribute loading_effect_attr;
	struct device *loading_effect_dev;
	bool shutting_down;
	bool prepared;
	bool loading_effect;
	bool loading_effect_applied;
	bool loading_effect_requested;
};

static const struct regulator_bulk_data samsung_oneplus_dsc_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "avdd" },
};

static inline
struct samsung_oneplus_dsc *to_samsung_oneplus_dsc(struct drm_panel *panel)
{
	return container_of_const(panel, struct samsung_oneplus_dsc, panel);
}

static void samsung_oneplus_dsc_reset(struct samsung_oneplus_dsc *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(8000, 9000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
}

static u8 samsung_oneplus_dsc_control_display(struct samsung_oneplus_dsc *ctx);

static int samsung_oneplus_dsc_loading_write(struct mipi_dsi_device *dsi,
					     const u8 *payload, size_t len)
{
	struct mipi_dsi_msg msg = {
		.channel = dsi->channel,
		.type = MIPI_DSI_GENERIC_LONG_WRITE,
		.flags = MIPI_DSI_MSG_USE_LPM,
		.tx_buf = payload,
		.tx_len = len,
	};
	ssize_t ret;

	if (!dsi->host->ops || !dsi->host->ops->transfer)
		return -EOPNOTSUPP;

	/* Keep the vendor's long packet type for two-byte payloads. */
	ret = dsi->host->ops->transfer(dsi->host, &msg);
	return ret < 0 ? ret : 0;
}

static int samsung_oneplus_dsc_set_loading_effect(struct samsung_oneplus_dsc *ctx,
						  bool enable)
{
	static const u8 unlock[] = { 0xf0, 0x5a, 0x5a };
	static const u8 lock[] = { 0xf0, 0xa5, 0xa5 };
	static const u8 offset1[] = { 0xb0, 0x01 };
	static const u8 offset2[] = { 0xb0, 0x14 };
	const u8 reg1[] = { 0x95, enable ? 0x81 : 0xa1 };
	const u8 reg2[] = { 0x95, enable ? 0xff : 0x28, enable ? 0x6d : 0x28 };
	struct mipi_dsi_device *dsi = ctx->dsi;
	int ret, lock_ret;

	lockdep_assert_held(&ctx->io_lock);

	ret = samsung_oneplus_dsc_loading_write(dsi, unlock, sizeof(unlock));
	if (!ret)
		ret = samsung_oneplus_dsc_loading_write(dsi, offset1, sizeof(offset1));
	if (!ret)
		ret = samsung_oneplus_dsc_loading_write(dsi, reg1, sizeof(reg1));
	if (!ret)
		ret = samsung_oneplus_dsc_loading_write(dsi, offset2, sizeof(offset2));
	if (!ret)
		ret = samsung_oneplus_dsc_loading_write(dsi, reg2, sizeof(reg2));

	lock_ret = samsung_oneplus_dsc_loading_write(dsi, lock, sizeof(lock));
	return ret ?: lock_ret;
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

static void samsung_oneplus_dsc_remove_loading_effect(struct samsung_oneplus_dsc *ctx)
{
	if (!ctx->loading_effect_dev)
		return;

	device_remove_file(ctx->loading_effect_dev, &ctx->loading_effect_attr);
	put_device(ctx->loading_effect_dev);
	ctx->loading_effect_dev = NULL;
}

static void samsung_oneplus_dsc_stop_loading_effect(void *data)
{
	struct samsung_oneplus_dsc *ctx = data;

	guard(mutex)(&ctx->sysfs_lock);
	ctx->shutting_down = true;
	samsung_oneplus_dsc_remove_loading_effect(ctx);
}

static void samsung_oneplus_dsc_connector_attrs(struct samsung_oneplus_dsc *ctx,
						struct drm_connector *connector)
{
	int ret;

	guard(mutex)(&connector->mutex);
	guard(mutex)(&ctx->sysfs_lock);
	if (ctx->shutting_down || !connector->kdev ||
	    ctx->loading_effect_dev == connector->kdev)
		return;

	samsung_oneplus_dsc_remove_loading_effect(ctx);
	ret = device_create_file(connector->kdev, &ctx->loading_effect_attr);
	if (ret) {
		dev_warn(&ctx->dsi->dev, "failed to add loading effect attribute: %d\n",
			 ret);
		return;
	}

	ctx->loading_effect_dev = get_device(connector->kdev);
}

static int samsung_oneplus_dsc_on(struct samsung_oneplus_dsc *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u8 control_display[] = { MIPI_DCS_WRITE_CONTROL_DISPLAY,
				 samsung_oneplus_dsc_control_display(ctx) };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_compression_mode_multi(&dsi_ctx, true);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc3, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0a,
				     0x10, 0x00, 0x00, 0x89, 0x30, 0x80, 0x0c,
				     0x30, 0x05, 0xa0, 0x00, 0x41, 0x02, 0xd0,
				     0x02, 0xd0, 0x02, 0x00, 0x02, 0xc2, 0x00,
				     0x20, 0x06, 0x58, 0x00, 0x0a, 0x00, 0x0f,
				     0x01, 0xe0, 0x01, 0x2d, 0x18, 0x00, 0x10,
				     0xf0, 0x03, 0x0c, 0x20, 0x00, 0x06, 0x0b,
				     0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38, 0x46,
				     0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b,
				     0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09,
				     0x40, 0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa,
				     0x19, 0xf8, 0x1a, 0x38, 0x1a, 0x78, 0x1a,
				     0xb6, 0x2a, 0xb6, 0x2a, 0xf4, 0x2a, 0xf4,
				     0x4b, 0x34, 0x63, 0x74, 0x00);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 10000, 11000);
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
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc5,
				     0x09, 0x10, 0xb4, 0x24, 0xfb);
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

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 10000, 11000);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int samsung_oneplus_dsc_prepare(struct drm_panel *panel)
{
	struct samsung_oneplus_dsc *ctx = to_samsung_oneplus_dsc(panel);
	struct drm_dsc_picture_parameter_set pps;
	struct device *dev = &ctx->dsi->dev;
	int ret;

	guard(mutex)(&ctx->io_lock);
	ret = regulator_bulk_enable(ARRAY_SIZE(samsung_oneplus_dsc_supplies),
				    ctx->supplies);
	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators: %d\n", ret);
		return ret;
	}
	msleep(20);

	samsung_oneplus_dsc_reset(ctx);

	ret = samsung_oneplus_dsc_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		goto disable_supplies;
	}

	/* The downstream display path sends a generated PPS after panel-on. */
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	ret = mipi_dsi_picture_parameter_set(ctx->dsi, &pps);
	if (ret < 0) {
		dev_err(dev, "Failed to transmit DSC PPS: %d\n", ret);
		goto disable_supplies;
	}

	ctx->loading_effect_applied = true;
	if (ctx->loading_effect_requested) {
		ret = samsung_oneplus_dsc_set_loading_effect(ctx, ctx->loading_effect);
		ctx->loading_effect_applied = !ret;
		if (ret)
			dev_err(dev, "Failed to restore loading effect: %d\n", ret);
	}
	ctx->prepared = true;

	return 0;

disable_supplies:
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(samsung_oneplus_dsc_supplies),
			       ctx->supplies);
	return ret;
}

static int samsung_oneplus_dsc_unprepare(struct drm_panel *panel)
{
	struct samsung_oneplus_dsc *ctx = to_samsung_oneplus_dsc(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	guard(mutex)(&ctx->io_lock);
	ctx->prepared = false;
	ret = samsung_oneplus_dsc_off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to turn off panel: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(samsung_oneplus_dsc_supplies),
			       ctx->supplies);

	return 0;
}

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

static u8 samsung_oneplus_dsc_control_display(struct samsung_oneplus_dsc *ctx)
{
	struct drm_connector *connector = ctx->connector;

	/* Default to 60 Hz if the connector has no active mode. */
	if (connector && connector->state && connector->state->crtc &&
	    drm_mode_match(&connector->state->crtc->state->mode,
			   &samsung_oneplus_dsc_90hz_mode,
			   DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK))
		return 0x30;
	return 0x20;
}

static int samsung_oneplus_dsc_get_modes(struct drm_panel *panel,
					 struct drm_connector *connector)
{
	static const struct drm_display_mode * const modes[] = {
		&samsung_oneplus_dsc_60hz_mode,
		&samsung_oneplus_dsc_90hz_mode,
	};
	struct samsung_oneplus_dsc *ctx = to_samsung_oneplus_dsc(panel);
	struct drm_display_mode *mode;
	unsigned int i;

	ctx->connector = connector;
	samsung_oneplus_dsc_connector_attrs(ctx, connector);
	for (i = 0; i < ARRAY_SIZE(modes); i++) {
		mode = drm_mode_duplicate(connector->dev, modes[i]);
		if (!mode)
			break;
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

static int samsung_oneplus_dsc_bl_update_status(struct backlight_device *bl)
{
	struct samsung_oneplus_dsc *ctx = bl_get_data(bl);
	struct mipi_dsi_device *dsi = ctx->dsi;
	u16 brightness = backlight_get_brightness(bl);
	unsigned long saved_flags;
	int ret;

	guard(mutex)(&ctx->io_lock);
	if (!ctx->prepared)
		return 0;

	saved_flags = dsi->mode_flags;
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	dsi->mode_flags = saved_flags;

	return ret;
}

static const struct backlight_ops samsung_oneplus_dsc_bl_ops = {
	.update_status = samsung_oneplus_dsc_bl_update_status,
};

static struct backlight_device *
samsung_oneplus_dsc_create_backlight(struct samsung_oneplus_dsc *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 200,
		.max_brightness = 1023,
	};

	return devm_backlight_device_register(dev, "panel0-backlight", dev, ctx,
					      &samsung_oneplus_dsc_bl_ops, &props);
}

static int samsung_oneplus_dsc_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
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

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mutex_init(&ctx->io_lock);
	mutex_init(&ctx->sysfs_lock);
	ctx->loading_effect = true;
	ctx->loading_effect_attr = (struct device_attribute)
		__ATTR_RW(native_display_loading_effect_mode);
	sysfs_attr_init(&ctx->loading_effect_attr.attr);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT |
			  MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = samsung_oneplus_dsc_create_backlight(ctx);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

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

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret < 0)
		return ret;

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");

	return devm_add_action_or_reset(dev, samsung_oneplus_dsc_stop_loading_effect,
					ctx);
}

static const struct of_device_id samsung_oneplus_dsc_of_match[] = {
	{ .compatible = "samsung,oneplus-dsc" },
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
module_mipi_dsi_driver(samsung_oneplus_dsc_driver);

MODULE_AUTHOR("hotdog-linux-bringup contributors");
MODULE_DESCRIPTION("Samsung S6E3HC2 AMOLED panel driver");
MODULE_LICENSE("GPL");
