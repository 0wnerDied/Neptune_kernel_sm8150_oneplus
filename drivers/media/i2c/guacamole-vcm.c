// SPDX-License-Identifier: GPL-2.0-only

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>

#include <media/i2c/guacamole-vcm.h>
#include <media/v4l2-async.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define GUACAMOLEB_VCM_COMPATIBLE	"oneplus,guacamoleb-imx586-vcm"
#define GUACAMOLE_AK7374_STANDBY	0x20
#define GUACAMOLE_AK7374_POSITION	0x00
#define GUACAMOLE_AK7374_POSITION_SHIFT	6
#define GUACAMOLE_LC898217XC_POSITION	0x84
#define GUACAMOLE_LC898217XC_STATUS	0xb3
#define GUACAMOLE_VCM_VAF_UV		3300000

static const struct v4l2_subdev_ops guacamole_vcm_ops = { };

enum guacamole_vcm_supply {
	GUACAMOLE_VCM_VDDIO,
	GUACAMOLE_VCM_VAF,
	GUACAMOLE_VCM_SUPPLIES,
};

struct guacamole_vcm_board {
	enum guacamole_vcm_slot slot;
	struct guacamole_vcm_profile ofilm;
	struct guacamole_vcm_profile semco;
};

static const struct guacamole_vcm_board guacamole_main_vcm = {
	.slot = GUACAMOLE_VCM_MAIN,
	.ofilm = {
		.address = 0x2d,
		.position_reg = GUACAMOLE_AK7374_POSITION,
		.position_shift = GUACAMOLE_AK7374_POSITION_SHIFT,
		.ready_reg = GUACAMOLE_AK7374_CONTROL,
		.ready_timeout_ms = 1,
	},
	.semco = {
		.address = 0x72,
		.position_reg = GUACAMOLE_LC898217XC_POSITION,
		.ready_reg = GUACAMOLE_LC898217XC_POSITION,
		.ready_timeout_ms = 5,
	},
};

static const struct guacamole_vcm_board guacamole_telephoto_vcm = {
	.slot = GUACAMOLE_VCM_TELEPHOTO,
	.ofilm = {
		.address = 0x74,
		.position_reg = GUACAMOLE_AK7374_POSITION,
		.position_shift = GUACAMOLE_AK7374_POSITION_SHIFT,
		.ready_reg = GUACAMOLE_AK7374_CONTROL,
		.ready_timeout_ms = 100,
	},
	.semco = {
		.address = 0x74,
		.position_reg = GUACAMOLE_LC898217XC_POSITION,
		.ready_reg = GUACAMOLE_LC898217XC_STATUS,
		.ready_timeout_ms = 10,
	},
};

static const struct guacamole_vcm_board guacamole_ultrawide_vcm = {
	.slot = GUACAMOLE_VCM_ULTRAWIDE,
	.ofilm = {
		.address = 0x0c,
		.position_reg = GUACAMOLE_AK7374_POSITION,
		.position_shift = GUACAMOLE_AK7374_POSITION_SHIFT,
		.ready_reg = GUACAMOLE_AK7374_CONTROL,
		.ready_timeout_ms = 100,
	},
};

struct guacamole_vcm {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct regulator_bulk_data supplies[GUACAMOLE_VCM_SUPPLIES];
	struct gpio_desc *enable_gpio;
	const struct guacamole_vcm_board *board;
	const struct guacamole_vcm_profile *active;
	struct regmap *primary;
	struct regmap *secondary;
	struct regmap *regmap;
	int hw_pos;
	bool powered;
	bool semco_only;
};

enum guacamole_vcm_slot guacamole_vcm_slot(struct v4l2_subdev *sd)
{
	const struct guacamole_vcm *vcm = container_of(sd, struct guacamole_vcm, sd);

	return sd->ops == &guacamole_vcm_ops ? vcm->board->slot : GUACAMOLE_VCM_NONE;
}

const struct guacamole_vcm_profile *guacamole_vcm_profile(struct v4l2_subdev *sd,
							 bool ofilm)
{
	struct guacamole_vcm *vcm = container_of(sd, struct guacamole_vcm, sd);

	if (vcm->semco_only && ofilm)
		return NULL;
	return ofilm || !vcm->board->semco.address ? &vcm->board->ofilm : &vcm->board->semco;
}

static int guacamole_vcm_power_off(struct guacamole_vcm *vcm)
{
	int ret, standby = 0;

	if (!vcm->powered)
		return 0;
	if (vcm->active && vcm->active->position_shift)
		standby = cci_write(vcm->regmap, CCI_REG8(GUACAMOLE_AK7374_CONTROL),
				    GUACAMOLE_AK7374_STANDBY, NULL);
	vcm->active = NULL;
	vcm->hw_pos = -1;
	ret = gpiod_set_value_cansleep(vcm->enable_gpio, 0);
	if (ret)
		return ret;
	ret = regulator_bulk_disable(ARRAY_SIZE(vcm->supplies), vcm->supplies);
	if (ret)
		return ret;
	vcm->powered = false;
	fsleep(1000);
	ret = regulator_set_voltage(vcm->supplies[GUACAMOLE_VCM_VAF].consumer, 0, INT_MAX);
	return ret ?: standby;
}

int guacamole_vcm_enable(struct v4l2_subdev *sd, const struct guacamole_vcm_profile *profile)
{
	struct guacamole_vcm *vcm = container_of(sd, struct guacamole_vcm, sd);
	struct regulator *vaf = vcm->supplies[GUACAMOLE_VCM_VAF].consumer;
	int ret, wait, cleanup;
	u64 status;

	guard(mutex)(vcm->ctrls.lock);
	if (vcm->active)
		return vcm->active == profile ? 0 : -EBUSY;
	ret = guacamole_vcm_power_off(vcm);
	if (ret)
		return ret;

	ret = regulator_set_voltage(vaf, GUACAMOLE_VCM_VAF_UV, GUACAMOLE_VCM_VAF_UV);
	if (ret)
		return ret;
	ret = regulator_bulk_enable(ARRAY_SIZE(vcm->supplies), vcm->supplies);
	if (ret) {
		cleanup = regulator_set_voltage(vaf, 0, INT_MAX);
		if (cleanup)
			dev_err(sd->dev, "failed to clear VAF voltage vote: %pe\n", ERR_PTR(cleanup));
		return ret;
	}
	vcm->powered = true;
	ret = gpiod_set_value_cansleep(vcm->enable_gpio, 1);
	if (ret)
		goto disable;
	fsleep(5000);
	vcm->regmap = vcm->semco_only || profile->address == vcm->board->ofilm.address ?
		      vcm->primary : vcm->secondary;

	/* CamX masks the entire byte and uses the comparison to check bus readiness. */
	wait = read_poll_timeout(cci_read, ret, ret != -ENXIO && ret != -EREMOTEIO,
				 1000, profile->ready_timeout_ms * 1000, false,
				 vcm->regmap, CCI_REG8(profile->ready_reg), &status, NULL);
	ret = wait ?: ret;
	if (!ret && profile->position_shift) {
		ret = cci_write(vcm->regmap, CCI_REG8(GUACAMOLE_AK7374_CONTROL),
				GUACAMOLE_AK7374_ACTIVE, NULL);
		if (!ret)
			fsleep(100);
	}
	if (!ret) {
		vcm->active = profile;
		return 0;
	}

disable:
	cleanup = guacamole_vcm_power_off(vcm);
	if (cleanup)
		dev_err(sd->dev, "failed to disable VCM supplies: %pe\n", ERR_PTR(cleanup));
	return ret;
}

int guacamole_vcm_disable(struct v4l2_subdev *sd)
{
	struct guacamole_vcm *vcm = container_of(sd, struct guacamole_vcm, sd);

	guard(mutex)(vcm->ctrls.lock);
	return guacamole_vcm_power_off(vcm);
}

static int guacamole_vcm_set_focus(struct v4l2_ctrl *ctrl)
{
	struct guacamole_vcm *vcm = container_of(ctrl->handler, struct guacamole_vcm, ctrls);
	const struct guacamole_vcm_profile *profile = vcm->active;
	int ret;

	if (!profile)
		return -EPIPE;
	if (vcm->hw_pos == ctrl->val)
		return 0;

	ret = cci_write(vcm->regmap, CCI_REG16(profile->position_reg),
			ctrl->val << profile->position_shift, NULL);
	if (!ret)
		vcm->hw_pos = ctrl->val;
	return ret;
}

static const struct v4l2_ctrl_ops guacamole_vcm_ctrl_ops = {
	.s_ctrl = guacamole_vcm_set_focus,
};

static int guacamole_vcm_registered(struct v4l2_subdev *sd)
{
	v4l2_subdev_notify(sd, GUACAMOLE_VCM_REGISTERED, NULL);
	return 0;
}

static void guacamole_vcm_unregistered(struct v4l2_subdev *sd)
{
	v4l2_subdev_notify(sd, GUACAMOLE_VCM_UNREGISTERED, NULL);
}

static const struct v4l2_subdev_internal_ops guacamole_vcm_internal_ops = {
	.registered = guacamole_vcm_registered,
	.unregistered = guacamole_vcm_unregistered,
};

static int guacamole_vcm_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct guacamole_vcm *vcm;
	struct v4l2_ctrl *focus;
	int ret;

	vcm = devm_kzalloc(dev, sizeof(*vcm), GFP_KERNEL);
	if (!vcm)
		return -ENOMEM;
	vcm->hw_pos = -1;
	vcm->board = device_get_match_data(dev);
	vcm->semco_only = of_device_is_compatible(dev_of_node(dev), GUACAMOLEB_VCM_COMPATIBLE);
	if (client->addr != (vcm->semco_only ? vcm->board->semco.address :
			     vcm->board->ofilm.address))
		return -EINVAL;

	vcm->primary = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(vcm->primary))
		return PTR_ERR(vcm->primary);
	if (vcm->board->slot == GUACAMOLE_VCM_MAIN && !vcm->semco_only) {
		struct i2c_client *alt;
		u32 addresses[2];

		ret = device_property_read_u32_array(dev, "reg", addresses, ARRAY_SIZE(addresses));
		if (ret || addresses[1] != vcm->board->semco.address)
			return -EINVAL;
		alt = devm_i2c_new_dummy_device(dev, client->adapter, addresses[1]);
		if (IS_ERR(alt))
			return PTR_ERR(alt);
		vcm->secondary = devm_cci_regmap_init_i2c(alt, 8);
		if (IS_ERR(vcm->secondary))
			return PTR_ERR(vcm->secondary);
	}

	vcm->supplies[GUACAMOLE_VCM_VDDIO].supply = "vddio";
	vcm->supplies[GUACAMOLE_VCM_VAF].supply = "vaf";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(vcm->supplies), vcm->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get VCM supplies\n");
	vcm->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(vcm->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(vcm->enable_gpio), "failed to get VCM gate\n");

	v4l2_i2c_subdev_init(&vcm->sd, client, &guacamole_vcm_ops);
	vcm->sd.internal_ops = &guacamole_vcm_internal_ops;
	vcm->sd.entity.function = MEDIA_ENT_F_LENS;
	v4l2_ctrl_handler_init(&vcm->ctrls, 1);
	focus = v4l2_ctrl_new_std(&vcm->ctrls, &guacamole_vcm_ctrl_ops,
				  V4L2_CID_FOCUS_ABSOLUTE, 0, GUACAMOLE_VCM_MAX_POSITION,
				  1, 0);
	ret = vcm->ctrls.error;
	if (ret)
		goto free_ctrls;
	focus->flags |= V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	vcm->sd.ctrl_handler = &vcm->ctrls;
	ret = media_entity_pads_init(&vcm->sd.entity, 0, NULL);
	if (ret)
		goto free_ctrls;
	ret = v4l2_async_register_subdev(&vcm->sd);
	if (!ret)
		return 0;

	media_entity_cleanup(&vcm->sd.entity);
free_ctrls:
	v4l2_ctrl_handler_free(&vcm->ctrls);
	return ret;
}

static void guacamole_vcm_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct guacamole_vcm *vcm = container_of(sd, struct guacamole_vcm, sd);
	int ret;

	v4l2_async_unregister_subdev(sd);
	ret = guacamole_vcm_disable(sd);
	if (ret)
		dev_warn(&client->dev, "failed to stop VCM: %pe\n", ERR_PTR(ret));
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&vcm->ctrls);
}

static const struct of_device_id guacamole_vcm_of_match[] = {
	{ .compatible = GUACAMOLEB_VCM_COMPATIBLE, .data = &guacamole_main_vcm },
	{ .compatible = "oneplus,guacamole-imx586-vcm", .data = &guacamole_main_vcm },
	{ .compatible = "oneplus,guacamole-s5k3m5-vcm", .data = &guacamole_telephoto_vcm },
	{ .compatible = "oneplus,guacamole-imx481-vcm", .data = &guacamole_ultrawide_vcm },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, guacamole_vcm_of_match);

static struct i2c_driver guacamole_vcm_driver = {
	.driver = {
		.name = "guacamole-vcm",
		.of_match_table = guacamole_vcm_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = guacamole_vcm_probe,
	.remove = guacamole_vcm_remove,
};
module_i2c_driver(guacamole_vcm_driver);

MODULE_DESCRIPTION("OnePlus 7 Pro camera lens voice coil actuators");
MODULE_LICENSE("GPL");
