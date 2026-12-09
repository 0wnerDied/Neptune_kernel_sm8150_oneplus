// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2021-2022 Linaro Ltd.
 * Copyright (C) 2018-2020 The Linux Foundation
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_fsa4480.h>
#include <linux/usb/typec_mux.h>
#include <linux/regulator/consumer.h>

#define FSA4480_DEVICE_ID	0x00
 #define FSA4480_DEVICE_ID_VENDOR_ID	GENMASK(7, 6)
 #define FSA4480_DEVICE_ID_VERSION_ID	GENMASK(5, 3)
 #define FSA4480_DEVICE_ID_REV_ID	GENMASK(2, 0)
#define FSA4480_SWITCH_ENABLE	0x04
#define FSA4480_SWITCH_SELECT	0x05
#define FSA4480_SWITCH_STATUS1	0x07
#define FSA4480_SLOW_L		0x08
#define FSA4480_SLOW_R		0x09
#define FSA4480_SLOW_MIC	0x0a
#define FSA4480_SLOW_SENSE	0x0b
#define FSA4480_SLOW_GND	0x0c
#define FSA4480_DELAY_L_R	0x0d
#define FSA4480_DELAY_L_MIC	0x0e
#define FSA4480_DELAY_L_SENSE	0x0f
#define FSA4480_DELAY_L_AGND	0x10
#define FSA4480_FUNCTION_ENABLE	0x12
#define FSA4480_RESET		0x1e
#define FSA4480_MAX_REGISTER	0x1f

#define FSA4480_ENABLE_DEVICE	BIT(7)
#define FSA4480_ENABLE_SBU	GENMASK(6, 5)
#define FSA4480_ENABLE_USB	GENMASK(4, 3)
#define FSA4480_ENABLE_SENSE	BIT(2)
#define FSA4480_ENABLE_MIC	BIT(1)
#define FSA4480_ENABLE_AGND	BIT(0)
#define FSA4480_ENABLE_AUDIO	(FSA4480_ENABLE_DEVICE | FSA4480_ENABLE_USB | \
				 FSA4480_ENABLE_SENSE | FSA4480_ENABLE_MIC | \
				 FSA4480_ENABLE_AGND)

#define FSA4480_SEL_SBU_REVERSE	GENMASK(6, 5)
#define FSA4480_SEL_USB		GENMASK(4, 3)
#define FSA4480_SEL_SENSE	BIT(2)
#define FSA4480_SEL_MIC		BIT(1)
#define FSA4480_SEL_AGND	BIT(0)
#define FSA4480_SEL_AUDIO_SWAP	(FSA4480_SEL_SENSE | FSA4480_SEL_MIC | \
				 FSA4480_SEL_AGND)

#define FSA4480_ENABLE_AUTO_JACK_DETECT	BIT(0)

struct fsa4480 {
	struct i2c_client *client;

	/* used to serialize concurrent change requests */
	struct mutex lock;
	/* serializes audio accessory attach and detach notifications */
	struct mutex notify_lock;
	struct blocking_notifier_head audio_notifier;

	struct typec_switch_dev *sw;
	struct typec_mux_dev *mux;

	struct regmap *regmap;

	enum typec_orientation orientation;
	unsigned long mode;
	unsigned int svid;

	bool route_valid;
	bool swap_sbu_lanes;
	bool audio_attached;
};

static const struct reg_sequence fsa4480_safe_mode[] = {
	{ FSA4480_SLOW_L, 0x00 },
	{ FSA4480_SLOW_R, 0x00 },
	{ FSA4480_SLOW_MIC, 0x00 },
	{ FSA4480_SLOW_SENSE, 0x00 },
	{ FSA4480_SLOW_GND, 0x00 },
	{ FSA4480_DELAY_L_R, 0x00 },
	{ FSA4480_DELAY_L_MIC, 0x00 },
	{ FSA4480_DELAY_L_SENSE, 0x00 },
	{ FSA4480_DELAY_L_AGND, 0x09 },
	{ FSA4480_SWITCH_SELECT, FSA4480_SEL_USB },
	{ FSA4480_SWITCH_ENABLE, FSA4480_ENABLE_DEVICE | FSA4480_ENABLE_USB },
};

static const struct regmap_config fsa4480_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = FSA4480_MAX_REGISTER,
	/* Accesses only done under fsa4480->lock */
	.disable_locking = true,
};

static int fsa4480_write_switch(struct fsa4480 *fsa, unsigned int reg,
				unsigned int val)
{
	int attempt, ret;

	for (attempt = 0; attempt < 3; attempt++) {
		if (attempt)
			usleep_range(3000, 3100);

		ret = regmap_write(fsa->regmap, reg, val);
		if (!ret)
			return 0;
	}

	return ret;
}

static int fsa4480_set(struct fsa4480 *fsa, enum typec_orientation orientation,
		       unsigned long mode, unsigned int svid)
{
	bool reverse = orientation == TYPEC_ORIENTATION_REVERSE;
	u8 enable = FSA4480_ENABLE_DEVICE;
	unsigned int current_enable;
	u8 sel = 0;
	int ret;

	if (fsa->swap_sbu_lanes)
		reverse = !reverse;

	/* USB Mode */
	if (mode < TYPEC_STATE_MODAL ||
	    (!svid && (mode == TYPEC_MODE_USB2 || mode == TYPEC_MODE_USB3))) {
		enable |= FSA4480_ENABLE_USB;
		sel = FSA4480_SEL_USB;
	} else if (svid) {
		switch (mode) {
		case TYPEC_DP_STATE_C:
		case TYPEC_DP_STATE_D:
		case TYPEC_DP_STATE_E:
		case TYPEC_DP_STATE_F:
			enable |= FSA4480_ENABLE_USB | FSA4480_ENABLE_SBU;
			sel = FSA4480_SEL_USB;
			if (reverse)
				sel |= FSA4480_SEL_SBU_REVERSE;
			break;

		default:
			return -EOPNOTSUPP;
		}
	} else if (mode == TYPEC_MODE_AUDIO) {
		/* Audio Accessory Mode, setup to auto Jack Detection */
		enable |= FSA4480_ENABLE_USB | FSA4480_ENABLE_AGND;
	} else
		return -EOPNOTSUPP;

	fsa->route_valid = false;
	ret = regmap_read(fsa->regmap, FSA4480_SWITCH_ENABLE, &current_enable);
	if (ret)
		return ret;

	if (current_enable & FSA4480_ENABLE_SBU) {
		/* Disable SBU output while re-configuring the switch */
		ret = fsa4480_write_switch(fsa, FSA4480_SWITCH_ENABLE,
					   current_enable & ~FSA4480_ENABLE_SBU);
		if (ret)
			return ret;
		usleep_range(35, 1000);
	}

	ret = fsa4480_write_switch(fsa, FSA4480_SWITCH_SELECT, sel);
	if (ret)
		return ret;
	ret = fsa4480_write_switch(fsa, FSA4480_SWITCH_ENABLE, enable);
	if (ret)
		return ret;

	/* Start AUDIO JACK DETECTION to setup MIC, AGND & Sense muxes */
	if (enable & FSA4480_ENABLE_AGND) {
		ret = regmap_write(fsa->regmap, FSA4480_FUNCTION_ENABLE,
				   FSA4480_ENABLE_AUTO_JACK_DETECT);
		if (ret)
			return ret;
	}

	if (enable & FSA4480_ENABLE_SBU) {
		/* 15us to allow the SBU switch to turn on again */
		usleep_range(15, 1000);
	}

	fsa->orientation = orientation;
	fsa->mode = mode;
	fsa->svid = svid;
	fsa->route_valid = true;

	return 0;
}

static int fsa4480_switch_set(struct typec_switch_dev *sw,
			      enum typec_orientation orientation)
{
	struct fsa4480 *fsa = typec_switch_get_drvdata(sw);
	int ret = 0;

	guard(mutex)(&fsa->lock);
	if (!fsa->route_valid || fsa->orientation != orientation)
		ret = fsa4480_set(fsa, orientation, fsa->mode, fsa->svid);

	return ret;
}

static int fsa4480_mux_set(struct typec_mux_dev *mux, struct typec_mux_state *state)
{
	struct fsa4480 *fsa = typec_mux_get_drvdata(mux);
	unsigned int svid = state->alt ? state->alt->svid : 0;
	bool is_audio = !svid && state->mode == TYPEC_MODE_AUDIO;
	bool was_audio;
	int ret;

	guard(mutex)(&fsa->notify_lock);
	scoped_guard(mutex, &fsa->lock) {
		was_audio = fsa->audio_attached;
		if (fsa->route_valid && fsa->mode == state->mode &&
		    fsa->svid == svid && was_audio == is_audio)
			return 0;
		if (was_audio && !is_audio)
			fsa->audio_attached = false;
	}

	if (was_audio && !is_audio)
		blocking_notifier_call_chain(&fsa->audio_notifier,
					     FSA4480_AUDIO_DETACH, NULL);

	scoped_guard(mutex, &fsa->lock) {
		ret = fsa4480_set(fsa, fsa->orientation, state->mode, svid);
		if (!ret)
			fsa->audio_attached = is_audio;
	}

	if (!ret && !was_audio && is_audio)
		blocking_notifier_call_chain(&fsa->audio_notifier,
					     FSA4480_AUDIO_ATTACH, NULL);

	return ret;
}

static struct i2c_client *fsa4480_find_client(struct device_node *np,
					      struct fsa4480 **fsa_out)
{
	struct i2c_client *client;
	struct fsa4480 *fsa;

	if (!np)
		return ERR_PTR(-EINVAL);

	client = of_find_i2c_device_by_node(np);
	if (!client)
		return ERR_PTR(-EPROBE_DEFER);

	fsa = i2c_get_clientdata(client);
	if (!fsa) {
		put_device(&client->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	*fsa_out = fsa;
	return client;
}

int fsa4480_register_audio_notifier(struct device_node *np,
				    struct notifier_block *nb)
{
	struct i2c_client *client;
	struct fsa4480 *fsa;
	bool attached;
	int ret;

	if (!nb)
		return -EINVAL;

	client = fsa4480_find_client(np, &fsa);
	if (IS_ERR(client))
		return PTR_ERR(client);

	scoped_guard(mutex, &fsa->notify_lock) {
		ret = blocking_notifier_chain_register(&fsa->audio_notifier, nb);
		if (!ret) {
			scoped_guard(mutex, &fsa->lock)
				attached = fsa->audio_attached;
			if (attached && nb->notifier_call)
				nb->notifier_call(nb, FSA4480_AUDIO_ATTACH, NULL);
		}
	}

	put_device(&client->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(fsa4480_register_audio_notifier);

int fsa4480_unregister_audio_notifier(struct device_node *np,
				      struct notifier_block *nb)
{
	struct i2c_client *client;
	struct fsa4480 *fsa;
	int ret;

	if (!nb)
		return -EINVAL;

	client = fsa4480_find_client(np, &fsa);
	if (IS_ERR(client))
		return PTR_ERR(client);

	scoped_guard(mutex, &fsa->notify_lock)
		ret = blocking_notifier_chain_unregister(&fsa->audio_notifier, nb);

	put_device(&client->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(fsa4480_unregister_audio_notifier);

static int fsa4480_set_audio_route(struct fsa4480 *fsa, unsigned int select,
				   unsigned int enable)
{
	int ret;

	ret = fsa4480_write_switch(fsa, FSA4480_SWITCH_ENABLE, FSA4480_ENABLE_DEVICE);
	if (ret)
		return ret;

	ret = fsa4480_write_switch(fsa, FSA4480_SWITCH_SELECT, select);
	if (ret)
		return ret;

	usleep_range(50, 100);
	return fsa4480_write_switch(fsa, FSA4480_SWITCH_ENABLE, enable);
}

int fsa4480_swap_gnd_mic(struct device_node *np)
{
	struct i2c_client *client;
	struct fsa4480 *fsa;
	unsigned int enable, sel;
	u8 next_sel;
	int ret;

	client = fsa4480_find_client(np, &fsa);
	if (IS_ERR(client))
		return PTR_ERR(client);

	scoped_guard(mutex, &fsa->lock) {
		if (!fsa->audio_attached || !fsa->route_valid) {
			ret = -ENODEV;
			break;
		}
		ret = regmap_read(fsa->regmap, FSA4480_SWITCH_ENABLE, &enable);
		if (ret)
			break;
		ret = regmap_read(fsa->regmap, FSA4480_SWITCH_SELECT, &sel);
		if (ret)
			break;

		next_sel = (sel & FSA4480_SEL_AUDIO_SWAP) == FSA4480_SEL_AUDIO_SWAP ?
			   0 : FSA4480_SEL_AUDIO_SWAP;
		ret = fsa4480_set_audio_route(fsa, next_sel, FSA4480_ENABLE_AUDIO);
		if (ret)
			fsa->route_valid = !fsa4480_set_audio_route(fsa, sel, enable);
	}

	put_device(&client->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(fsa4480_swap_gnd_mic);

enum {
	NORMAL_LANE_MAPPING,
	INVERT_LANE_MAPPING,
};

#define DATA_LANES_COUNT	2

static const int supported_data_lane_mapping[][DATA_LANES_COUNT] = {
	[NORMAL_LANE_MAPPING] = { 0, 1 },
	[INVERT_LANE_MAPPING] = { 1, 0 },
};

static int fsa4480_parse_data_lanes_mapping(struct fsa4480 *fsa)
{
	struct fwnode_handle *ep;
	u32 data_lanes[DATA_LANES_COUNT];
	int ret, i, j;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(&fsa->client->dev), NULL);
	if (!ep)
		return 0;

	ret = fwnode_property_read_u32_array(ep, "data-lanes", data_lanes, DATA_LANES_COUNT);
	if (ret == -EINVAL)
		/* Property isn't here, consider default mapping */
		goto out_done;
	if (ret) {
		dev_err(&fsa->client->dev, "invalid data-lanes property: %d\n", ret);
		goto out_error;
	}

	for (i = 0; i < ARRAY_SIZE(supported_data_lane_mapping); i++) {
		for (j = 0; j < DATA_LANES_COUNT; j++) {
			if (data_lanes[j] != supported_data_lane_mapping[i][j])
				break;
		}

		if (j == DATA_LANES_COUNT)
			break;
	}

	switch (i) {
	case NORMAL_LANE_MAPPING:
		break;
	case INVERT_LANE_MAPPING:
		fsa->swap_sbu_lanes = true;
		break;
	default:
		dev_err(&fsa->client->dev, "invalid data-lanes mapping\n");
		ret = -EINVAL;
		goto out_error;
	}

out_done:
	ret = 0;

out_error:
	fwnode_handle_put(ep);

	return ret;
}

static int fsa4480_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct typec_switch_desc sw_desc = { };
	struct typec_mux_desc mux_desc = { };
	struct fsa4480 *fsa;
	int val = 0;
	int ret;

	fsa = devm_kzalloc(dev, sizeof(*fsa), GFP_KERNEL);
	if (!fsa)
		return -ENOMEM;

	fsa->client = client;
	mutex_init(&fsa->lock);
	mutex_init(&fsa->notify_lock);
	BLOCKING_INIT_NOTIFIER_HEAD(&fsa->audio_notifier);

	ret = fsa4480_parse_data_lanes_mapping(fsa);
	if (ret)
		return ret;

	fsa->regmap = devm_regmap_init_i2c(client, &fsa4480_regmap_config);
	if (IS_ERR(fsa->regmap))
		return dev_err_probe(dev, PTR_ERR(fsa->regmap), "failed to initialize regmap\n");

	ret = devm_regulator_get_enable_optional(dev, "vcc");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "Failed to get regulator\n");

	ret = regmap_read(fsa->regmap, FSA4480_DEVICE_ID, &val);
	if (ret)
		return dev_err_probe(dev, -ENODEV, "FSA4480 not found\n");

	dev_dbg(dev, "Found FSA4480 v%lu.%lu (Vendor ID = %lu)\n",
		FIELD_GET(FSA4480_DEVICE_ID_VERSION_ID, val),
		FIELD_GET(FSA4480_DEVICE_ID_REV_ID, val),
		FIELD_GET(FSA4480_DEVICE_ID_VENDOR_ID, val));

	ret = regmap_multi_reg_write(fsa->regmap, fsa4480_safe_mode,
				     ARRAY_SIZE(fsa4480_safe_mode));
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize the switch\n");

	fsa->mode = TYPEC_STATE_SAFE;
	fsa->orientation = TYPEC_ORIENTATION_NONE;
	fsa->route_valid = true;

	sw_desc.drvdata = fsa;
	sw_desc.fwnode = dev_fwnode(dev);
	sw_desc.set = fsa4480_switch_set;

	fsa->sw = typec_switch_register(dev, &sw_desc);
	if (IS_ERR(fsa->sw))
		return dev_err_probe(dev, PTR_ERR(fsa->sw), "failed to register typec switch\n");

	mux_desc.drvdata = fsa;
	mux_desc.fwnode = dev_fwnode(dev);
	mux_desc.set = fsa4480_mux_set;

	fsa->mux = typec_mux_register(dev, &mux_desc);
	if (IS_ERR(fsa->mux)) {
		typec_switch_unregister(fsa->sw);
		return dev_err_probe(dev, PTR_ERR(fsa->mux), "failed to register typec mux\n");
	}

	i2c_set_clientdata(client, fsa);
	return 0;
}

static void fsa4480_remove(struct i2c_client *client)
{
	struct fsa4480 *fsa = i2c_get_clientdata(client);

	typec_mux_unregister(fsa->mux);
	typec_switch_unregister(fsa->sw);

	scoped_guard(mutex, &fsa->notify_lock) {
		bool attached;

		scoped_guard(mutex, &fsa->lock) {
			attached = fsa->audio_attached;
			fsa->audio_attached = false;
		}
		if (attached)
			blocking_notifier_call_chain(&fsa->audio_notifier,
						     FSA4480_AUDIO_DETACH, NULL);
	}

	i2c_set_clientdata(client, NULL);
}

static const struct i2c_device_id fsa4480_table[] = {
	{ .name = "fsa4480" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, fsa4480_table);

static const struct of_device_id fsa4480_of_table[] = {
	{ .compatible = "fcs,fsa4480" },
	{ .compatible = "" }
};
MODULE_DEVICE_TABLE(of, fsa4480_of_table);

static struct i2c_driver fsa4480_driver = {
	.driver = {
		.name = "fsa4480",
		.of_match_table = fsa4480_of_table,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe		= fsa4480_probe,
	.remove		= fsa4480_remove,
	.id_table	= fsa4480_table,
};
module_i2c_driver(fsa4480_driver);

MODULE_DESCRIPTION("ON Semiconductor FSA4480 driver");
MODULE_LICENSE("GPL v2");
