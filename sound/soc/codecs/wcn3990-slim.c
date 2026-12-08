// SPDX-License-Identifier: GPL-2.0-only
/*
 * WCN3990 SlimBus Bluetooth codec
 *
 * Register programming from the Qualcomm BTFM SlimBus driver.
 * Copyright (c) 2016-2018, The Linux Foundation. All rights reserved.
 */

#include <linux/btqca_wcn3990_power.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slimbus.h>
#include <sound/control.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define WCN3990_MANF_ID			0x217
#define WCN3990_PRODUCT_CODE		0x220
#define WCN3990_IFD_INDEX		0
#define WCN3990_FMD_INDEX		1

#define WCN3990_REV_MSB			0x801
#define WCN3990_REV_LSB			0x802
#define WCN3990_RX_PORT_CONFIG		0x840
#define WCN3990_TX_PORT_CONFIG		0x850
#define WCN3990_TX_MULTI_CHANNEL	0x900
#define WCN3990_RX_MULTI_CHANNEL	0x980
#define WCN3990_TX_ERROR_RECOVERY	0x9f0

#define WCN3990_PORT_ENABLE		BIT(0)
#define WCN3990_RX_WATERMARK		(0xb << 1)
#define WCN3990_TX_WATERMARK		BIT(1)
#define WCN3990_TX_RECOVER		(BIT(1) | BIT(0))

#define WCN3990_SCO_A2DP_RX_PORT		16
#define WCN3990_SCO_TX_PORT		0
#define WCN3990_RATES			(SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | \
					 SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 | \
					 SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000)

enum wcn3990_dai_id {
	WCN3990_DAI_RX,
	WCN3990_DAI_TX,
};

struct wcn3990_path {
	struct slim_stream_runtime *stream;
	unsigned int channel;
	unsigned int rate;
	bool prepared;
};

struct wcn3990_slim {
	struct slim_device *fmd;
	struct slim_device *ifd;
	struct device_node *bt_power;
	struct mutex lock; /* Serializes stream state and port programming. */
	struct wcn3990_path paths[2];
	bool feedback;
};

static int wcn3990_read_revision(struct wcn3990_slim *wcn)
{
	int ret, msb, lsb;

	/* The Bluetooth HAL can power-cycle the radio between streams. */
	slim_report_absent(wcn->fmd);
	slim_report_absent(wcn->ifd);
	ret = slim_get_logical_addr(wcn->fmd);
	if (ret)
		return ret;

	ret = slim_get_logical_addr(wcn->ifd);
	if (ret)
		return ret;

	msb = slim_readb(wcn->ifd, WCN3990_REV_MSB);
	if (msb < 0)
		return msb;

	lsb = slim_readb(wcn->ifd, WCN3990_REV_LSB);
	if (lsb < 0)
		return lsb;

	dev_dbg(&wcn->fmd->dev, "SlimBus revision %x.%x.%x\n",
		msb >> 4, msb & 0xf, lsb);

	return 0;
}

static bool wcn3990_prepared(const struct wcn3990_slim *wcn)
{
	return wcn->paths[WCN3990_DAI_RX].prepared ||
	       wcn->paths[WCN3990_DAI_TX].prepared;
}

static unsigned int wcn3990_port_register(enum wcn3990_dai_id id)
{
	return id == WCN3990_DAI_RX ? WCN3990_RX_PORT_CONFIG : WCN3990_TX_PORT_CONFIG;
}

static int wcn3990_enable_port(struct wcn3990_slim *wcn, enum wcn3990_dai_id id,
			       unsigned int rate)
{
	struct slim_device *ifd = wcn->ifd;
	int val, ret;

	if (id == WCN3990_DAI_RX) {
		val = BIT(0);
		if (rate == 44100 || rate == 88200) {
			val = slim_readb(ifd, WCN3990_RX_MULTI_CHANNEL);
			if (val < 0)
				return val;

			val &= ~BIT(0);
		}

		ret = slim_writeb(ifd, WCN3990_RX_MULTI_CHANNEL, val);
		if (ret)
			return ret;

		val = WCN3990_RX_WATERMARK;
	} else {
		ret = slim_writeb(ifd, WCN3990_TX_MULTI_CHANNEL, BIT(0));
		if (ret)
			return ret;

		ret = slim_writeb(ifd, WCN3990_TX_ERROR_RECOVERY, WCN3990_TX_RECOVER);
		if (ret)
			return ret;

		val = WCN3990_TX_WATERMARK;
	}

	return slim_writeb(ifd, wcn3990_port_register(id), WCN3990_PORT_ENABLE | val);
}

static int wcn3990_startup(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(dai->component);
	struct wcn3990_path *path = &wcn->paths[dai->id];
	struct slim_stream_runtime *stream;

	guard(mutex)(&wcn->lock);
	if (path->stream)
		return -EBUSY;

	stream = slim_stream_allocate(wcn->fmd, dai->name);
	if (IS_ERR(stream))
		return PTR_ERR(stream);

	path->stream = stream;
	return 0;
}

static int wcn3990_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params, struct snd_soc_dai *dai)
{
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(dai->component);

	guard(mutex)(&wcn->lock);
	if (wcn->paths[dai->id].prepared)
		return -EBUSY;

	wcn->paths[dai->id].rate = params_rate(params);
	return 0;
}

static int wcn3990_prepare_path(struct wcn3990_slim *wcn, enum wcn3990_dai_id id)
{
	struct wcn3990_path *path = &wcn->paths[id];
	bool playback = id == WCN3990_DAI_RX;
	struct slim_stream_config cfg = {
		.rate = path->rate,
		.bps = 16,
		.ch_count = 1,
		.chs = &path->channel,
		.port_mask = BIT(playback ? WCN3990_SCO_A2DP_RX_PORT : WCN3990_SCO_TX_PORT),
		.direction = playback ? SNDRV_PCM_STREAM_PLAYBACK : SNDRV_PCM_STREAM_CAPTURE,
	};
	int ret;

	if (path->prepared)
		return 0;
	if (!path->stream || !path->channel || !path->rate)
		return -EINVAL;

	if (path->rate <= 16000 && (playback || !wcn->feedback))
		cfg.data_format = SLIM_CH_DATA_FMT_LPCM_AUDIO;

	if (!wcn3990_prepared(wcn)) {
		ret = wcn3990_read_revision(wcn);
		if (ret)
			return ret;
	}

	ret = wcn3990_enable_port(wcn, id, path->rate);
	if (ret)
		return ret;

	ret = slim_stream_prepare(path->stream, &cfg);
	if (ret)
		goto disable_port;

	ret = slim_stream_enable(path->stream);
	if (ret) {
		slim_stream_disable(path->stream);
		slim_stream_unprepare(path->stream);
		goto disable_port;
	}

	/* A2DP feedback applies to one TX stream, never the following SCO call. */
	if (!playback)
		wcn->feedback = false;
	path->prepared = true;
	return 0;

disable_port:
	slim_writeb(wcn->ifd, wcn3990_port_register(id), 0);
	return ret;
}

static int wcn3990_prepare(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(dai->component);

	guard(mutex)(&wcn->lock);
	return wcn3990_prepare_path(wcn, dai->id);
}

static int wcn3990_release_path(struct wcn3990_slim *wcn, enum wcn3990_dai_id id)
{
	struct wcn3990_path *path = &wcn->paths[id];
	int ret, port_ret;

	if (!path->prepared)
		return 0;

	ret = slim_stream_disable(path->stream);
	slim_stream_unprepare(path->stream);
	port_ret = slim_writeb(wcn->ifd, wcn3990_port_register(id), 0);
	path->prepared = false;

	return ret ?: port_ret;
}

static int wcn3990_hw_free(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(dai->component);

	guard(mutex)(&wcn->lock);
	return wcn3990_release_path(wcn, dai->id);
}

static void wcn3990_shutdown(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(dai->component);
	struct wcn3990_path *path = &wcn->paths[dai->id];

	guard(mutex)(&wcn->lock);
	if (path->stream) {
		wcn3990_release_path(wcn, dai->id);
		slim_stream_free(path->stream);
		path->stream = NULL;
	}
	if (dai->id == WCN3990_DAI_TX)
		wcn->feedback = false;
	path->rate = 0;
}

static int wcn3990_set_channel_map(struct snd_soc_dai *dai,
				   unsigned int tx_num, const unsigned int *tx_slot,
				   unsigned int rx_num, const unsigned int *rx_slot)
{
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(dai->component);
	struct wcn3990_path *path = &wcn->paths[dai->id];
	bool playback = dai->id == WCN3990_DAI_RX;
	const unsigned int *slots = playback ? rx_slot : tx_slot;
	unsigned int count = playback ? rx_num : tx_num;

	if (!slots || count != 1 || !slots[0] || slots[0] >= SLIM_DEVICE_MAX_CHANNELS)
		return -EINVAL;

	guard(mutex)(&wcn->lock);
	if (path->prepared && path->channel != slots[0])
		return -EBUSY;

	path->channel = slots[0];
	return 0;
}

static int wcn3990_get_channel_map(const struct snd_soc_dai *dai,
				   unsigned int *tx_num, unsigned int *tx_slot,
				   unsigned int *rx_num, unsigned int *rx_slot)
{
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(dai->component);
	struct wcn3990_path *path = &wcn->paths[dai->id];
	bool playback = dai->id == WCN3990_DAI_RX;
	unsigned int *count = playback ? rx_num : tx_num;
	unsigned int *slots = playback ? rx_slot : tx_slot;

	guard(mutex)(&wcn->lock);
	if (!slots || !count || !path->channel)
		return -EINVAL;

	if (tx_num)
		*tx_num = 0;
	if (rx_num)
		*rx_num = 0;

	*count = 1;
	slots[0] = path->channel;
	return 0;
}

static int wcn3990_get_status(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(control);
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(comp);

	if (wcn->bt_power) {
		value->value.integer.value[0] = qca_wcn3990_is_powered(wcn->bt_power);
		return 0;
	}

	guard(mutex)(&wcn->lock);
	value->value.integer.value[0] = wcn3990_prepared(wcn) &&
					READ_ONCE(wcn->fmd->is_laddr_valid) &&
					READ_ONCE(wcn->ifd->is_laddr_valid);
	return 0;
}

static int wcn3990_feedback_get(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(control);
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(comp);

	guard(mutex)(&wcn->lock);
	value->value.integer.value[0] = wcn->feedback;
	return 0;
}

static int wcn3990_feedback_put(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(control);
	struct wcn3990_slim *wcn = snd_soc_component_get_drvdata(comp);
	bool enable = value->value.integer.value[0];
	bool changed;

	guard(mutex)(&wcn->lock);
	changed = wcn->feedback != enable;
	wcn->feedback = enable;
	return changed;
}

static const struct snd_kcontrol_new wcn3990_controls[] = {
	SOC_SINGLE_BOOL_EXT_ACC("BT SOC status", 0, wcn3990_get_status, NULL,
				SNDRV_CTL_ELEM_ACCESS_READ),
	SOC_SINGLE_BOOL_EXT("BT set feedback channel", 0, wcn3990_feedback_get, wcn3990_feedback_put),
};

static const struct snd_soc_dai_ops wcn3990_dai_ops = {
	.startup = wcn3990_startup,
	.shutdown = wcn3990_shutdown,
	.hw_params = wcn3990_hw_params,
	.hw_free = wcn3990_hw_free,
	.prepare = wcn3990_prepare,
	.set_channel_map = wcn3990_set_channel_map,
	.get_channel_map = wcn3990_get_channel_map,
};

static struct snd_soc_dai_driver wcn3990_dais[] = {
	{
		.name = "btfm_bt_sco_a2dp_slim_rx",
		.id = WCN3990_DAI_RX,
		.playback = {
			.stream_name = "SCO A2DP RX Playback",
			.channels_min = 1,
			.channels_max = 1,
			.rates = WCN3990_RATES,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.ops = &wcn3990_dai_ops,
	},
	{
		.name = "btfm_bt_sco_slim_tx",
		.id = WCN3990_DAI_TX,
		.capture = {
			.stream_name = "SCO TX Capture",
			.channels_min = 1,
			.channels_max = 1,
			.rates = WCN3990_RATES,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.ops = &wcn3990_dai_ops,
	},
};

static const struct snd_soc_dapm_widget wcn3990_widgets[] = {
	SND_SOC_DAPM_OUTPUT("Bluetooth Playback"),
	SND_SOC_DAPM_INPUT("Bluetooth Capture"),
};

static const struct snd_soc_dapm_route wcn3990_routes[] = {
	{ "Bluetooth Playback", NULL, "SCO A2DP RX Playback" },
	{ "SCO TX Capture", NULL, "Bluetooth Capture" },
};

static const struct snd_soc_component_driver wcn3990_component = {
	.name = "wcn3990-slim",
	.controls = wcn3990_controls,
	.num_controls = ARRAY_SIZE(wcn3990_controls),
	.dapm_widgets = wcn3990_widgets,
	.num_dapm_widgets = ARRAY_SIZE(wcn3990_widgets),
	.dapm_routes = wcn3990_routes,
	.num_dapm_routes = ARRAY_SIZE(wcn3990_routes),
};

static void wcn3990_put_ifd(void *data)
{
	struct slim_device *ifd = data;

	put_device(&ifd->dev);
}

static void wcn3990_put_bt_power(void *data)
{
	of_node_put(data);
}

static int wcn3990_probe(struct slim_device *sdev)
{
	struct slim_eaddr ifd_addr = sdev->e_addr;
	struct device *dev = &sdev->dev;
	struct wcn3990_slim *wcn;
	int ret;

	wcn = devm_kzalloc(dev, sizeof(*wcn), GFP_KERNEL);
	if (!wcn)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &wcn->lock);
	if (ret)
		return ret;

	wcn->fmd = sdev;
	ifd_addr.dev_index = WCN3990_IFD_INDEX;
	wcn->ifd = slim_get_device(sdev->ctrl, &ifd_addr);
	if (IS_ERR(wcn->ifd))
		return PTR_ERR(wcn->ifd);

	ret = devm_add_action_or_reset(dev, wcn3990_put_ifd, wcn->ifd);
	if (ret)
		return ret;

	wcn->bt_power = of_parse_phandle(dev->of_node, "qcom,bt-power", 0);
	if (wcn->bt_power) {
		ret = devm_add_action_or_reset(dev, wcn3990_put_bt_power, wcn->bt_power);
		if (ret)
			return ret;
	}

	slim_set_devicedata(sdev, wcn);

	return devm_snd_soc_register_component(dev, &wcn3990_component,
					       wcn3990_dais, ARRAY_SIZE(wcn3990_dais));
}

static const struct slim_device_id wcn3990_ids[] = {
	{ WCN3990_MANF_ID, WCN3990_PRODUCT_CODE, WCN3990_FMD_INDEX, 0 },
	{}
};
MODULE_DEVICE_TABLE(slim, wcn3990_ids);

static struct slim_driver wcn3990_driver = {
	.driver.name = "wcn3990-slim",
	.probe = wcn3990_probe,
	.id_table = wcn3990_ids,
	.defer_laddr = true,
};
module_slim_driver(wcn3990_driver);

MODULE_DESCRIPTION("Qualcomm WCN3990 SlimBus audio codec");
MODULE_LICENSE("GPL");
