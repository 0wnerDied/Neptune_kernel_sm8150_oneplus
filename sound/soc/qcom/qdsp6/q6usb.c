// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2022-2025 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/auxiliary_bus.h>
#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/dma-map-ops.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include <sound/asound.h>
#include <sound/jack.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/q6usboffload.h>
#include <sound/soc.h>
#include <sound/soc-usb.h>

#include <dt-bindings/sound/qcom,q6afe.h>

#include "q6afe.h"
#include "q6dsp-lpass-ports.h"

#define Q6_USB_SID_MASK	0xF
#define USB_TOKEN_CARD	GENMASK(31, 16)
#define USB_TOKEN_PCM	GENMASK(15, 8)
#define USB_TOKEN_DIR	GENMASK(7, 0)
#define USB_RATE_48000	6

#define Q6_USB_RATES	(SNDRV_PCM_RATE_8000_384000 & ~SNDRV_PCM_RATE_64000)
#define Q6_USB_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE | \
			 SNDRV_PCM_FMTBIT_S24_3LE | SNDRV_PCM_FMTBIT_S32_LE)

enum q6usb_param {
	USB_PARAM_RATE,
	USB_PARAM_CHANNELS,
	USB_PARAM_FORMAT,
	USB_PARAM_TOKEN,
	USB_PARAM_ENDIAN,
	USB_PARAM_INTERVAL,
	USB_PARAM_COUNT,
};

struct q6usb_stream_cfg {
	u32 params[USB_PARAM_COUNT];
	bool token_valid;
};

struct q6usb_port_data {
	struct auxiliary_device uauxdev;
	struct snd_soc_usb *usb;
	struct snd_soc_jack *hs_jack;
	struct q6usb_offload priv;
	struct q6usb_stream_cfg streams[SNDRV_PCM_STREAM_LAST + 1];

	/* Protects against operations between SOC USB and ASoC */
	struct mutex mutex;
	struct list_head devices;
};

static const struct snd_soc_dapm_widget q6usb_dai_widgets[] = {
	SND_SOC_DAPM_HP("USB_RX_BE", NULL),
};

static const struct snd_soc_dapm_route q6usb_dapm_routes[] = {
	{ "USB_RX_BE", NULL, "USB BE RX" },
};

static const struct snd_soc_dapm_widget q6usb_capture_widget =
	SND_SOC_DAPM_MIC("USB_TX_BE", NULL);

static const struct snd_soc_dapm_route q6usb_capture_route = {
	"USB BE TX", NULL, "USB_TX_BE"
};

static const char * const q6usb_rates[] = {
	"KHZ_8", "KHZ_11P025", "KHZ_16", "KHZ_22P05", "KHZ_32", "KHZ_44P1",
	[USB_RATE_48000] = "KHZ_48", "KHZ_88P2", "KHZ_96", "KHZ_176P4", "KHZ_192",
	"KHZ_352P8", "KHZ_384",
};

static const unsigned int q6usb_rate_values[] = {
	8000, 11025, 16000, 22050, 32000, 44100, [USB_RATE_48000] = 48000,
	88200, 96000, 176400,
	192000, 352800, 384000,
};

static const char * const q6usb_channels[] = {
	"One", "Two", "Three", "Four", "Five", "Six", "Seven", "Eight",
};

static const char * const q6usb_formats[] = {
	"S16_LE", "S24_LE", "S24_3LE", "S32_LE",
};

static const snd_pcm_format_t q6usb_format_values[] = {
	SNDRV_PCM_FORMAT_S16_LE, SNDRV_PCM_FORMAT_S24_LE,
	SNDRV_PCM_FORMAT_S24_3LE, SNDRV_PCM_FORMAT_S32_LE,
};

static_assert(ARRAY_SIZE(q6usb_rates) == ARRAY_SIZE(q6usb_rate_values));
static_assert(ARRAY_SIZE(q6usb_formats) == ARRAY_SIZE(q6usb_format_values));

static int q6usb_enum_get(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct q6usb_port_data *data = dev_get_drvdata(component->dev);
	const struct soc_enum *e = (const struct soc_enum *)kcontrol->private_value;

	guard(mutex)(&data->mutex);
	value->value.enumerated.item[0] = data->streams[e->reg].params[e->shift_l];
	return 0;
}

static int q6usb_enum_put(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct q6usb_port_data *data = dev_get_drvdata(component->dev);
	const struct soc_enum *e = (const struct soc_enum *)kcontrol->private_value;
	u32 item = value->value.enumerated.item[0];
	u32 *param = &data->streams[e->reg].params[e->shift_l];

	if (item >= e->items)
		return -EINVAL;

	guard(mutex)(&data->mutex);
	if (*param == item)
		return 0;

	*param = item;
	return 1;
}

static int q6usb_param_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct q6usb_port_data *data = dev_get_drvdata(component->dev);
	const struct soc_mixer_control *mc =
		(const struct soc_mixer_control *)kcontrol->private_value;

	guard(mutex)(&data->mutex);
	value->value.integer.value[0] = data->streams[mc->reg].params[mc->shift];
	return 0;
}

static int q6usb_param_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct q6usb_port_data *data = dev_get_drvdata(component->dev);
	const struct soc_mixer_control *mc =
		(const struct soc_mixer_control *)kcontrol->private_value;
	struct q6usb_stream_cfg *cfg = &data->streams[mc->reg];
	long entry = value->value.integer.value[0];
	bool changed;

	if (entry < 0 || entry > (unsigned int)mc->max)
		return -EINVAL;
	if (mc->shift == USB_PARAM_TOKEN &&
	    (FIELD_GET(USB_TOKEN_DIR, entry) != mc->reg ||
	     FIELD_GET(USB_TOKEN_CARD, entry) >= SNDRV_CARDS))
		return -EINVAL;

	guard(mutex)(&data->mutex);
	changed = cfg->params[mc->shift] != entry;
	if (mc->shift == USB_PARAM_TOKEN) {
		changed |= !cfg->token_valid;
		cfg->token_valid = true;
	}
	cfg->params[mc->shift] = entry;
	return changed;
}

#define Q6USB_ENUM(name, stream, param, labels) \
	SOC_ENUM_EXT(name, ((const struct soc_enum)SOC_ENUM_SINGLE(stream, param, \
								ARRAY_SIZE(labels), labels)), \
		     q6usb_enum_get, q6usb_enum_put)

#define Q6USB_PARAM(name, stream, param, max) \
	SOC_SINGLE_EXT(name, stream, param, max, 0, q6usb_param_get, q6usb_param_put)

#define Q6USB_CONTROLS(name, stream) \
	Q6USB_ENUM(name " SampleRate", stream, USB_PARAM_RATE, q6usb_rates), \
	Q6USB_ENUM(name " Channels", stream, USB_PARAM_CHANNELS, q6usb_channels), \
	Q6USB_ENUM(name " Format", stream, USB_PARAM_FORMAT, q6usb_formats), \
	Q6USB_PARAM(name " dev_token", stream, USB_PARAM_TOKEN, INT_MAX), \
	Q6USB_PARAM(name " endian", stream, USB_PARAM_ENDIAN, 1)

static const struct snd_kcontrol_new q6usb_legacy_controls[] = {
	Q6USB_CONTROLS("USB_AUDIO_RX", SNDRV_PCM_STREAM_PLAYBACK),
	Q6USB_CONTROLS("USB_AUDIO_TX", SNDRV_PCM_STREAM_CAPTURE),
	Q6USB_PARAM("USB_AUDIO_RX service_interval", SNDRV_PCM_STREAM_PLAYBACK,
		    USB_PARAM_INTERVAL, INT_MAX),
};

int q6usb_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
			     struct snd_pcm_hw_params *params)
{
	struct snd_soc_dai *codec = snd_soc_rtd_to_codec(rtd, 0);
	struct q6usb_port_data *data = dev_get_drvdata(codec->dev);
	int stream = codec->id == USB_TX ? SNDRV_PCM_STREAM_CAPTURE : SNDRV_PCM_STREAM_PLAYBACK;
	const u32 *cfg = data->streams[stream].params;
	struct snd_interval *rate = hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *format = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	guard(mutex)(&data->mutex);
	rate->min = rate->max = q6usb_rate_values[cfg[USB_PARAM_RATE]];
	channels->min = channels->max = cfg[USB_PARAM_CHANNELS] + 1;
	snd_mask_none(format);
	snd_mask_set_format(format, q6usb_format_values[cfg[USB_PARAM_FORMAT]]);
	return 0;
}
EXPORT_SYMBOL_GPL(q6usb_be_hw_params_fixup);

static int q6usb_find_pcm(struct snd_soc_usb_device *sdev,
			 const struct q6usb_stream_cfg *cfg, int direction)
{
	int count = direction == SNDRV_PCM_STREAM_CAPTURE ? sdev->num_capture : sdev->num_playback;
	const unsigned int *pcm = direction == SNDRV_PCM_STREAM_CAPTURE ? sdev->cpcm_idx : sdev->ppcm_idx;
	u32 token = cfg->params[USB_PARAM_TOKEN];
	int i;

	if (!count)
		return -ENODEV;
	if (!cfg->token_valid)
		return pcm[count - 1];
	if (sdev->card_idx != FIELD_GET(USB_TOKEN_CARD, token))
		return -ENODEV;

	for (i = 0; i < count; i++) {
		if (pcm[i] == FIELD_GET(USB_TOKEN_PCM, token))
			return pcm[i];
	}
	return -ENODEV;
}

static int q6usb_hw_params(struct snd_pcm_substream *substream,
			   struct snd_pcm_hw_params *params,
			   struct snd_soc_dai *dai)
{
	struct q6usb_port_data *data = dev_get_drvdata(dai->dev);
	struct snd_soc_pcm_runtime *rtd = substream->private_data;
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	int direction = substream->stream;
	struct q6afe_port *q6usb_afe;
	struct snd_soc_usb_device *sdev;
	struct q6usb_stream_cfg cfg;
	int card = -1, chip = -1, pcm = -ENODEV;
	u32 token;
	int ret;

	scoped_guard(mutex, &data->mutex) {
		cfg = data->streams[direction];
		list_for_each_entry_reverse(sdev, &data->devices, list) {
			pcm = q6usb_find_pcm(sdev, &cfg, direction);
			if (pcm >= 0) {
				card = sdev->card_idx;
				chip = sdev->chip_idx;
				break;
			}
		}
	}
	if (pcm < 0)
		return pcm;

	ret = snd_soc_usb_find_supported_format(chip, pcm, params, direction);
	if (ret < 0)
		return ret;

	q6usb_afe = q6afe_port_get_from_id(cpu_dai->dev, cpu_dai->id);
	if (IS_ERR(q6usb_afe))
		return PTR_ERR(q6usb_afe);

	/* Notify audio DSP about the devices being offloaded */
	token = FIELD_PREP(USB_TOKEN_CARD, card) | FIELD_PREP(USB_TOKEN_PCM, pcm) |
		FIELD_PREP(USB_TOKEN_DIR, direction);
	ret = afe_port_send_usb_dev_param(q6usb_afe, token, cfg.params[USB_PARAM_ENDIAN],
					 cfg.params[USB_PARAM_INTERVAL]);
	q6afe_port_put(q6usb_afe);

	return ret;
}

static const struct snd_soc_dai_ops q6usb_ops = {
	.hw_params = q6usb_hw_params,
};

static struct snd_soc_dai_driver q6usb_be_dais[] = {
	{
		.name = "USB_RX_BE",
		.id = USB_RX,
		.playback = {
			.stream_name = "USB BE RX",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_11025 |
				SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_22050 |
				SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
				SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_96000 |
				SNDRV_PCM_RATE_192000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S16_BE |
				SNDRV_PCM_FMTBIT_U16_LE | SNDRV_PCM_FMTBIT_U16_BE |
				SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S24_BE |
				SNDRV_PCM_FMTBIT_U24_LE | SNDRV_PCM_FMTBIT_U24_BE,
			.channels_min = 1,
			.channels_max = 2,
			.rate_max =     192000,
			.rate_min =	8000,
		},
		.ops = &q6usb_ops,
	}, {
		.name = "USB_TX_BE",
		.id = USB_TX,
		.capture = {
			.stream_name = "USB BE TX",
			.rates = Q6_USB_RATES,
			.formats = Q6_USB_FORMATS,
			.channels_min = 1,
			.channels_max = 8,
			.rate_max = 384000,
			.rate_min = 8000,
		},
		.ops = &q6usb_ops,
	},
};

static int q6usb_get_pcm_id_from_widget(struct snd_soc_dapm_widget *w)
{
	struct snd_soc_card *card = snd_soc_dapm_to_card(w->dapm);
	struct snd_soc_pcm_runtime *rtd;
	struct snd_soc_dai *dai;

	for_each_card_rtds(card, rtd) {
		dai = snd_soc_rtd_to_cpu(rtd, 0);
		/*
		 * Only look for playback widget. RTD number carries the assigned
		 * PCM index.
		 */
		if (dai->stream[0].widget == w)
			return rtd->id;
	}

	return -1;
}

static int q6usb_usb_mixer_enabled(struct snd_soc_dapm_widget *w)
{
	struct snd_soc_dapm_path *p;

	/* Checks to ensure USB path is enabled/connected */
	snd_soc_dapm_widget_for_each_sink_path(w, p)
		if (!strcmp(p->sink->name, "USB Mixer") && p->connect)
			return 1;

	return 0;
}

static int q6usb_get_pcm_id(struct snd_soc_component *component)
{
	struct snd_soc_dapm_widget *w;
	struct snd_soc_dapm_path *p;
	int pidx;

	/*
	 * Traverse widgets to find corresponding FE widget.  The DAI links are
	 * built like the following:
	 *    MultiMedia* <-> MM_DL* <-> USB Mixer*
	 */
	for_each_card_widgets(component->card, w) {
		if (!strncmp(w->name, "MultiMedia", 10)) {
			/*
			 * Look up all paths associated with the FE widget to see if
			 * the USB BE is enabled.  The sink widget is responsible to
			 * link with the USB mixers.
			 */
			snd_soc_dapm_widget_for_each_sink_path(w, p) {
				if (q6usb_usb_mixer_enabled(p->sink)) {
					pidx = q6usb_get_pcm_id_from_widget(w);
					return pidx;
				}
			}
		}
	}

	return -1;
}

static int q6usb_update_offload_route(struct snd_soc_component *component, int card,
				      int pcm, int direction, enum snd_soc_usb_kctl path,
				      long *route)
{
	struct q6usb_port_data *data = dev_get_drvdata(component->dev);
	struct snd_soc_usb_device *sdev;
	int ret = 0;
	int idx = -1;

	mutex_lock(&data->mutex);

	if (list_empty(&data->devices) ||
	    direction == SNDRV_PCM_STREAM_CAPTURE) {
		ret = -ENODEV;
		goto out;
	}

	sdev = list_last_entry(&data->devices, struct snd_soc_usb_device, list);

	/*
	 * Will always look for last PCM device discovered/probed as the
	 * active offload index.
	 */
	if (card == sdev->card_idx &&
	    pcm == q6usb_find_pcm(sdev, &data->streams[direction], direction)) {
		idx = path == SND_SOC_USB_KCTL_CARD_ROUTE ?
				component->card->snd_card->number :
				q6usb_get_pcm_id(component);
	}

out:
	route[0] = idx;
	mutex_unlock(&data->mutex);

	return ret;
}

static int q6usb_alsa_connection_cb(struct snd_soc_usb *usb,
				    struct snd_soc_usb_device *sdev, bool connected)
{
	struct q6usb_port_data *data;

	if (!usb->component)
		return -ENODEV;

	data = dev_get_drvdata(usb->component->dev);

	mutex_lock(&data->mutex);
	if (connected) {
		if (data->hs_jack)
			snd_jack_report(data->hs_jack->jack, SND_JACK_USB);

		/* Selects the latest USB headset plugged in for offloading */
		list_add_tail(&sdev->list, &data->devices);
	} else {
		list_del_init(&sdev->list);

		if (data->hs_jack)
			snd_jack_report(data->hs_jack->jack, !list_empty(&data->devices) ? SND_JACK_USB : 0);
	}
	mutex_unlock(&data->mutex);

	return 0;
}

static void q6usb_component_disable_jack(struct q6usb_port_data *data)
{
	/* Offload jack has already been disabled */
	if (!data->hs_jack)
		return;

	snd_jack_report(data->hs_jack->jack, 0);
	data->hs_jack = NULL;
}

static void q6usb_component_enable_jack(struct q6usb_port_data *data,
					struct snd_soc_jack *jack)
{
	snd_jack_report(jack->jack, !list_empty(&data->devices) ? SND_JACK_USB : 0);
	data->hs_jack = jack;
}

static int q6usb_component_set_jack(struct snd_soc_component *component,
				    struct snd_soc_jack *jack, void *priv)
{
	struct q6usb_port_data *data = dev_get_drvdata(component->dev);

	mutex_lock(&data->mutex);
	if (jack)
		q6usb_component_enable_jack(data, jack);
	else
		q6usb_component_disable_jack(data);
	mutex_unlock(&data->mutex);

	return 0;
}

static void q6usb_dai_aux_release(struct device *dev) {}

static int q6usb_dai_add_aux_device(struct q6usb_port_data *data,
				    struct auxiliary_device *auxdev)
{
	int ret;

	auxdev->dev.parent = data->priv.dev;
	auxdev->dev.release = q6usb_dai_aux_release;
	auxdev->name = "qc-usb-audio-offload";

	ret = auxiliary_device_init(auxdev);
	if (ret)
		return ret;

	ret = auxiliary_device_add(auxdev);
	if (ret)
		auxiliary_device_uninit(auxdev);

	return ret;
}

static int q6usb_component_probe(struct snd_soc_component *component)
{
	struct q6usb_port_data *data = dev_get_drvdata(component->dev);
	struct snd_soc_dapm_context *dapm = snd_soc_component_to_dapm(component);
	struct snd_soc_usb *usb;
	int ret;

	if (data->priv.capture) {
		ret = snd_soc_dapm_new_controls(dapm, &q6usb_capture_widget, 1);
		if (ret)
			return ret;
		ret = snd_soc_dapm_add_routes(dapm, &q6usb_capture_route, 1);
		if (ret)
			return ret;
		ret = snd_soc_add_component_controls(component, q6usb_legacy_controls,
						     ARRAY_SIZE(q6usb_legacy_controls));
		if (ret)
			return ret;
	}

	usb = snd_soc_usb_allocate_port(component, &data->priv);
	if (IS_ERR(usb))
		return PTR_ERR(usb);

	usb->connection_status_cb = q6usb_alsa_connection_cb;
	usb->update_offload_route_info = q6usb_update_offload_route;

	snd_soc_usb_add_port(usb);
	ret = q6usb_dai_add_aux_device(data, &data->uauxdev);
	if (ret) {
		snd_soc_usb_free_port(usb);
		return ret;
	}
	data->usb = usb;

	return 0;
}

static void q6usb_component_remove(struct snd_soc_component *component)
{
	struct q6usb_port_data *data = dev_get_drvdata(component->dev);

	auxiliary_device_delete(&data->uauxdev);
	auxiliary_device_uninit(&data->uauxdev);
	snd_soc_usb_free_port(data->usb);
}

static const struct snd_soc_component_driver q6usb_dai_component = {
	.probe = q6usb_component_probe,
	.set_jack = q6usb_component_set_jack,
	.remove = q6usb_component_remove,
	.name = "q6usb-dai-component",
	.dapm_widgets = q6usb_dai_widgets,
	.num_dapm_widgets = ARRAY_SIZE(q6usb_dai_widgets),
	.dapm_routes = q6usb_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(q6usb_dapm_routes),
	.of_xlate_dai_name = q6dsp_audio_ports_of_xlate_dai_name,
};

static int q6usb_dai_dev_probe(struct platform_device *pdev)
{
	struct device_node *node = pdev->dev.of_node;
	struct q6usb_port_data *data;
	struct snd_soc_dai_driver *dais = q6usb_be_dais;
	struct device *dev = &pdev->dev;
	struct of_phandle_args args;
	int count = 1;
	int ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	ret = of_property_read_u16(node, "qcom,usb-audio-intr-idx",
				   &data->priv.intr_num);
	if (ret) {
		dev_err(&pdev->dev, "failed to read intr idx.\n");
		return ret;
	}

	ret = of_parse_phandle_with_fixed_args(node, "iommus", 1, 0, &args);
	if (!ret) {
		data->priv.sid = args.args[0] & Q6_USB_SID_MASK;
		of_node_put(args.np);
	}

	ret = devm_mutex_init(dev, &data->mutex);
	if (ret < 0)
		return ret;

	data->priv.domain = iommu_get_domain_for_dev(&pdev->dev);
	if (!data->priv.domain)
		return dev_err_probe(dev, -ENODEV, "missing USB offload IOMMU domain\n");

	data->priv.capture = of_device_is_compatible(node, "qcom,sm8150-q6usb");
	if (data->priv.capture) {
		data->streams[SNDRV_PCM_STREAM_PLAYBACK].params[USB_PARAM_RATE] = USB_RATE_48000;
		data->streams[SNDRV_PCM_STREAM_PLAYBACK].params[USB_PARAM_CHANNELS] = 1;
		data->streams[SNDRV_PCM_STREAM_CAPTURE].params[USB_PARAM_RATE] = USB_RATE_48000;
		count = ARRAY_SIZE(q6usb_be_dais);
		dais = devm_kmemdup(dev, q6usb_be_dais, sizeof(q6usb_be_dais), GFP_KERNEL);
		if (!dais)
			return -ENOMEM;
		dais[0].playback.rates = Q6_USB_RATES;
		dais[0].playback.formats = Q6_USB_FORMATS;
		dais[0].playback.channels_max = 8;
		dais[0].playback.rate_max = 384000;
	}

	data->priv.dev = dev;
	INIT_LIST_HEAD(&data->devices);
	dev_set_drvdata(dev, data);

	return devm_snd_soc_register_component(dev, &q6usb_dai_component,
					      dais, count);
}

static const struct of_device_id q6usb_dai_device_id[] = {
	{ .compatible = "qcom,q6usb" },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, q6usb_dai_device_id);

static struct platform_driver q6usb_dai_platform_driver = {
	.driver = {
		.name = "q6usb-dai",
		.of_match_table = q6usb_dai_device_id,
	},
	.probe = q6usb_dai_dev_probe,
	/*
	 * Remove not required as resources are cleaned up as part of
	 * component removal.  Others are device managed resources.
	 */
};
module_platform_driver(q6usb_dai_platform_driver);

MODULE_DESCRIPTION("Q6 USB backend dai driver");
MODULE_LICENSE("GPL");
