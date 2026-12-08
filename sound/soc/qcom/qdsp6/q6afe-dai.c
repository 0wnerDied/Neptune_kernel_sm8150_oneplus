// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2011-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2018, Linaro Limited

#include <dt-bindings/sound/qcom,q6afe.h>
#include <linux/err.h>
#include <linux/oneplus/sm8150.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/oneplus/sm8150.h>
#include <sound/control.h>
#include <sound/pcm.h>
#include <sound/soc.h>
#include <sound/pcm_params.h>
#include "q6dsp-lpass-ports.h"
#include "q6dsp-common.h"
#include "q6afe.h"
#include "q6afe-a2dp.h"
#include "q6asm.h"
#include "q6elliptic.h"
#include "q6routing.h"
#include "q6voice.h"
#include "q6lsm.h"

#define ONEPLUS_VI_ACDB_ID	102

struct q6afe_dai_priv_data {
	uint32_t sd_line_mask;
	uint32_t sync_mode;
	uint32_t sync_src;
	uint32_t data_out_enable;
	uint32_t invert_sync;
	uint32_t data_delay;
	uint32_t data_align;
};

struct q6afe_dai_data {
	struct q6afe_port *port[AFE_PORT_MAX];
	struct q6afe_port_config port_config[AFE_PORT_MAX];
	bool is_port_started[AFE_PORT_MAX];
	struct q6afe_dai_priv_data priv[AFE_PORT_MAX];
	int dp_channel_allocation;
	bool dp_override_allocation;
	struct mutex bt_lock; /* Serializes SLIM7 configuration and port state. */
	struct q6afe_a2dp_config bt_rx;
	struct q6afe_a2dp_config bt_tx;
	enum q6afe_a2dp_format bt_rx_active;
};

static bool q6afe_is_oneplus_sm8150_bt(const struct snd_soc_dai *dai)
{
	return (dai->id == SLIMBUS_7_RX || dai->id == SLIMBUS_7_TX) &&
	       oneplus_sm8150_machine();
}

static int q6afe_a2dp_encoder_size(enum q6afe_a2dp_format format)
{
	const union q6afe_a2dp_encoder *encoder;

	switch (format) {
	case Q6AFE_A2DP_PCM:
		return 0;
	case Q6AFE_A2DP_SBC:
		return sizeof(encoder->sbc);
	case Q6AFE_A2DP_AAC:
		return sizeof(encoder->aac);
	case Q6AFE_A2DP_APTX:
		return sizeof(encoder->aptx);
	case Q6AFE_A2DP_APTX_HD:
		return sizeof(encoder->aptx_hd);
	case Q6AFE_A2DP_APTX_ADAPTIVE:
		return sizeof(encoder->aptx_adaptive);
	case Q6AFE_A2DP_CELT:
		return sizeof(encoder->celt);
	case Q6AFE_A2DP_LDAC:
		return sizeof(encoder->ldac);
	default:
		return -EINVAL;
	}
}

static int q6afe_a2dp_control_info(struct snd_kcontrol *control, struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_BYTES;
	info->count = control->private_value;
	return 0;
}

static int q6afe_a2dp_config_get(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	struct snd_soc_dai *dai = snd_kcontrol_chip(control);
	struct q6afe_dai_data *data = dev_get_drvdata(dai->dev);
	u8 *bytes = value->value.bytes.data;

	guard(mutex)(&data->bt_lock);
	memset(bytes, 0, control->private_value);
	if (dai->id == SLIMBUS_7_RX) {
		int size = q6afe_a2dp_encoder_size(data->bt_rx.format);

		if (size < 0)
			return size;
		put_unaligned_le32(data->bt_rx.format, bytes);
		memcpy(bytes + sizeof(__le32), &data->bt_rx.encoder, size);
	} else {
		put_unaligned_le32(data->bt_tx.format, bytes);
		memcpy(bytes + sizeof(__le32), &data->bt_tx.feedback, sizeof(data->bt_tx.feedback));
	}
	return 0;
}

static int q6afe_a2dp_config_put(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	struct snd_soc_dai *dai = snd_kcontrol_chip(control);
	struct q6afe_dai_data *data = dev_get_drvdata(dai->dev);
	const u8 *bytes = value->value.bytes.data;
	enum q6afe_a2dp_format format = get_unaligned_le32(bytes);
	bool changed;

	bytes += sizeof(__le32);
	guard(mutex)(&data->bt_lock);
	if (dai->id == SLIMBUS_7_RX) {
		union q6afe_a2dp_encoder encoder = {};
		const struct q6afe_a2dp_abr *abr = NULL;
		int size = q6afe_a2dp_encoder_size(format);

		if (size < 0)
			return size;
		memcpy(&encoder, bytes, size);
		switch (format) {
		case Q6AFE_A2DP_LDAC:
			if (encoder.ldac.abr.enabled)
				abr = &encoder.ldac.abr;
			break;
		case Q6AFE_A2DP_APTX_ADAPTIVE:
			abr = &encoder.aptx_adaptive.abr;
			break;
		default:
			break;
		}
		if (abr && le32_to_cpu(abr->levels) > ARRAY_SIZE(abr->bitrate_map))
			return -EINVAL;
		changed = data->bt_rx.format != format ||
			  memcmp(&data->bt_rx.encoder, &encoder, sizeof(encoder));
		data->bt_rx.format = format;
		memcpy(&data->bt_rx.encoder, &encoder, sizeof(encoder));
	} else {
		struct q6afe_a2dp_imc feedback = {};

		if (format != Q6AFE_A2DP_PCM && format != Q6AFE_A2DP_LDAC_FEEDBACK &&
		    format != Q6AFE_A2DP_APTX_ADAPTIVE)
			return -EINVAL;
		if (format != Q6AFE_A2DP_PCM)
			memcpy(&feedback, bytes, sizeof(feedback));
		changed = data->bt_tx.format != format ||
			  memcmp(&data->bt_tx.feedback, &feedback, sizeof(feedback));
		data->bt_tx.format = format;
		data->bt_tx.feedback = feedback;
	}
	return changed;
}

enum q6afe_a2dp_control {
	Q6AFE_A2DP_CHANNELS,
	Q6AFE_A2DP_WIDTH,
	Q6AFE_A2DP_TWS_MODE,
};

static const char * const q6afe_a2dp_channel_names[] = { "Zero", "One", "Two" };
static const char * const q6afe_a2dp_width_names[] = { "S16_LE", "S24_LE", "S32_LE" };
static SOC_ENUM_SINGLE_DECL(q6afe_a2dp_channels, SND_SOC_NOPM,
			    Q6AFE_A2DP_CHANNELS, q6afe_a2dp_channel_names);
static SOC_ENUM_SINGLE_DECL(q6afe_a2dp_width, SND_SOC_NOPM,
			    Q6AFE_A2DP_WIDTH, q6afe_a2dp_width_names);
static SOC_ENUM_SINGLE_DECL(q6afe_a2dp_tws_mode, SND_SOC_NOPM,
			    Q6AFE_A2DP_TWS_MODE, q6afe_a2dp_channel_names);

static int q6afe_a2dp_enum_get(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	struct snd_soc_dai *dai = snd_kcontrol_chip(control);
	struct q6afe_dai_data *data = dev_get_drvdata(dai->dev);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int item;

	guard(mutex)(&data->bt_lock);
	switch (e->shift_l) {
	case Q6AFE_A2DP_CHANNELS:
		item = data->bt_rx.channels;
		break;
	case Q6AFE_A2DP_WIDTH:
		item = (data->bt_rx.bit_width - 16) / 8;
		break;
	default:
		item = data->bt_rx.channel_mode;
		break;
	}
	value->value.enumerated.item[0] = item;
	return 0;
}

static int q6afe_a2dp_enum_put(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	struct snd_soc_dai *dai = snd_kcontrol_chip(control);
	struct q6afe_dai_data *data = dev_get_drvdata(dai->dev);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int item = value->value.enumerated.item[0];
	u8 *field;
	int ret;

	if (item >= e->items)
		return -EINVAL;

	guard(mutex)(&data->bt_lock);
	switch (e->shift_l) {
	case Q6AFE_A2DP_CHANNELS:
		field = &data->bt_rx.channels;
		break;
	case Q6AFE_A2DP_WIDTH:
		item = 16 + item * 8;
		field = &data->bt_rx.bit_width;
		break;
	default:
		field = &data->bt_rx.channel_mode;
		if (*field != item && data->bt_rx_active == Q6AFE_A2DP_APTX) {
			ret = q6afe_a2dp_set_tws_mode(data->port[dai->id], item);
			if (ret)
				return ret;
		}
		break;
	}
	if (*field == item)
		return 0;
	*field = item;
	return 1;
}

static int q6afe_a2dp_scrambler_get(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	struct snd_soc_dai *dai = snd_kcontrol_chip(control);
	struct q6afe_dai_data *data = dev_get_drvdata(dai->dev);

	guard(mutex)(&data->bt_lock);
	value->value.integer.value[0] = data->bt_rx.scrambler;
	return 0;
}

static int q6afe_a2dp_scrambler_put(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	struct snd_soc_dai *dai = snd_kcontrol_chip(control);
	struct q6afe_dai_data *data = dev_get_drvdata(dai->dev);
	bool enable = value->value.integer.value[0];
	bool changed;

	guard(mutex)(&data->bt_lock);
	changed = data->bt_rx.scrambler != enable;
	data->bt_rx.scrambler = enable;
	return changed;
}

static const struct snd_kcontrol_new q6afe_a2dp_rx_controls[] = {
	{
		.iface = SNDRV_CTL_ELEM_IFACE_PCM,
		.name = "SLIM_7_RX Encoder Config",
		.info = q6afe_a2dp_control_info,
		.get = q6afe_a2dp_config_get,
		.put = q6afe_a2dp_config_put,
		.private_value = 3 * sizeof(__le32) + sizeof(union q6afe_a2dp_encoder),
	},
	SOC_ENUM_EXT("AFE Input Channels", q6afe_a2dp_channels,
		     q6afe_a2dp_enum_get, q6afe_a2dp_enum_put),
	SOC_ENUM_EXT("AFE Input Bit Format", q6afe_a2dp_width,
		     q6afe_a2dp_enum_get, q6afe_a2dp_enum_put),
	SOC_SINGLE_BOOL_EXT("AFE Scrambler Mode", 0, q6afe_a2dp_scrambler_get, q6afe_a2dp_scrambler_put),
	SOC_ENUM_EXT("TWS Channel Mode", q6afe_a2dp_tws_mode,
		     q6afe_a2dp_enum_get, q6afe_a2dp_enum_put),
};

static const struct snd_kcontrol_new q6afe_a2dp_tx_control = {
	.iface = SNDRV_CTL_ELEM_IFACE_PCM,
	.name = "SLIM_7_TX Decoder Config",
	.info = q6afe_a2dp_control_info,
	.get = q6afe_a2dp_config_get,
	.put = q6afe_a2dp_config_put,
	.private_value = sizeof(__le32) + sizeof(struct q6afe_a2dp_imc) + 12,
};

void q6afe_dai_set_dp_audio_config(struct snd_soc_dai *dai, bool encoded,
				  int allocation)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_hdmi_cfg *hdmi = &dai_data->port_config[DISPLAY_PORT_RX].hdmi;

	hdmi->datatype = encoded;
	dai_data->dp_override_allocation = allocation >= 0;
	if (dai_data->dp_override_allocation)
		dai_data->dp_channel_allocation = allocation;
}
EXPORT_SYMBOL_GPL(q6afe_dai_set_dp_audio_config);

static int q6slim_hw_params(struct snd_pcm_substream *substream,
			    struct snd_pcm_hw_params *params,
			    struct snd_soc_dai *dai)
{

	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_slim_cfg *slim = &dai_data->port_config[dai->id].slim;

	if ((dai->id == SLIMBUS_7_RX || dai->id == SLIMBUS_7_TX) &&
	    slim->num_channels != params_channels(params))
		return -EINVAL;

	slim->sample_rate = params_rate(params);

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S16_LE:
	case SNDRV_PCM_FORMAT_SPECIAL:
		slim->bit_width = 16;
		break;
	case SNDRV_PCM_FORMAT_S24_LE:
		slim->bit_width = 24;
		break;
	case SNDRV_PCM_FORMAT_S32_LE:
		slim->bit_width = 32;
		break;
	default:
		pr_err("%s: format %d\n",
			__func__, params_format(params));
		return -EINVAL;
	}

	return 0;
}

static int q6hdmi_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params,
				struct snd_soc_dai *dai)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	int channels = params_channels(params);
	struct q6afe_hdmi_cfg *hdmi = &dai_data->port_config[dai->id].hdmi;
	int ret;

	hdmi->sample_rate = params_rate(params);
	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S16_LE:
		hdmi->bit_width = 16;
		break;
	case SNDRV_PCM_FORMAT_S24_LE:
	case SNDRV_PCM_FORMAT_S24_3LE:
		hdmi->bit_width = 24;
		break;
	default:
		return -EINVAL;
	}

	if (dai->id == DISPLAY_PORT_RX && dai_data->dp_override_allocation)
		ret = dai_data->dp_channel_allocation;
	else
		ret = q6dsp_get_channel_allocation(channels);
	if (ret < 0)
		return ret;

	hdmi->channel_allocation = (u16) ret;

	return 0;
}

static int q6afe_usb_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	int channels = params_channels(params);
	int rate = params_rate(params);
	struct q6afe_usb_cfg *usb = &dai_data->port_config[dai->id].usb_audio;

	usb->sample_rate = rate;
	usb->num_channels = channels;

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_U16_LE:
	case SNDRV_PCM_FORMAT_U16_BE:
	case SNDRV_PCM_FORMAT_S16_LE:
	case SNDRV_PCM_FORMAT_S16_BE:
		usb->bit_width = 16;
		break;
	case SNDRV_PCM_FORMAT_S24_LE:
	case SNDRV_PCM_FORMAT_S24_BE:
	case SNDRV_PCM_FORMAT_U24_LE:
	case SNDRV_PCM_FORMAT_U24_BE:
	case SNDRV_PCM_FORMAT_S24_3LE:
		usb->bit_width = 24;
		break;
	case SNDRV_PCM_FORMAT_S32_LE:
		usb->bit_width = 32;
		break;
	default:
		dev_err(dai->dev, "%s: invalid format %d\n",
			__func__, params_format(params));
		return -EINVAL;
	}

	return 0;
}

static int q6i2s_hw_params(struct snd_pcm_substream *substream,
			   struct snd_pcm_hw_params *params,
			   struct snd_soc_dai *dai)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_i2s_cfg *i2s = &dai_data->port_config[dai->id].i2s_cfg;
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);

	i2s->sample_rate = params_rate(params);
	i2s->bit_width = params_width(params);
	i2s->num_channels = params_channels(params);
	i2s->sd_line_mask = dai_data->priv[dai->id].sd_line_mask;
	/* The OnePlus SM8150 hostless PCM has a 16-bit userspace interface. */
	if (dai->id == QUATERNARY_MI2S_TX && !rtd->dai_link->no_pcm &&
	    oneplus_sm8150_machine())
		i2s->bit_width = 24;

	return 0;
}

static int q6i2s_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_i2s_cfg *i2s = &dai_data->port_config[dai->id].i2s_cfg;

	i2s->fmt = fmt;

	return 0;
}

static int q6tdm_set_tdm_slot(struct snd_soc_dai *dai,
				unsigned int tx_mask,
				unsigned int rx_mask,
				int slots, int slot_width)
{

	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_tdm_cfg *tdm = &dai_data->port_config[dai->id].tdm;
	unsigned int cap_mask;
	int rc = 0;

	/* HW only supports 16 and 32 bit slot width configuration */
	if ((slot_width != 16) && (slot_width != 32)) {
		dev_err(dai->dev, "%s: invalid slot_width %d\n",
			__func__, slot_width);
		return -EINVAL;
	}

	/* HW supports 1-32 slots configuration. Typical: 1, 2, 4, 8, 16, 32 */
	switch (slots) {
	case 2:
		cap_mask = 0x03;
		break;
	case 4:
		cap_mask = 0x0F;
		break;
	case 8:
		cap_mask = 0xFF;
		break;
	case 16:
		cap_mask = 0xFFFF;
		break;
	default:
		dev_err(dai->dev, "%s: invalid slots %d\n",
			__func__, slots);
		return -EINVAL;
	}

	switch (dai->id) {
	case PRIMARY_TDM_RX_0 ... QUINARY_TDM_TX_7:
		tdm->nslots_per_frame = slots;
		tdm->slot_width = slot_width;
		/* TDM RX dais ids are even and tx are odd */
		tdm->slot_mask = ((dai->id & 0x1) ? tx_mask : rx_mask) & cap_mask;
		break;
	default:
		dev_err(dai->dev, "%s: invalid dai id 0x%x\n",
			__func__, dai->id);
		return -EINVAL;
	}

	return rc;
}

static int q6tdm_set_channel_map(struct snd_soc_dai *dai,
				unsigned int tx_num, const unsigned int *tx_slot,
				unsigned int rx_num, const unsigned int *rx_slot)
{

	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_tdm_cfg *tdm = &dai_data->port_config[dai->id].tdm;
	int rc = 0;
	int i = 0;

	switch (dai->id) {
	case PRIMARY_TDM_RX_0 ... QUINARY_TDM_TX_7:
		if (dai->id & 0x1) {
			if (!tx_slot) {
				dev_err(dai->dev, "tx slot not found\n");
				return -EINVAL;
			}
			if (tx_num > AFE_PORT_MAX_AUDIO_CHAN_CNT) {
				dev_err(dai->dev, "invalid tx num %d\n",
					tx_num);
				return -EINVAL;
			}

			for (i = 0; i < tx_num; i++)
				tdm->ch_mapping[i] = tx_slot[i];

			for (i = tx_num; i < AFE_PORT_MAX_AUDIO_CHAN_CNT; i++)
				tdm->ch_mapping[i] = Q6AFE_CMAP_INVALID;

			tdm->num_channels = tx_num;
		} else {
			/* rx */
			if (!rx_slot) {
				dev_err(dai->dev, "rx slot not found\n");
				return -EINVAL;
			}
			if (rx_num > AFE_PORT_MAX_AUDIO_CHAN_CNT) {
				dev_err(dai->dev, "invalid rx num %d\n",
					rx_num);
				return -EINVAL;
			}

			for (i = 0; i < rx_num; i++)
				tdm->ch_mapping[i] = rx_slot[i];

			for (i = rx_num; i < AFE_PORT_MAX_AUDIO_CHAN_CNT; i++)
				tdm->ch_mapping[i] = Q6AFE_CMAP_INVALID;

			tdm->num_channels = rx_num;
		}

		break;
	default:
		dev_err(dai->dev, "%s: invalid dai id 0x%x\n",
			__func__, dai->id);
		return -EINVAL;
	}

	return rc;
}

static int q6tdm_hw_params(struct snd_pcm_substream *substream,
			   struct snd_pcm_hw_params *params,
			   struct snd_soc_dai *dai)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_tdm_cfg *tdm = &dai_data->port_config[dai->id].tdm;

	tdm->bit_width = params_width(params);
	tdm->sample_rate = params_rate(params);
	tdm->num_channels = params_channels(params);
	tdm->data_align_type = dai_data->priv[dai->id].data_align;
	tdm->sync_src = dai_data->priv[dai->id].sync_src;
	tdm->sync_mode = dai_data->priv[dai->id].sync_mode;

	return 0;
}

static int q6dma_set_channel_map(struct snd_soc_dai *dai,
				 unsigned int tx_num,
				 const unsigned int *tx_ch_mask,
				 unsigned int rx_num,
				 const unsigned int *rx_ch_mask)
{

	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_cdc_dma_cfg *cfg = &dai_data->port_config[dai->id].dma_cfg;
	int ch_mask;
	int rc = 0;

	switch (dai->id) {
	case WSA_CODEC_DMA_TX_0:
	case WSA_CODEC_DMA_TX_1:
	case WSA_CODEC_DMA_TX_2:
	case VA_CODEC_DMA_TX_0:
	case VA_CODEC_DMA_TX_1:
	case VA_CODEC_DMA_TX_2:
	case TX_CODEC_DMA_TX_0:
	case TX_CODEC_DMA_TX_1:
	case TX_CODEC_DMA_TX_2:
	case TX_CODEC_DMA_TX_3:
	case TX_CODEC_DMA_TX_4:
	case TX_CODEC_DMA_TX_5:
		if (!tx_ch_mask) {
			dev_err(dai->dev, "tx slot not found\n");
			return -EINVAL;
		}

		if (tx_num > AFE_PORT_MAX_AUDIO_CHAN_CNT) {
			dev_err(dai->dev, "invalid tx num %d\n",
				tx_num);
			return -EINVAL;
		}
		ch_mask = *tx_ch_mask;

		break;
	case WSA_CODEC_DMA_RX_0:
	case WSA_CODEC_DMA_RX_1:
	case RX_CODEC_DMA_RX_0:
	case RX_CODEC_DMA_RX_1:
	case RX_CODEC_DMA_RX_2:
	case RX_CODEC_DMA_RX_3:
	case RX_CODEC_DMA_RX_4:
	case RX_CODEC_DMA_RX_5:
	case RX_CODEC_DMA_RX_6:
	case RX_CODEC_DMA_RX_7:
		/* rx */
		if (!rx_ch_mask) {
			dev_err(dai->dev, "rx slot not found\n");
			return -EINVAL;
		}
		if (rx_num > AFE_PORT_MAX_AUDIO_CHAN_CNT) {
			dev_err(dai->dev, "invalid rx num %d\n",
				rx_num);
			return -EINVAL;
		}
		ch_mask = *rx_ch_mask;

		break;
	default:
		dev_err(dai->dev, "%s: invalid dai id 0x%x\n",
			__func__, dai->id);
		return -EINVAL;
	}

	cfg->active_channels_mask = ch_mask;

	return rc;
}

static int q6dma_hw_params(struct snd_pcm_substream *substream,
			   struct snd_pcm_hw_params *params,
			   struct snd_soc_dai *dai)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_cdc_dma_cfg *cfg = &dai_data->port_config[dai->id].dma_cfg;

	cfg->bit_width = params_width(params);
	cfg->sample_rate = params_rate(params);
	cfg->num_channels = params_channels(params);

	return 0;
}
static int q6afe_dai_stop(struct snd_soc_dai *dai)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	int rc;

	if (!dai_data->is_port_started[dai->id])
		return 0;

	rc = q6afe_port_stop(dai_data->port[dai->id]);
	if (rc < 0)
		return rc;

	dai_data->is_port_started[dai->id] = false;
	if (dai->id == SLIMBUS_7_RX)
		dai_data->bt_rx_active = Q6AFE_A2DP_PCM;
	return 0;
}

static void q6afe_dai_shutdown(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct q6afe_dai_data *data = dev_get_drvdata(dai->dev);
	int ret;

	if (q6afe_is_oneplus_sm8150_bt(dai)) {
		guard(mutex)(&data->bt_lock);
		ret = q6afe_dai_stop(dai);
	} else {
		ret = q6afe_dai_stop(dai);
	}
	if (ret)
		dev_err(dai->dev, "fail to close AFE port (%d)\n", ret);
}

static int q6afe_bt_dai_prepare(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct snd_soc_pcm_runtime *be = snd_soc_substream_to_rtd(substream);
	struct q6afe_dai_data *data = dev_get_drvdata(dai->dev);
	const struct q6afe_a2dp_config *config = NULL;
	struct q6afe_port *port = data->port[dai->id];
	bool playback = dai->id == SLIMBUS_7_RX;
	struct snd_soc_dpcm *dpcm;
	int ret;

	guard(mutex)(&data->bt_lock);
	ret = q6afe_dai_stop(dai);
	if (ret)
		return ret;

	if (playback) {
		if (data->bt_rx.format != Q6AFE_A2DP_PCM &&
		    data->port_config[dai->id].slim.sample_rate >= 44100)
			config = &data->bt_rx;
	} else {
		for_each_dpcm_fe(be, SNDRV_PCM_STREAM_CAPTURE, dpcm) {
			if (!strcmp(dpcm->fe->dai_link->name, Q6ROUTING_BT_ABR_LINK)) {
				if (data->bt_tx.format == Q6AFE_A2DP_PCM)
					return -EINVAL;
				config = &data->bt_tx;
				break;
			}
		}
	}

	q6afe_slim_port_prepare(port, &data->port_config[dai->id].slim);
	ret = q6afe_port_start(port, config);
	if (ret)
		return ret;

	data->is_port_started[dai->id] = true;
	if (playback)
		data->bt_rx_active = config ? config->format : Q6AFE_A2DP_PCM;
	return 0;
}

static int q6afe_dai_prepare(struct snd_pcm_substream *substream,
		struct snd_soc_dai *dai)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_calibration_result calibration = {};
	struct q6afe_port *port = dai_data->port[dai->id];
	u32 receiver_mohms, speaker_mohms;
	int rc;

	if (q6afe_is_oneplus_sm8150_bt(dai))
		return q6afe_bt_dai_prepare(substream, dai);

	rc = q6afe_dai_stop(dai);
	if (rc)
		return rc;
	switch (dai->id) {
	case HDMI_RX:
	case DISPLAY_PORT_RX:
		q6afe_hdmi_port_prepare(dai_data->port[dai->id],
					&dai_data->port_config[dai->id].hdmi);
		break;
	case SLIMBUS_0_RX ... SLIMBUS_6_TX:
	case SLIMBUS_7_RX:
	case SLIMBUS_7_TX:
		q6afe_slim_port_prepare(dai_data->port[dai->id],
					&dai_data->port_config[dai->id].slim);
		break;
	case SENARY_MI2S_RX ... SENARY_MI2S_TX:
	case QUINARY_MI2S_RX ... QUINARY_MI2S_TX:
	case PRIMARY_MI2S_RX ... QUATERNARY_MI2S_TX:
	case LPI_MI2S_RX_0 ... LPI_MI2S_TX_4:
	case LPI_MI2S_RX_5 ... LPI_MI2S_TX_6:
		rc = q6afe_i2s_port_prepare(dai_data->port[dai->id],
			       &dai_data->port_config[dai->id].i2s_cfg);
		if (rc < 0) {
			dev_err(dai->dev, "fail to prepare AFE port %x\n",
				dai->id);
			return rc;
		}
		break;
	case PRIMARY_TDM_RX_0 ... QUINARY_TDM_TX_7:
		q6afe_tdm_port_prepare(dai_data->port[dai->id],
					&dai_data->port_config[dai->id].tdm);
		break;
	case WSA_CODEC_DMA_RX_0 ... RX_CODEC_DMA_RX_7:
		q6afe_cdc_dma_port_prepare(dai_data->port[dai->id],
					   &dai_data->port_config[dai->id].dma_cfg);
		break;
	case VOICE_RECORD_RX:
	case VOICE_RECORD_TX:
	case VOICE_PLAYBACK_TX:
	case VOICE2_PLAYBACK_TX:
		break;
	case USB_RX:
	case USB_TX:
		rc = q6afe_usb_port_prepare(port, &dai_data->port_config[dai->id].usb_audio);
		if (rc)
			return rc;
		break;
	default:
		return -EINVAL;
	}

	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_ANDROID_CAL) &&
	    oneplus_sm8150_machine() &&
	    (dai->id == QUATERNARY_MI2S_RX || dai->id == QUATERNARY_MI2S_TX)) {
		struct snd_soc_pcm_runtime *be = snd_soc_substream_to_rtd(substream);
		u32 rate = dai_data->port_config[dai->id].i2s_cfg.sample_rate;
		u32 expected_topology = 0;
		int acdb_id;

		if (dai->id == QUATERNARY_MI2S_TX) {
			acdb_id = ONEPLUS_VI_ACDB_ID;
			expected_topology = Q6AFE_TOPOLOGY_NXP_FEEDBACK;
		} else if (q6voice_is_backend(be, substream->stream)) {
			acdb_id = q6voice_get_acdb_id(false);
		} else {
			acdb_id = q6asm_legacy_acdb_id(be, dai->id, substream->stream);
			if (acdb_id == -ENODATA && IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC) &&
			    q6elliptic_rx_only(be))
				acdb_id = Q6AFE_ONEPLUS_RECEIVER_ACDB_ID;
		}
		if (acdb_id < 0)
			return acdb_id;
		rc = q6afe_apply_port_calibration(port, acdb_id, rate, expected_topology, &calibration);
		if (rc)
			return rc;
		if (calibration.topology == Q6AFE_TOPOLOGY_NXP_SPEAKER) {
			rc = nvmem_cell_read_variable_le_u32(be->card->dev, "receiver-re25",
							     &receiver_mohms);
			if (rc)
				return rc;
			rc = nvmem_cell_read_variable_le_u32(be->card->dev, "speaker-re25",
							     &speaker_mohms);
			if (rc)
				return rc;
		}
	}
	if (IS_ENABLED(CONFIG_SND_SOC_QDSP6_ANDROID_CAL) &&
	    IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC) &&
	    dai->id == SLIMBUS_2_TX && oneplus_op7_pro_machine()) {
		u32 rate = dai_data->port_config[dai->id].slim.sample_rate;

		rc = q6afe_apply_port_calibration(port, Q6AFE_ONEPLUS_ULTRASOUND_TX_ACDB_ID,
						  rate, 0, &calibration);
		if (rc) {
			dev_err_ratelimited(dai->dev, "Ultrasound TX calibration failed: %d\n", rc);
			return rc;
		}
	}
	if (dai->id == SLIMBUS_1_TX || dai->id == SLIMBUS_5_TX) {
		rc = q6lsm_prepare_afe(snd_soc_substream_to_rtd(substream), port, dai->id,
				      dai_data->port_config[dai->id].slim.sample_rate);
		if (rc)
			return rc;
	}
	rc = q6afe_port_start(port, NULL);
	if (rc < 0) {
		dev_err(dai->dev, "fail to start AFE port %x\n", dai->id);
		return rc;
	}
	dai_data->is_port_started[dai->id] = true;

	if (calibration.topology == Q6AFE_TOPOLOGY_NXP_SPEAKER) {
		rc = q6afe_set_nxp_speaker_re25(port, calibration.instance_id_supported,
						receiver_mohms, speaker_mohms);
		if (rc) {
			int stop = q6afe_port_stop(port);

			if (stop)
				dev_err(dai->dev, "failed to stop speaker AFE port: %d\n", stop);
			else
				dai_data->is_port_started[dai->id] = false;
			return rc;
		}
	}

	return 0;
}

static int q6slim_set_channel_map(struct snd_soc_dai *dai,
				  unsigned int tx_num,
				  const unsigned int *tx_slot,
				  unsigned int rx_num,
				  const unsigned int *rx_slot)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_slim_cfg *slim = &dai_data->port_config[dai->id].slim;
	u8 mapping[AFE_MAX_CHAN_COUNT] = {};
	const unsigned int *slots;
	unsigned int count, i;

	if (q6afe_port_is_playback(dai->id)) {
		slots = rx_slot;
		count = rx_num;
	} else {
		slots = tx_slot;
		count = tx_num;
	}

	if (!slots || count > ARRAY_SIZE(mapping))
		return -EINVAL;

	for (i = 0; i < count; i++) {
		if (slots[i] > U8_MAX)
			return -EINVAL;

		mapping[i] = slots[i];
	}

	memcpy(slim->ch_mapping, mapping, sizeof(mapping));
	slim->num_channels = count;
	return 0;
}

static int q6afe_mi2s_set_sysclk(struct snd_soc_dai *dai,
		int clk_id, unsigned int freq, int dir)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_port *port = dai_data->port[dai->id];

	switch (clk_id) {
	case LPAIF_DIG_CLK:
		return q6afe_port_set_sysclk(port, clk_id, 0, 5, freq, dir);
	case LPAIF_BIT_CLK:
	case LPAIF_OSR_CLK:
		return q6afe_port_set_sysclk(port, clk_id,
					     Q6AFE_LPASS_CLK_SRC_INTERNAL,
					     Q6AFE_LPASS_CLK_ROOT_DEFAULT,
					     freq, dir);
	case Q6AFE_LPASS_CLK_ID_PRI_MI2S_IBIT ... Q6AFE_LPASS_CLK_ID_QUI_MI2S_OSR:
	case Q6AFE_LPASS_CLK_ID_MCLK_1 ... Q6AFE_LPASS_CLK_ID_INT_MCLK_1:
	case Q6AFE_LPASS_CLK_ID_WSA_CORE_MCLK ... Q6AFE_LPASS_CLK_ID_VA_CORE_2X_MCLK:
		return q6afe_port_set_sysclk(port, clk_id,
					     Q6AFE_LPASS_CLK_ATTRIBUTE_COUPLE_NO,
					     Q6AFE_LPASS_CLK_ROOT_DEFAULT,
					     freq, dir);
	case Q6AFE_LPASS_CLK_ID_PRI_TDM_IBIT ... Q6AFE_LPASS_CLK_ID_QUIN_TDM_EBIT:
		return q6afe_port_set_sysclk(port, clk_id,
					     Q6AFE_LPASS_CLK_ATTRIBUTE_INVERT_COUPLE_NO,
					     Q6AFE_LPASS_CLK_ROOT_DEFAULT,
					     freq, dir);
	}

	return 0;
}

static const struct snd_soc_dapm_route q6afe_dapm_routes[] = {
	{"HDMI Playback", NULL, "HDMI_RX"},
	{"DISPLAY_PORT_RX_0 Playback", NULL, "DISPLAY_PORT_RX"},
	{"Slimbus Playback", NULL, "SLIMBUS_0_RX"},
	{"Slimbus1 Playback", NULL, "SLIMBUS_1_RX"},
	{"Slimbus2 Playback", NULL, "SLIMBUS_2_RX"},
	{"Slimbus3 Playback", NULL, "SLIMBUS_3_RX"},
	{"Slimbus4 Playback", NULL, "SLIMBUS_4_RX"},
	{"Slimbus5 Playback", NULL, "SLIMBUS_5_RX"},
	{"Slimbus6 Playback", NULL, "SLIMBUS_6_RX"},
	{"Slimbus7 Playback", NULL, "SLIMBUS_7_RX"},

	{"SLIMBUS_0_TX", NULL, "Slimbus Capture"},
	{"SLIMBUS_1_TX", NULL, "Slimbus1 Capture"},
	{"SLIMBUS_2_TX", NULL, "Slimbus2 Capture"},
	{"SLIMBUS_3_TX", NULL, "Slimbus3 Capture"},
	{"SLIMBUS_4_TX", NULL, "Slimbus4 Capture"},
	{"SLIMBUS_5_TX", NULL, "Slimbus5 Capture"},
	{"SLIMBUS_6_TX", NULL, "Slimbus6 Capture"},
	{"SLIMBUS_7_TX", NULL, "Slimbus7 Capture"},

	{"Primary MI2S Playback", NULL, "PRI_MI2S_RX"},
	{"Secondary MI2S Playback", NULL, "SEC_MI2S_RX"},
	{"Tertiary MI2S Playback", NULL, "TERT_MI2S_RX"},
	{"Quaternary MI2S Playback", NULL, "QUAT_MI2S_RX"},
	{"Quinary MI2S Playback", NULL, "QUIN_MI2S_RX"},
	{"Senary MI2S Playback", NULL, "SEN_MI2S_RX"},

	{"Primary TDM0 Playback", NULL, "PRIMARY_TDM_RX_0"},
	{"Primary TDM1 Playback", NULL, "PRIMARY_TDM_RX_1"},
	{"Primary TDM2 Playback", NULL, "PRIMARY_TDM_RX_2"},
	{"Primary TDM3 Playback", NULL, "PRIMARY_TDM_RX_3"},
	{"Primary TDM4 Playback", NULL, "PRIMARY_TDM_RX_4"},
	{"Primary TDM5 Playback", NULL, "PRIMARY_TDM_RX_5"},
	{"Primary TDM6 Playback", NULL, "PRIMARY_TDM_RX_6"},
	{"Primary TDM7 Playback", NULL, "PRIMARY_TDM_RX_7"},

	{"Secondary TDM0 Playback", NULL, "SEC_TDM_RX_0"},
	{"Secondary TDM1 Playback", NULL, "SEC_TDM_RX_1"},
	{"Secondary TDM2 Playback", NULL, "SEC_TDM_RX_2"},
	{"Secondary TDM3 Playback", NULL, "SEC_TDM_RX_3"},
	{"Secondary TDM4 Playback", NULL, "SEC_TDM_RX_4"},
	{"Secondary TDM5 Playback", NULL, "SEC_TDM_RX_5"},
	{"Secondary TDM6 Playback", NULL, "SEC_TDM_RX_6"},
	{"Secondary TDM7 Playback", NULL, "SEC_TDM_RX_7"},

	{"Tertiary TDM0 Playback", NULL, "TERT_TDM_RX_0"},
	{"Tertiary TDM1 Playback", NULL, "TERT_TDM_RX_1"},
	{"Tertiary TDM2 Playback", NULL, "TERT_TDM_RX_2"},
	{"Tertiary TDM3 Playback", NULL, "TERT_TDM_RX_3"},
	{"Tertiary TDM4 Playback", NULL, "TERT_TDM_RX_4"},
	{"Tertiary TDM5 Playback", NULL, "TERT_TDM_RX_5"},
	{"Tertiary TDM6 Playback", NULL, "TERT_TDM_RX_6"},
	{"Tertiary TDM7 Playback", NULL, "TERT_TDM_RX_7"},

	{"Quaternary TDM0 Playback", NULL, "QUAT_TDM_RX_0"},
	{"Quaternary TDM1 Playback", NULL, "QUAT_TDM_RX_1"},
	{"Quaternary TDM2 Playback", NULL, "QUAT_TDM_RX_2"},
	{"Quaternary TDM3 Playback", NULL, "QUAT_TDM_RX_3"},
	{"Quaternary TDM4 Playback", NULL, "QUAT_TDM_RX_4"},
	{"Quaternary TDM5 Playback", NULL, "QUAT_TDM_RX_5"},
	{"Quaternary TDM6 Playback", NULL, "QUAT_TDM_RX_6"},
	{"Quaternary TDM7 Playback", NULL, "QUAT_TDM_RX_7"},

	{"Quinary TDM0 Playback", NULL, "QUIN_TDM_RX_0"},
	{"Quinary TDM1 Playback", NULL, "QUIN_TDM_RX_1"},
	{"Quinary TDM2 Playback", NULL, "QUIN_TDM_RX_2"},
	{"Quinary TDM3 Playback", NULL, "QUIN_TDM_RX_3"},
	{"Quinary TDM4 Playback", NULL, "QUIN_TDM_RX_4"},
	{"Quinary TDM5 Playback", NULL, "QUIN_TDM_RX_5"},
	{"Quinary TDM6 Playback", NULL, "QUIN_TDM_RX_6"},
	{"Quinary TDM7 Playback", NULL, "QUIN_TDM_RX_7"},

	{"PRIMARY_TDM_TX_0", NULL, "Primary TDM0 Capture"},
	{"PRIMARY_TDM_TX_1", NULL, "Primary TDM1 Capture"},
	{"PRIMARY_TDM_TX_2", NULL, "Primary TDM2 Capture"},
	{"PRIMARY_TDM_TX_3", NULL, "Primary TDM3 Capture"},
	{"PRIMARY_TDM_TX_4", NULL, "Primary TDM4 Capture"},
	{"PRIMARY_TDM_TX_5", NULL, "Primary TDM5 Capture"},
	{"PRIMARY_TDM_TX_6", NULL, "Primary TDM6 Capture"},
	{"PRIMARY_TDM_TX_7", NULL, "Primary TDM7 Capture"},

	{"SEC_TDM_TX_0", NULL, "Secondary TDM0 Capture"},
	{"SEC_TDM_TX_1", NULL, "Secondary TDM1 Capture"},
	{"SEC_TDM_TX_2", NULL, "Secondary TDM2 Capture"},
	{"SEC_TDM_TX_3", NULL, "Secondary TDM3 Capture"},
	{"SEC_TDM_TX_4", NULL, "Secondary TDM4 Capture"},
	{"SEC_TDM_TX_5", NULL, "Secondary TDM5 Capture"},
	{"SEC_TDM_TX_6", NULL, "Secondary TDM6 Capture"},
	{"SEC_TDM_TX_7", NULL, "Secondary TDM7 Capture"},

	{"TERT_TDM_TX_0", NULL, "Tertiary TDM0 Capture"},
	{"TERT_TDM_TX_1", NULL, "Tertiary TDM1 Capture"},
	{"TERT_TDM_TX_2", NULL, "Tertiary TDM2 Capture"},
	{"TERT_TDM_TX_3", NULL, "Tertiary TDM3 Capture"},
	{"TERT_TDM_TX_4", NULL, "Tertiary TDM4 Capture"},
	{"TERT_TDM_TX_5", NULL, "Tertiary TDM5 Capture"},
	{"TERT_TDM_TX_6", NULL, "Tertiary TDM6 Capture"},
	{"TERT_TDM_TX_7", NULL, "Tertiary TDM7 Capture"},

	{"QUAT_TDM_TX_0", NULL, "Quaternary TDM0 Capture"},
	{"QUAT_TDM_TX_1", NULL, "Quaternary TDM1 Capture"},
	{"QUAT_TDM_TX_2", NULL, "Quaternary TDM2 Capture"},
	{"QUAT_TDM_TX_3", NULL, "Quaternary TDM3 Capture"},
	{"QUAT_TDM_TX_4", NULL, "Quaternary TDM4 Capture"},
	{"QUAT_TDM_TX_5", NULL, "Quaternary TDM5 Capture"},
	{"QUAT_TDM_TX_6", NULL, "Quaternary TDM6 Capture"},
	{"QUAT_TDM_TX_7", NULL, "Quaternary TDM7 Capture"},

	{"QUIN_TDM_TX_0", NULL, "Quinary TDM0 Capture"},
	{"QUIN_TDM_TX_1", NULL, "Quinary TDM1 Capture"},
	{"QUIN_TDM_TX_2", NULL, "Quinary TDM2 Capture"},
	{"QUIN_TDM_TX_3", NULL, "Quinary TDM3 Capture"},
	{"QUIN_TDM_TX_4", NULL, "Quinary TDM4 Capture"},
	{"QUIN_TDM_TX_5", NULL, "Quinary TDM5 Capture"},
	{"QUIN_TDM_TX_6", NULL, "Quinary TDM6 Capture"},
	{"QUIN_TDM_TX_7", NULL, "Quinary TDM7 Capture"},

	{"TERT_MI2S_TX", NULL, "Tertiary MI2S Capture"},
	{"PRI_MI2S_TX", NULL, "Primary MI2S Capture"},
	{"SEC_MI2S_TX", NULL, "Secondary MI2S Capture"},
	{"QUAT_MI2S_TX", NULL, "Quaternary MI2S Capture"},
	{"QUIN_MI2S_TX", NULL, "Quinary MI2S Capture"},
	{"SEN_MI2S_TX", NULL, "Senary MI2S Capture"},

	{"WSA_CODEC_DMA_RX_0 Playback", NULL, "WSA_CODEC_DMA_RX_0"},
	{"WSA_CODEC_DMA_TX_0", NULL, "WSA_CODEC_DMA_TX_0 Capture"},
	{"WSA_CODEC_DMA_RX_1 Playback", NULL, "WSA_CODEC_DMA_RX_1"},
	{"WSA_CODEC_DMA_TX_1", NULL, "WSA_CODEC_DMA_TX_1 Capture"},
	{"WSA_CODEC_DMA_TX_2", NULL, "WSA_CODEC_DMA_TX_2 Capture"},
	{"VA_CODEC_DMA_TX_0", NULL, "VA_CODEC_DMA_TX_0 Capture"},
	{"VA_CODEC_DMA_TX_1", NULL, "VA_CODEC_DMA_TX_1 Capture"},
	{"VA_CODEC_DMA_TX_2", NULL, "VA_CODEC_DMA_TX_2 Capture"},
	{"RX_CODEC_DMA_RX_0 Playback", NULL, "RX_CODEC_DMA_RX_0"},
	{"TX_CODEC_DMA_TX_0", NULL, "TX_CODEC_DMA_TX_0 Capture"},
	{"RX_CODEC_DMA_RX_1 Playback", NULL, "RX_CODEC_DMA_RX_1"},
	{"TX_CODEC_DMA_TX_1", NULL, "TX_CODEC_DMA_TX_1 Capture"},
	{"RX_CODEC_DMA_RX_2 Playback", NULL, "RX_CODEC_DMA_RX_2"},
	{"TX_CODEC_DMA_TX_2", NULL, "TX_CODEC_DMA_TX_2 Capture"},
	{"RX_CODEC_DMA_RX_3 Playback", NULL, "RX_CODEC_DMA_RX_3"},
	{"TX_CODEC_DMA_TX_3", NULL, "TX_CODEC_DMA_TX_3 Capture"},
	{"RX_CODEC_DMA_RX_4 Playback", NULL, "RX_CODEC_DMA_RX_4"},
	{"TX_CODEC_DMA_TX_4", NULL, "TX_CODEC_DMA_TX_4 Capture"},
	{"RX_CODEC_DMA_RX_5 Playback", NULL, "RX_CODEC_DMA_RX_5"},
	{"TX_CODEC_DMA_TX_5", NULL, "TX_CODEC_DMA_TX_5 Capture"},
	{"RX_CODEC_DMA_RX_6 Playback", NULL, "RX_CODEC_DMA_RX_6"},
	{"RX_CODEC_DMA_RX_7 Playback", NULL, "RX_CODEC_DMA_RX_7"},

	/* USB playback AFE port receives data for playback, hence use the RX port */
	{"USB Playback", NULL, "USB_RX"},
	{"USB_TX", NULL, "USB Capture"},
	{"INCALL_RECORD_RX", NULL, "Voice Downlink Capture"},
	{"INCALL_RECORD_TX", NULL, "Voice Uplink Capture"},
	{"Voice Playback", NULL, "VOICE_PLAYBACK_TX"},
	{"Voice2 Playback", NULL, "VOICE2_PLAYBACK_TX"},
	{"AFE_LOOPBACK_TX", NULL, "AFE Loopback Capture"},

	{"LPI RX0 MI2S Playback", NULL, "LPI_MI2S_RX_0"},
	{"LPI_MI2S_TX_0", NULL, "LPI TX0 MI2S Capture"},
	{"LPI RX1 MI2S Playback", NULL, "LPI_MI2S_RX_1"},
	{"LPI_MI2S_TX_1", NULL, "LPI TX1 MI2S Capture"},
	{"LPI RX2 MI2S Playback", NULL, "LPI_MI2S_RX_2"},
	{"LPI_MI2S_TX_2", NULL, "LPI TX2 MI2S Capture"},
	{"LPI RX3 MI2S Playback", NULL, "LPI_MI2S_RX_3"},
	{"LPI_MI2S_TX_3", NULL, "LPI TX3 MI2S Capture"},
	{"LPI RX4 MI2S Playback", NULL, "LPI_MI2S_RX_4"},
	{"LPI_MI2S_TX_4", NULL, "LPI TX4 MI2S Capture"},
	{"LPI RX5 MI2S Playback", NULL, "LPI_MI2S_RX_5"},
	{"LPI_MI2S_TX_5", NULL, "LPI TX5 MI2S Capture"},
	{"LPI RX6 MI2S Playback", NULL, "LPI_MI2S_RX_6"},
	{"LPI_MI2S_TX_6", NULL, "LPI TX6 MI2S Capture"},
};

static int msm_dai_q6_dai_probe(struct snd_soc_dai *dai)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);
	struct q6afe_port *port;
	int ret = 0;

	port = q6afe_port_get_from_id(dai->dev, dai->id);
	if (IS_ERR(port)) {
		dev_err(dai->dev, "Unable to get afe port\n");
		return -EINVAL;
	}
	dai_data->port[dai->id] = port;

	if (q6afe_is_oneplus_sm8150_bt(dai)) {
		if (dai->id == SLIMBUS_7_RX)
			ret = snd_soc_add_dai_controls(dai, q6afe_a2dp_rx_controls,
						      ARRAY_SIZE(q6afe_a2dp_rx_controls));
		else
			ret = snd_soc_add_dai_controls(dai, &q6afe_a2dp_tx_control, 1);
	}
	if (ret) {
		q6afe_port_put(port);
		dai_data->port[dai->id] = NULL;
	}
	return ret;
}

static int msm_dai_q6_dai_remove(struct snd_soc_dai *dai)
{
	struct q6afe_dai_data *dai_data = dev_get_drvdata(dai->dev);

	q6afe_port_put(dai_data->port[dai->id]);
	dai_data->port[dai->id] = NULL;

	return 0;
}

static const struct snd_soc_dai_ops q6afe_usb_ops = {
	.probe		= msm_dai_q6_dai_probe,
	.prepare	= q6afe_dai_prepare,
	.hw_params	= q6afe_usb_hw_params,
	/*
	 * Shutdown callback required to stop the USB AFE port, which is enabled
	 * by the prepare() stage.  This stops the audio traffic on the USB AFE
	 * port on the Q6DSP.
	 */
	.shutdown	= q6afe_dai_shutdown,
	/*
	 * Startup callback not needed, as AFE port start command passes the PCM
	 * parameters within the AFE command, which is provided by the PCM core
	 * during the prepare() stage.
	 */
};

static int q6afe_record_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params,
				  struct snd_soc_dai *dai)
{
	struct q6afe_dai_data *data = dev_get_drvdata(dai->dev);

	q6afe_record_port_prepare(data->port[dai->id], params_rate(params),
				  params_channels(params));
	return 0;
}

static const struct snd_soc_dai_ops q6record_ops = {
	.probe		= msm_dai_q6_dai_probe,
	.remove		= msm_dai_q6_dai_remove,
	.prepare	= q6afe_dai_prepare,
	.hw_params	= q6afe_record_hw_params,
	.shutdown	= q6afe_dai_shutdown,
};

#define Q6AFE_RECORD_DAI(port, stream) {				\
	.capture = {							\
		.stream_name = stream,					\
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |	\
			 SNDRV_PCM_RATE_48000,				\
		.formats = SNDRV_PCM_FMTBIT_S16_LE,			\
		.channels_min = 1,					\
		.channels_max = 2,					\
		.rate_min = 8000,					\
		.rate_max = 48000,					\
	},								\
	.id = port,							\
	.name = #port,							\
	.ops = &q6record_ops,						\
}

#define Q6AFE_VOICE_PLAYBACK_DAI(port, stream) {			\
	.playback = {							\
		.stream_name = stream,					\
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |	\
			 SNDRV_PCM_RATE_48000,				\
		.formats = SNDRV_PCM_FMTBIT_S16_LE,			\
		.channels_min = 1,					\
		.channels_max = 2,					\
		.rate_min = 8000,					\
		.rate_max = 48000,					\
	},								\
	.id = port,							\
	.name = #port,							\
	.ops = &q6record_ops,						\
}

static const struct snd_soc_dai_ops q6afe_loopback_ops = {
};

static const struct snd_soc_dai_driver q6afe_record_dais[] = {
	Q6AFE_RECORD_DAI(VOICE_RECORD_RX, "Voice Downlink Capture"),
	Q6AFE_RECORD_DAI(VOICE_RECORD_TX, "Voice Uplink Capture"),
	Q6AFE_VOICE_PLAYBACK_DAI(VOICE_PLAYBACK_TX, "Voice Playback"),
	Q6AFE_VOICE_PLAYBACK_DAI(VOICE2_PLAYBACK_TX, "Voice2 Playback"),
	{
		.capture = {
			.stream_name = "AFE Loopback Capture",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_11025 |
				 SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_22050 |
				 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
				 SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_96000 |
				 SNDRV_PCM_RATE_192000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
				   SNDRV_PCM_FMTBIT_S24_3LE | SNDRV_PCM_FMTBIT_S32_LE,
			.channels_min = 1,
			.channels_max = 8,
			.rate_min = 8000,
			.rate_max = 192000,
		},
		.id = AFE_LOOPBACK_TX,
		.name = "AFE_LOOPBACK_TX",
		.ops = &q6afe_loopback_ops,
	},
};

static const struct snd_soc_dai_ops q6hdmi_ops = {
	.probe			= msm_dai_q6_dai_probe,
	.remove			= msm_dai_q6_dai_remove,
	.prepare		= q6afe_dai_prepare,
	.hw_params		= q6hdmi_hw_params,
	.shutdown		= q6afe_dai_shutdown,
};

static const struct snd_soc_dai_ops q6i2s_ops = {
	.probe			= msm_dai_q6_dai_probe,
	.remove			= msm_dai_q6_dai_remove,
	.prepare		= q6afe_dai_prepare,
	.hw_params		= q6i2s_hw_params,
	.set_fmt		= q6i2s_set_fmt,
	.shutdown		= q6afe_dai_shutdown,
	.set_sysclk		= q6afe_mi2s_set_sysclk,
};

static const struct snd_soc_dai_ops q6slim_ops = {
	.probe			= msm_dai_q6_dai_probe,
	.remove			= msm_dai_q6_dai_remove,
	.prepare		= q6afe_dai_prepare,
	.hw_params		= q6slim_hw_params,
	.shutdown		= q6afe_dai_shutdown,
	.set_channel_map	= q6slim_set_channel_map,
};

static const struct snd_soc_dai_ops q6tdm_ops = {
	.probe			= msm_dai_q6_dai_probe,
	.remove			= msm_dai_q6_dai_remove,
	.prepare		= q6afe_dai_prepare,
	.shutdown		= q6afe_dai_shutdown,
	.set_sysclk		= q6afe_mi2s_set_sysclk,
	.set_tdm_slot		= q6tdm_set_tdm_slot,
	.set_channel_map	= q6tdm_set_channel_map,
	.hw_params		= q6tdm_hw_params,
};

static const struct snd_soc_dai_ops q6dma_ops = {
	.probe			= msm_dai_q6_dai_probe,
	.remove			= msm_dai_q6_dai_remove,
	.prepare		= q6afe_dai_prepare,
	.shutdown		= q6afe_dai_shutdown,
	.set_sysclk		= q6afe_mi2s_set_sysclk,
	.set_channel_map	= q6dma_set_channel_map,
	.hw_params		= q6dma_hw_params,
};

static const struct snd_soc_dapm_widget q6afe_dai_widgets[] = {
	SND_SOC_DAPM_AIF_IN("HDMI_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SLIMBUS_0_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SLIMBUS_1_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SLIMBUS_2_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SLIMBUS_3_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SLIMBUS_4_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SLIMBUS_5_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SLIMBUS_6_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SLIMBUS_7_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SLIMBUS_0_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SLIMBUS_1_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SLIMBUS_2_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SLIMBUS_3_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SLIMBUS_4_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SLIMBUS_5_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SLIMBUS_6_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SLIMBUS_7_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SEN_MI2S_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SEN_MI2S_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUIN_MI2S_RX", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUIN_MI2S_TX", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUAT_MI2S_RX", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUAT_MI2S_TX", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("TERT_MI2S_RX", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TERT_MI2S_TX", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SEC_MI2S_RX", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SEC_MI2S_TX", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SEC_MI2S_RX_SD1",
			"Secondary MI2S Playback SD1",
			0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("PRI_MI2S_RX", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("PRI_MI2S_TX", NULL,
						0, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_AIF_IN("PRIMARY_TDM_RX_0", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("PRIMARY_TDM_RX_1", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("PRIMARY_TDM_RX_2", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("PRIMARY_TDM_RX_3", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("PRIMARY_TDM_RX_4", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("PRIMARY_TDM_RX_5", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("PRIMARY_TDM_RX_6", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("PRIMARY_TDM_RX_7", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("PRIMARY_TDM_TX_0", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("PRIMARY_TDM_TX_1", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("PRIMARY_TDM_TX_2", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("PRIMARY_TDM_TX_3", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("PRIMARY_TDM_TX_4", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("PRIMARY_TDM_TX_5", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("PRIMARY_TDM_TX_6", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("PRIMARY_TDM_TX_7", NULL,
						0, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_AIF_IN("SEC_TDM_RX_0", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SEC_TDM_RX_1", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SEC_TDM_RX_2", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SEC_TDM_RX_3", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SEC_TDM_RX_4", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SEC_TDM_RX_5", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SEC_TDM_RX_6", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("SEC_TDM_RX_7", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SEC_TDM_TX_0", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SEC_TDM_TX_1", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SEC_TDM_TX_2", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SEC_TDM_TX_3", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SEC_TDM_TX_4", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SEC_TDM_TX_5", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SEC_TDM_TX_6", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SEC_TDM_TX_7", NULL,
						0, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_AIF_IN("TERT_TDM_RX_0", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("TERT_TDM_RX_1", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("TERT_TDM_RX_2", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("TERT_TDM_RX_3", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("TERT_TDM_RX_4", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("TERT_TDM_RX_5", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("TERT_TDM_RX_6", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("TERT_TDM_RX_7", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TERT_TDM_TX_0", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TERT_TDM_TX_1", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TERT_TDM_TX_2", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TERT_TDM_TX_3", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TERT_TDM_TX_4", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TERT_TDM_TX_5", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TERT_TDM_TX_6", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TERT_TDM_TX_7", NULL,
						0, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_AIF_IN("QUAT_TDM_RX_0", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUAT_TDM_RX_1", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUAT_TDM_RX_2", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUAT_TDM_RX_3", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUAT_TDM_RX_4", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUAT_TDM_RX_5", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUAT_TDM_RX_6", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUAT_TDM_RX_7", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUAT_TDM_TX_0", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUAT_TDM_TX_1", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUAT_TDM_TX_2", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUAT_TDM_TX_3", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUAT_TDM_TX_4", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUAT_TDM_TX_5", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUAT_TDM_TX_6", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUAT_TDM_TX_7", NULL,
						0, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_AIF_IN("QUIN_TDM_RX_0", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUIN_TDM_RX_1", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUIN_TDM_RX_2", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUIN_TDM_RX_3", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUIN_TDM_RX_4", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUIN_TDM_RX_5", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUIN_TDM_RX_6", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("QUIN_TDM_RX_7", NULL,
			     0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUIN_TDM_TX_0", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUIN_TDM_TX_1", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUIN_TDM_TX_2", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUIN_TDM_TX_3", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUIN_TDM_TX_4", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUIN_TDM_TX_5", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUIN_TDM_TX_6", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("QUIN_TDM_TX_7", NULL,
						0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("DISPLAY_PORT_RX", "NULL", 0, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_AIF_IN("WSA_CODEC_DMA_RX_0", "NULL",
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("WSA_CODEC_DMA_TX_0", "NULL",
		 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("WSA_CODEC_DMA_RX_1", "NULL",
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("WSA_CODEC_DMA_TX_1", "NULL",
		 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("WSA_CODEC_DMA_TX_2", "NULL",
		 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("VA_CODEC_DMA_TX_0", "NULL",
		 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("VA_CODEC_DMA_TX_1", "NULL",
		 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("VA_CODEC_DMA_TX_2", "NULL",
		 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("RX_CODEC_DMA_RX_0", "NULL",
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TX_CODEC_DMA_TX_0", "NULL",
		 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("RX_CODEC_DMA_RX_1", "NULL",
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TX_CODEC_DMA_TX_1", "NULL",
		 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("RX_CODEC_DMA_RX_2", "NULL",
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TX_CODEC_DMA_TX_2", "NULL",
		 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("RX_CODEC_DMA_RX_3", "NULL",
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TX_CODEC_DMA_TX_3", "NULL",
		 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("RX_CODEC_DMA_RX_4", "NULL",
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TX_CODEC_DMA_TX_4", "NULL",
		 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("RX_CODEC_DMA_RX_5", "NULL",
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TX_CODEC_DMA_TX_5", "NULL",
		 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("RX_CODEC_DMA_RX_6", "NULL",
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("RX_CODEC_DMA_RX_7", "NULL",
		0, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_AIF_IN("USB_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("USB_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("INCALL_RECORD_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("INCALL_RECORD_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("VOICE_PLAYBACK_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("VOICE2_PLAYBACK_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("AFE_LOOPBACK_TX", NULL, 0, SND_SOC_NOPM, 0, 0),

	SND_SOC_DAPM_AIF_IN("LPI_MI2S_RX_0", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("LPI_MI2S_TX_0", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("LPI_MI2S_RX_1", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("LPI_MI2S_TX_1", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("LPI_MI2S_RX_2", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("LPI_MI2S_TX_2", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("LPI_MI2S_RX_3", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("LPI_MI2S_TX_3", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("LPI_MI2S_RX_4", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("LPI_MI2S_TX_4", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("LPI_MI2S_RX_5", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("LPI_MI2S_TX_5", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("LPI_MI2S_RX_6", NULL,
		0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("LPI_MI2S_TX_6", NULL,
		0, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_component_driver q6afe_dai_component = {
	.name		= "q6afe-dai-component",
	.dapm_widgets = q6afe_dai_widgets,
	.num_dapm_widgets = ARRAY_SIZE(q6afe_dai_widgets),
	.dapm_routes = q6afe_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(q6afe_dapm_routes),
	.of_xlate_dai_name = q6dsp_audio_ports_of_xlate_dai_name,

};

static void of_q6afe_parse_dai_data(struct device *dev,
				    struct q6afe_dai_data *data)
{
	struct device_node *node;
	int ret;

	for_each_child_of_node(dev->of_node, node) {
		unsigned int lines[Q6AFE_MAX_MI2S_LINES];
		struct q6afe_dai_priv_data *priv;
		int id, i, num_lines;

		ret = of_property_read_u32(node, "reg", &id);
		if (ret || id < 0 || id >= AFE_PORT_MAX) {
			dev_err(dev, "valid dai id not found:%d\n", ret);
			continue;
		}

		switch (id) {
		/* MI2S specific properties */
		case SENARY_MI2S_RX ... SENARY_MI2S_TX:
		case QUINARY_MI2S_RX ... QUINARY_MI2S_TX:
		case PRIMARY_MI2S_RX ... QUATERNARY_MI2S_TX:
		case LPI_MI2S_RX_0 ... LPI_MI2S_TX_4:
		case LPI_MI2S_RX_5 ... LPI_MI2S_TX_6:
			priv = &data->priv[id];
			ret = of_property_read_variable_u32_array(node,
							"qcom,sd-lines",
							lines, 0,
							Q6AFE_MAX_MI2S_LINES);
			if (ret < 0)
				num_lines = 0;
			else
				num_lines = ret;

			priv->sd_line_mask = 0;

			for (i = 0; i < num_lines; i++)
				priv->sd_line_mask |= BIT(lines[i]);

			break;
		case PRIMARY_TDM_RX_0 ... QUINARY_TDM_TX_7:
			priv = &data->priv[id];
			ret = of_property_read_u32(node, "qcom,tdm-sync-mode",
						   &priv->sync_mode);
			if (ret) {
				dev_err(dev, "No Sync mode from DT\n");
				break;
			}
			ret = of_property_read_u32(node, "qcom,tdm-sync-src",
						   &priv->sync_src);
			if (ret) {
				dev_err(dev, "No Sync Src from DT\n");
				break;
			}
			ret = of_property_read_u32(node, "qcom,tdm-data-out",
						   &priv->data_out_enable);
			if (ret) {
				dev_err(dev, "No Data out enable from DT\n");
				break;
			}
			ret = of_property_read_u32(node, "qcom,tdm-invert-sync",
						   &priv->invert_sync);
			if (ret) {
				dev_err(dev, "No Invert sync from DT\n");
				break;
			}
			ret = of_property_read_u32(node, "qcom,tdm-data-delay",
						   &priv->data_delay);
			if (ret) {
				dev_err(dev, "No Data Delay from DT\n");
				break;
			}
			ret = of_property_read_u32(node, "qcom,tdm-data-align",
						   &priv->data_align);
			if (ret) {
				dev_err(dev, "No Data align from DT\n");
				break;
			}
			break;
		default:
			break;
		}
	}
}

static int q6afe_dai_dev_probe(struct platform_device *pdev)
{
	struct q6dsp_audio_port_dai_driver_config cfg;
	struct snd_soc_dai_driver *dais;
	struct q6afe_dai_data *dai_data;
	struct device *dev = &pdev->dev;
	int num_dais;

	dai_data = devm_kzalloc(dev, sizeof(*dai_data), GFP_KERNEL);
	if (!dai_data)
		return -ENOMEM;

	mutex_init(&dai_data->bt_lock);
	dai_data->bt_rx.bit_width = 16;

	dev_set_drvdata(dev, dai_data);
	of_q6afe_parse_dai_data(dev, dai_data);

	cfg.q6hdmi_ops = &q6hdmi_ops;
	cfg.q6slim_ops = &q6slim_ops;
	cfg.q6i2s_ops = &q6i2s_ops;
	cfg.q6tdm_ops = &q6tdm_ops;
	cfg.q6dma_ops = &q6dma_ops;
	cfg.q6usb_ops = &q6afe_usb_ops;
	dais = q6dsp_audio_ports_set_config(dev, &cfg, &num_dais);
	if (IS_ERR(dais))
		return PTR_ERR(dais);

	if (oneplus_sm8150_machine()) {
		int num_record = ARRAY_SIZE(q6afe_record_dais);

		dais = devm_krealloc(dev, dais, array_size(num_dais + num_record, sizeof(*dais)),
				     GFP_KERNEL);
		if (!dais)
			return -ENOMEM;
		memcpy(dais + num_dais, q6afe_record_dais, sizeof(q6afe_record_dais));
		num_dais += num_record;
	}

	return devm_snd_soc_register_component(dev, &q6afe_dai_component, dais, num_dais);
}

#ifdef CONFIG_OF
static const struct of_device_id q6afe_dai_device_id[2] = {
	{ .compatible = "qcom,q6afe-dais" },
};
MODULE_DEVICE_TABLE(of, q6afe_dai_device_id);
#endif

static struct platform_driver q6afe_dai_platform_driver = {
	.driver = {
		.name = "q6afe-dai",
		.of_match_table = of_match_ptr(q6afe_dai_device_id),
	},
	.probe = q6afe_dai_dev_probe,
};
module_platform_driver(q6afe_dai_platform_driver);

MODULE_DESCRIPTION("Q6 Audio Frontend dai driver");
MODULE_LICENSE("GPL v2");
