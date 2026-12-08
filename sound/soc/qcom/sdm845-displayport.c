// SPDX-License-Identifier: GPL-2.0-only

#include <drm/drm_connector.h>
#include <drm/drm_eld.h>
#include <sound/hdmi-codec.h>
#include <sound/pcm_params.h>

#include "common.h"
#include "qdsp6/q6afe.h"
#include "sdm845-displayport.h"

#define GUAC_DP_MAX_SADS	9
#define GUAC_DP_SAD_BYTES	3
#define GUAC_DP_SPEAKER_BYTES	3
#define GUAC_DP_MAX_ALLOCATION	0x32

static const char * const dp_channel_names[] = {
	"Two", "Three", "Four", "Five", "Six", "Seven", "Eight",
};
static const char * const dp_format_names[] = { "S16_LE", "S24_LE", "S24_3LE" };
static const snd_pcm_format_t dp_formats[] = {
	SNDRV_PCM_FORMAT_S16_LE, SNDRV_PCM_FORMAT_S24_LE, SNDRV_PCM_FORMAT_S24_3LE,
};
static const char * const dp_rate_names[] = {
	"KHZ_48", "KHZ_96", "KHZ_192", "KHZ_32", "KHZ_44P1", "KHZ_88P2", "KHZ_176P4",
};
static const unsigned int dp_rates[] = { 48000, 96000, 192000, 32000, 44100, 88200, 176400 };
static const char * const dp_encoding_names[] = { "LPCM", "Compr" };
static const char * const dp_ack_names[] = { "Disconnect", "Connect", "Ack_Enable" };

static SOC_ENUM_SINGLE_DECL(dp_channels, GUAC_DP_CHANNELS, 0, dp_channel_names);
static SOC_ENUM_SINGLE_DECL(dp_format, GUAC_DP_FORMAT, 0, dp_format_names);
static SOC_ENUM_SINGLE_DECL(dp_rate, GUAC_DP_RATE, 0, dp_rate_names);
static SOC_ENUM_SINGLE_DECL(dp_encoding, GUAC_DP_ENCODING, 0, dp_encoding_names);
static SOC_ENUM_SINGLE_EXT_DECL(dp_ack, dp_ack_names);

static_assert(ARRAY_SIZE(dp_format_names) == ARRAY_SIZE(dp_formats));
static_assert(ARRAY_SIZE(dp_rate_names) == ARRAY_SIZE(dp_rates));

static int guacamole_dp_get_setting(struct snd_kcontrol *control,
				   struct snd_ctl_elem_value *value)
{
	struct guacamole_dp_audio *dp = snd_kcontrol_chip(control);
	const struct soc_enum *setting = (const struct soc_enum *)control->private_value;

	guard(mutex)(&dp->lock);
	value->value.enumerated.item[0] = dp->settings[setting->reg];
	return 0;
}

static int guacamole_dp_put_setting(struct snd_kcontrol *control,
				   struct snd_ctl_elem_value *value)
{
	struct guacamole_dp_audio *dp = snd_kcontrol_chip(control);
	const struct soc_enum *setting = (const struct soc_enum *)control->private_value;
	unsigned int index = value->value.enumerated.item[0];
	bool changed;

	if (index >= setting->items)
		return -EINVAL;

	guard(mutex)(&dp->lock);
	changed = dp->settings[setting->reg] != index;
	dp->settings[setting->reg] = index;
	return changed;
}

static int guacamole_dp_get_allocation(struct snd_kcontrol *control,
				      struct snd_ctl_elem_value *value)
{
	struct guacamole_dp_audio *dp = snd_kcontrol_chip(control);

	guard(mutex)(&dp->lock);
	value->value.integer.value[0] = max(dp->allocation, 0);
	return 0;
}

static int guacamole_dp_put_allocation(struct snd_kcontrol *control,
				      struct snd_ctl_elem_value *value)
{
	struct guacamole_dp_audio *dp = snd_kcontrol_chip(control);
	long allocation = value->value.integer.value[0];
	bool changed;

	if (allocation < 0 || allocation > GUAC_DP_MAX_ALLOCATION)
		return -EINVAL;

	guard(mutex)(&dp->lock);
	changed = dp->allocation != allocation;
	dp->allocation = allocation;
	return changed;
}

static int guacamole_dp_read_edid(struct guacamole_dp_audio *dp, u8 *data)
{
	u8 eld[MAX_ELD_BYTES] = {};
	const u8 *sads;
	size_t audio_bytes;
	int ret;

	ret = snd_soc_hdmi_codec_get_eld(dp->codec, eld, sizeof(eld));
	if (ret)
		return ret;

	sads = drm_eld_sad(eld);
	if (!sads)
		return 0;

	/* TinyALSA reserves the last of its ten descriptors for speakers. */
	audio_bytes = min(drm_eld_sad_count(eld), GUAC_DP_MAX_SADS) * GUAC_DP_SAD_BYTES;
	if (data) {
		memcpy(data, sads, audio_bytes);
		memset(data + audio_bytes, 0, GUAC_DP_SPEAKER_BYTES);
		data[audio_bytes] = drm_eld_get_spk_alloc(eld);
	}
	return audio_bytes + GUAC_DP_SPEAKER_BYTES;
}

static int guacamole_dp_edid_info(struct snd_kcontrol *control,
				  struct snd_ctl_elem_info *info)
{
	int count = guacamole_dp_read_edid(snd_kcontrol_chip(control), NULL);

	if (count < 0)
		return count;
	info->type = SNDRV_CTL_ELEM_TYPE_BYTES;
	info->count = count;
	return 0;
}

static int guacamole_dp_edid_get(struct snd_kcontrol *control,
				 struct snd_ctl_elem_value *value)
{
	int count = guacamole_dp_read_edid(snd_kcontrol_chip(control), value->value.bytes.data);

	return min(count, 0);
}

static int guacamole_dp_type_get(struct snd_kcontrol *control,
				 struct snd_ctl_elem_value *value)
{
	int count = guacamole_dp_read_edid(snd_kcontrol_chip(control), NULL);

	if (count < 0)
		return count;
	value->value.integer.value[0] = count ? 2 : 0;
	return 0;
}

static int guacamole_dp_device_info(struct snd_kcontrol *control,
				    struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = 2;
	info->value.integer.min = 0;
	info->value.integer.max = 1;
	return 0;
}

static int guacamole_dp_device_put(struct snd_kcontrol *control,
				   struct snd_ctl_elem_value *value)
{
	/* This port is the first stream of the single DP transmitter. */
	return (value->value.integer.value[0] || value->value.integer.value[1]) ?
		-EOPNOTSUPP : 0;
}

static int guacamole_dp_ack_put(struct snd_kcontrol *control,
				struct snd_ctl_elem_value *value)
{
	/* DRM's codec shutdown completes the audio engine teardown. */
	return value->value.enumerated.item[0] < ARRAY_SIZE(dp_ack_names) ? 0 : -EINVAL;
}

static const struct snd_kcontrol_new guacamole_dp_controls[] = {
	SOC_ENUM_EXT("Display Port RX Channels", dp_channels,
		     guacamole_dp_get_setting, guacamole_dp_put_setting),
	SOC_ENUM_EXT("Display Port RX Bit Format", dp_format,
		     guacamole_dp_get_setting, guacamole_dp_put_setting),
	SOC_ENUM_EXT("Display Port RX SampleRate", dp_rate,
		     guacamole_dp_get_setting, guacamole_dp_put_setting),
	SOC_ENUM_EXT("Display Port RX Format", dp_encoding,
		     guacamole_dp_get_setting, guacamole_dp_put_setting),
	SOC_SINGLE_EXT("Display Port RX CA", SND_SOC_NOPM, 0, GUAC_DP_MAX_ALLOCATION, 0,
		       guacamole_dp_get_allocation, guacamole_dp_put_allocation),
	SOC_SINGLE_EXT("External Display Type", SND_SOC_NOPM, 0, 2, 0,
		       guacamole_dp_type_get, NULL),
	SOC_ENUM_EXT("External Display Audio Ack", dp_ack, NULL, guacamole_dp_ack_put),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_PCM,
		.name = "Display Port EDID",
		.access = SNDRV_CTL_ELEM_ACCESS_READ | SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.info = guacamole_dp_edid_info,
		.get = guacamole_dp_edid_get,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "External Display Audio Device",
		.info = guacamole_dp_device_info,
		.put = guacamole_dp_device_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Display Port RX DEVICE IDX",
		.info = guacamole_dp_device_info,
		.put = guacamole_dp_device_put,
	},
};

int guacamole_dp_audio_init(struct snd_soc_pcm_runtime *rtd,
			    struct guacamole_dp_audio *dp)
{
	struct snd_card *card = rtd->card->snd_card;
	struct snd_kcontrol *control;
	int i, ret;

	dp->codec = snd_soc_rtd_to_codec(rtd, 0)->component;
	dp->allocation = -1;
	mutex_init(&dp->lock);

	ret = qcom_snd_dp_jack_setup(rtd, &dp->jack, 0);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(guacamole_dp_controls); i++) {
		control = snd_ctl_new1(&guacamole_dp_controls[i], dp);
		if (!control)
			return -ENOMEM;
		ret = snd_ctl_add(card, control);
		if (ret)
			return ret;
	}
	return 0;
}

int guacamole_dp_audio_fixup(struct guacamole_dp_audio *dp,
			     struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *format = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	guard(mutex)(&dp->lock);
	rate->min = rate->max = dp_rates[dp->settings[GUAC_DP_RATE]];
	channels->min = channels->max = dp->settings[GUAC_DP_CHANNELS] + 2;
	snd_mask_none(format);
	snd_mask_set_format(format, dp_formats[dp->settings[GUAC_DP_FORMAT]]);
	return 0;
}

void guacamole_dp_audio_hw_params(struct guacamole_dp_audio *dp, struct snd_soc_dai *dai)
{
	guard(mutex)(&dp->lock);
	q6afe_dai_set_dp_audio_config(dai, dp->settings[GUAC_DP_ENCODING], dp->allocation);
}
