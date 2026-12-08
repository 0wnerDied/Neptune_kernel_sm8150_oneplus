// SPDX-License-Identifier: GPL-2.0-only

#include <dt-bindings/sound/qcom,q6afe.h>
#include <dt-bindings/sound/qcom,q6voice.h>
#include <linux/device.h>
#include <linux/of.h>
#include <linux/uaccess.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "q6afe.h"
#include "q6voice.h"

#define VOICE1 "VoiceMMode1"
#define VOICE2 "VoiceMMode2"
#define VOICE_BOTH_STREAMS (BIT(SNDRV_PCM_STREAM_PLAYBACK) | BIT(SNDRV_PCM_STREAM_CAPTURE))
#define Q6VOICE_IOCTL_LOCAL_HOLD	_IOW('U', 0x00, __u32)

enum q6voice_hold_command {
	Q6VOICE_HOLD_ENTER = 1,
	Q6VOICE_HOLD_LEAVE,
};

static DEFINE_MUTEX(q6voice_pcm_lock); /* Protects duplex prepare and standby state. */
static DEFINE_MUTEX(q6voice_route_lock); /* Orders mixer updates across DPCM graph changes. */
static unsigned int q6voice_prepared[Q6VOICE_MODES];
static unsigned int q6voice_paused[Q6VOICE_MODES];
static bool q6voice_held[Q6VOICE_MODES];
static bool q6voice_external_ec;
static bool q6voice_sidetone;
static unsigned long q6voice_legacy_quat_rx;
static const struct snd_soc_component_driver q6voice_component;

static enum q6voice_mode q6voice_pcm_mode(struct snd_soc_pcm_runtime *rtd)
{
	return snd_soc_rtd_to_cpu(rtd, 0)->id == Q6VOICE_PCM_MMODE1 ?
		Q6VOICE_MMODE1 : Q6VOICE_MMODE2;
}

bool q6voice_is_backend(struct snd_soc_pcm_runtime *be, int stream)
{
	struct snd_soc_dpcm *dpcm;

	snd_soc_dpcm_mutex_assert_held(be);
	for_each_dpcm_fe(be, stream, dpcm)
		if (snd_soc_rtd_to_cpu(dpcm->fe, 0)->component->driver == &q6voice_component)
			return true;
	return false;
}
EXPORT_SYMBOL_GPL(q6voice_is_backend);

static const struct snd_pcm_hardware q6voice_hardware = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_PAUSE | SNDRV_PCM_INFO_RESUME,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
	.rate_min = 8000,
	.rate_max = 16000,
	.channels_min = 1,
	.channels_max = 1,
	.buffer_bytes_max = 8192,
	.period_bytes_min = 2048,
	.period_bytes_max = 4096,
	.periods_min = 2,
	.periods_max = 4,
};

static int q6voice_pcm_open(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	snd_soc_set_runtime_hwparams(substream, &q6voice_hardware);
	return 0;
}

static int q6voice_pcm_new(struct snd_soc_component *component,
			    struct snd_soc_pcm_runtime *rtd)
{
	int stream;

	for (stream = 0; stream <= SNDRV_PCM_STREAM_LAST; stream++) {
		rtd->pcm->streams[stream].substream->hw_no_buffer = 1;
		rtd->dai_link->trigger[stream] = SND_SOC_DPCM_TRIGGER_POST;
	}
	rtd->dai_link->ignore_pmdown_time = 1;
	return 0;
}

static int q6voice_pcm_endpoint(struct snd_soc_pcm_runtime *fe, int stream,
				 struct q6voice_endpoint *endpoint)
{
	struct snd_soc_dpcm *dpcm;
	int port;

	snd_soc_dpcm_mutex_assert_held(fe);
	for_each_dpcm_be(fe, stream, dpcm) {
		struct snd_soc_pcm_runtime *be = dpcm->be;
		const struct snd_pcm_hw_params *params = &be->dpcm[stream].hw_params;

		switch (be->dpcm[stream].state) {
		case SND_SOC_DPCM_STATE_PREPARE:
		case SND_SOC_DPCM_STATE_START:
		case SND_SOC_DPCM_STATE_STOP:
		case SND_SOC_DPCM_STATE_PAUSED:
		case SND_SOC_DPCM_STATE_SUSPEND:
			break;
		default:
			continue;
		}
		if (endpoint->rate)
			return -EBUSY;
		port = q6afe_get_port_id(snd_soc_rtd_to_cpu(be, 0)->id);
		if (port < 0)
			return port;

		*endpoint = (struct q6voice_endpoint) {
			.port = port,
			.channels = params_channels(params),
			.bits = params_width(params),
			.rate = params_rate(params),
		};
	}
	return endpoint->rate ? 0 : -ENOLINK;
}

static int q6voice_pcm_apply(struct snd_soc_pcm_runtime *fe, enum q6voice_mode mode,
			     bool routing)
{
	struct q6voice_route route = {};
	int ret;

	ret = q6voice_pcm_endpoint(fe, SNDRV_PCM_STREAM_PLAYBACK, &route.rx);
	if (!ret)
		ret = q6voice_pcm_endpoint(fe, SNDRV_PCM_STREAM_CAPTURE, &route.tx);
	/* The HAL replaces the playback and capture switches independently. */
	if (routing && (ret == -ENOLINK || ret == -EBUSY))
		return 0;
	if (ret)
		return ret;

	route.external_ec = q6voice_external_ec &&
			    route.rx.port == q6afe_get_port_id(QUATERNARY_MI2S_RX);
	if (routing)
		return q6voice_route_resume(mode, &route, q6voice_paused[mode]);
	return q6voice_start(mode, &route);
}

static int q6voice_pcm_prepare(struct snd_soc_component *component,
				struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *fe = snd_soc_substream_to_rtd(substream);
	enum q6voice_mode mode = q6voice_pcm_mode(fe);
	unsigned int stream = BIT(substream->stream);
	int ret;

	guard(mutex)(&q6voice_pcm_lock);
	if (!q6voice_held[mode] && (q6voice_prepared[mode] | stream) == VOICE_BOTH_STREAMS) {
		ret = q6voice_pcm_apply(fe, mode, false);
		if (ret)
			return ret;
	}
	q6voice_prepared[mode] |= stream;
	return 0;
}

static int q6voice_pcm_hw_free(struct snd_soc_component *component,
				struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	enum q6voice_mode mode = q6voice_pcm_mode(rtd);

	guard(mutex)(&q6voice_pcm_lock);
	q6voice_prepared[mode] &= ~BIT(substream->stream);
	q6voice_paused[mode] &= ~BIT(substream->stream);
	if (!q6voice_prepared[mode])
		q6voice_held[mode] = false;
	return q6voice_stop(mode);
}

static int q6voice_pcm_user_ioctl(struct snd_soc_component *component,
				    struct snd_pcm_substream *substream,
				    unsigned int cmd, void __user *arg)
{
	struct snd_soc_pcm_runtime *fe = snd_soc_substream_to_rtd(substream);
	enum q6voice_mode mode = q6voice_pcm_mode(fe);
	u32 command;
	bool hold;
	int ret = 0;

	if (cmd != Q6VOICE_IOCTL_LOCAL_HOLD)
		return -ENOTTY;
	if (get_user(command, (u32 __user *)arg))
		return -EFAULT;
	if (command != Q6VOICE_HOLD_ENTER && command != Q6VOICE_HOLD_LEAVE)
		return -EINVAL;

	hold = command == Q6VOICE_HOLD_ENTER;
	snd_soc_dpcm_mutex_lock(fe);
	scoped_guard(mutex, &q6voice_pcm_lock) {
		if (hold == q6voice_held[mode])
			goto unlock;
		if (q6voice_prepared[mode] != VOICE_BOTH_STREAMS) {
			ret = -EBADFD;
			goto unlock;
		}
		if (hold) {
			ret = q6voice_stop(mode);
		} else {
			ret = q6voice_pcm_apply(fe, mode, false);
			if (!ret && q6voice_paused[mode]) {
				ret = q6voice_standby(mode, true);
				if (ret)
					q6voice_stop(mode);
			}
		}
		if (!ret)
			q6voice_held[mode] = hold;
	}
unlock:
	snd_soc_dpcm_mutex_unlock(fe);
	return ret;
}

static int q6voice_pcm_trigger(struct snd_soc_component *component,
				struct snd_pcm_substream *substream, int cmd)
{
	enum q6voice_mode mode = q6voice_pcm_mode(snd_soc_substream_to_rtd(substream));
	unsigned int stream = BIT(substream->stream);
	unsigned int paused;
	int ret = 0;

	guard(mutex)(&q6voice_pcm_lock);
	paused = q6voice_paused[mode];
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_STOP:
		return 0;
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		if (!paused)
			ret = q6voice_standby(mode, true);
		if (!ret)
			q6voice_paused[mode] |= stream;
		return ret;
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
	case SNDRV_PCM_TRIGGER_RESUME:
		if (paused == stream)
			ret = q6voice_standby(mode, false);
		if (!ret)
			q6voice_paused[mode] &= ~stream;
		return ret;
	default:
		return -EINVAL;
	}
}

static int q6voice_control_info(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = 3;
	info->value.integer.min = -1;
	info->value.integer.max = U32_MAX;
	return 0;
}

static int q6voice_control_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *value)
{
	return q6voice_get_control(kcontrol->private_value, value->value.integer.value);
}

static int q6voice_control_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *value)
{
	enum q6voice_control control = kcontrol->private_value;
	const long *args = value->value.integer.value;

	if (args[0] < 0 || args[0] > (control == Q6VOICE_RX_GAIN ? U16_MAX : 1) ||
	    args[1] < -1 || args[1] > U32_MAX || args[2] < 0 || args[2] > Q6VOICE_MAX_RAMP_MS)
		return -EINVAL;
	return q6voice_set_control(control, args[1], args[0], args[2]);
}

static int q6voice_version_info(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_BYTES;
	info->count = Q6VOICE_VERSION_SIZE;
	return 0;
}

static int q6voice_version_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *value)
{
	return q6voice_get_version(value->value.bytes.data);
}

static int q6voice_tty_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	const struct soc_enum *e = (const void *)kcontrol->private_value;

	value->value.enumerated.item[0] = snd_soc_enum_val_to_item(e, q6voice_get_tty());
	return 0;
}

static int q6voice_tty_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	const struct soc_enum *e = (const void *)kcontrol->private_value;
	unsigned int item = value->value.enumerated.item[0];

	if (item >= e->items)
		return -EINVAL;
	return q6voice_set_tty(snd_soc_enum_item_to_val(e, item));
}

static int q6voice_ec_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	guard(mutex)(&q6voice_pcm_lock);
	value->value.enumerated.item[0] = q6voice_external_ec;
	return 0;
}

static int q6voice_ec_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	unsigned int item = value->value.enumerated.item[0];
	bool changed;

	if (item > 1)
		return -EINVAL;
	guard(mutex)(&q6voice_pcm_lock);
	changed = q6voice_external_ec != item;
	q6voice_external_ec = item;
	return changed;
}

static int q6voice_record_info(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_info *info)
{
	bool channels = kcontrol->private_value == Q6VOICE_RECORD_CHANNELS;

	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = 1;
	info->value.integer.min = channels ? 1 : -1;
	info->value.integer.max = channels ? 2 : U32_MAX;
	return 0;
}

static int q6voice_record_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *value)
{
	value->value.integer.value[0] = q6voice_record_get_control(kcontrol->private_value);
	return 0;
}

static int q6voice_record_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *value)
{
	return q6voice_record_set_control(kcontrol->private_value, value->value.integer.value[0]);
}

static int q6voice_sidetone_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *value)
{
	guard(mutex)(&q6voice_pcm_lock);
	value->value.integer.value[0] = q6voice_sidetone;
	return 0;
}

static int q6voice_sidetone_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *value)
{
	long enable = value->value.integer.value[0];
	bool changed;

	if (enable < 0 || enable > 1)
		return -EINVAL;

	guard(mutex)(&q6voice_pcm_lock);
	changed = q6voice_sidetone != (bool)enable;
	q6voice_sidetone = enable;
	return changed;
}

static int q6voice_legacy_quat_rx_get(struct snd_kcontrol *kcontrol,
				      struct snd_ctl_elem_value *value)
{
	unsigned long mask = kcontrol->private_value;

	guard(mutex)(&q6voice_pcm_lock);
	value->value.integer.value[0] = !!(q6voice_legacy_quat_rx & mask);
	return 0;
}

static int q6voice_legacy_quat_rx_put(struct snd_kcontrol *kcontrol,
				      struct snd_ctl_elem_value *value)
{
	unsigned long mask = kcontrol->private_value;
	long enable = value->value.integer.value[0];
	bool changed;

	if (enable < 0 || enable > 1)
		return -EINVAL;

	guard(mutex)(&q6voice_pcm_lock);
	changed = !!(q6voice_legacy_quat_rx & mask) != (bool)enable;
	if (enable)
		q6voice_legacy_quat_rx |= mask;
	else
		q6voice_legacy_quat_rx &= ~mask;
	return changed;
}

static const char * const q6voice_tty_modes[] = { "OFF", "HCO", "VCO", "FULL" };
static const char * const q6voice_ec_sources[] = { "NONE", "QUAT_MI2S_RX" };

static SOC_ENUM_SINGLE_EXT_DECL(q6voice_tty_enum, q6voice_tty_modes);
static SOC_ENUM_SINGLE_EXT_DECL(q6voice_ec_enum, q6voice_ec_sources);

#define Q6VOICE_CONTROL(xname, id) \
	{ .iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = xname, \
	  .info = q6voice_control_info, .get = q6voice_control_get, .put = q6voice_control_put, \
	  .private_value = id }

#define Q6VOICE_RECORD_CONTROL(xname, id) \
	{ .iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = xname, \
	  .info = q6voice_record_info, .get = q6voice_record_get, .put = q6voice_record_put, \
	  .private_value = id }

static const struct snd_kcontrol_new q6voice_controls[] = {
	Q6VOICE_RECORD_CONTROL("Voc VSID", Q6VOICE_RECORD_VSID),
	Q6VOICE_RECORD_CONTROL("Voc Rec Config", Q6VOICE_RECORD_CHANNELS),
	Q6VOICE_CONTROL("Voice Tx Mute", Q6VOICE_TX_MUTE),
	Q6VOICE_CONTROL("Voice Rx Device Mute", Q6VOICE_RX_DEVICE_MUTE),
	Q6VOICE_CONTROL("Voice Tx Device Mute", Q6VOICE_TX_DEVICE_MUTE),
	Q6VOICE_CONTROL("Voice Rx Gain", Q6VOICE_RX_GAIN),
	SOC_ENUM_EXT("TTY Mode", q6voice_tty_enum, q6voice_tty_get, q6voice_tty_put),
	SOC_ENUM_EXT("VOC_EXT_EC MUX", q6voice_ec_enum, q6voice_ec_get, q6voice_ec_put),
	SOC_SINGLE_BOOL_EXT("Voice Sidetone Enable", 0, q6voice_sidetone_get,
			    q6voice_sidetone_put),
	SOC_SINGLE_BOOL_EXT("QUAT_MI2S_RX_Voice Mixer CSVoice", BIT(0),
			    q6voice_legacy_quat_rx_get, q6voice_legacy_quat_rx_put),
	SOC_SINGLE_BOOL_EXT("QUAT_MI2S_RX_Voice Mixer VoLTE", BIT(1),
			    q6voice_legacy_quat_rx_get, q6voice_legacy_quat_rx_put),
	SOC_SINGLE_BOOL_EXT("QUAT_MI2S_RX_Voice Mixer VoWLAN", BIT(2),
			    q6voice_legacy_quat_rx_get, q6voice_legacy_quat_rx_put),
	SOC_SINGLE_BOOL_EXT("QUAT_MI2S_RX_Voice Mixer Voice2", BIT(3),
			    q6voice_legacy_quat_rx_get, q6voice_legacy_quat_rx_put),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.access = SNDRV_CTL_ELEM_ACCESS_READ,
		.name = "CVD Version",
		.info = q6voice_version_info,
		.get = q6voice_version_get,
	},
};

static int q6voice_route_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_to_dapm(kcontrol);
	struct snd_soc_card *card = snd_soc_dapm_to_card(dapm);
	const struct soc_mixer_control *control = (const void *)kcontrol->private_value;
	enum q6voice_mode mode = control->shift;
	struct snd_ctl_elem_value old = {};
	struct snd_soc_pcm_runtime *fe;
	bool change;
	int ret;

	if (value->value.integer.value[0] < 0 || value->value.integer.value[0] > 1)
		return -EINVAL;

	for_each_card_rtds(card, fe) {
		if (snd_soc_rtd_to_cpu(fe, 0)->component->driver == &q6voice_component &&
		    q6voice_pcm_mode(fe) == mode)
			goto found;
	}
	return -ENODEV;

found:;
	guard(mutex)(&q6voice_route_lock);
	ret = snd_soc_dapm_get_volsw(kcontrol, &old);
	if (ret)
		return ret;
	change = value->value.integer.value[0] != old.value.integer.value[0];
	if (change) {
		snd_soc_dpcm_mutex_lock(fe);
		scoped_guard(mutex, &q6voice_pcm_lock) {
			if (q6voice_prepared[mode] == VOICE_BOTH_STREAMS)
				ret = q6voice_route_pause(mode);
		}
		snd_soc_dpcm_mutex_unlock(fe);
		if (ret)
			return ret;

		ret = snd_soc_dapm_put_volsw(kcontrol, value);
		if (ret < 0)
			return ret;
	}

	snd_soc_dpcm_mutex_lock(fe);
	scoped_guard(mutex, &q6voice_pcm_lock) {
		if (q6voice_prepared[mode] == VOICE_BOTH_STREAMS)
			ret = q6voice_pcm_apply(fe, mode, true);
	}
	snd_soc_dpcm_mutex_unlock(fe);

	if (ret < 0)
		return ret;
	return change;
}

#define Q6VOICE_SWITCH(name, mode) \
	SOC_SINGLE_EXT(name, SND_SOC_NOPM, mode, 1, 0, snd_soc_dapm_get_volsw, q6voice_route_put)

#define Q6VOICE_RX_CONTROLS { \
	Q6VOICE_SWITCH(VOICE1, Q6VOICE_MMODE1), \
	Q6VOICE_SWITCH(VOICE2, Q6VOICE_MMODE2), \
}

static const struct snd_kcontrol_new q6voice_quat_rx[] = Q6VOICE_RX_CONTROLS;
static const struct snd_kcontrol_new q6voice_slim0_rx[] = Q6VOICE_RX_CONTROLS;
static const struct snd_kcontrol_new q6voice_slim6_rx[] = Q6VOICE_RX_CONTROLS;
static const struct snd_kcontrol_new q6voice_slim7_rx[] = Q6VOICE_RX_CONTROLS;
static const struct snd_kcontrol_new q6voice_usb_rx[] = Q6VOICE_RX_CONTROLS;
static const struct snd_kcontrol_new q6voice_dp_rx[] = Q6VOICE_RX_CONTROLS;
static const struct snd_kcontrol_new q6voice_afe_rx[] = Q6VOICE_RX_CONTROLS;

static const struct snd_kcontrol_new q6voice1_tx_mixer[] = {
	Q6VOICE_SWITCH("SLIM_0_TX_MMode1", Q6VOICE_MMODE1),
	Q6VOICE_SWITCH("SLIM_1_TX_MMode1", Q6VOICE_MMODE1),
	Q6VOICE_SWITCH("SLIM_7_TX_MMode1", Q6VOICE_MMODE1),
	Q6VOICE_SWITCH("USB_AUDIO_TX_MMode1", Q6VOICE_MMODE1),
	Q6VOICE_SWITCH("AFE_PCM_TX_MMode1", Q6VOICE_MMODE1),
};

static const struct snd_kcontrol_new q6voice2_tx_mixer[] = {
	Q6VOICE_SWITCH("SLIM_0_TX_MMode2", Q6VOICE_MMODE2),
	Q6VOICE_SWITCH("SLIM_1_TX_MMode2", Q6VOICE_MMODE2),
	Q6VOICE_SWITCH("SLIM_7_TX_MMode2", Q6VOICE_MMODE2),
	Q6VOICE_SWITCH("USB_AUDIO_TX_MMode2", Q6VOICE_MMODE2),
	Q6VOICE_SWITCH("AFE_PCM_TX_MMode2", Q6VOICE_MMODE2),
};

#define Q6VOICE_MIXER(name, controls) \
	SND_SOC_DAPM_MIXER(name, SND_SOC_NOPM, 0, 0, controls, ARRAY_SIZE(controls))

static const struct snd_soc_dapm_widget q6voice_widgets[] = {
	Q6VOICE_MIXER("QUAT_MI2S_RX_Voice Mixer", q6voice_quat_rx),
	Q6VOICE_MIXER("SLIM_0_RX_Voice Mixer", q6voice_slim0_rx),
	Q6VOICE_MIXER("SLIM_6_RX_Voice Mixer", q6voice_slim6_rx),
	Q6VOICE_MIXER(VOICE1 "_Tx Mixer", q6voice1_tx_mixer),
	Q6VOICE_MIXER(VOICE2 "_Tx Mixer", q6voice2_tx_mixer),
};

static const struct snd_soc_dapm_route q6voice_routes[] = {
	{ "QUAT_MI2S_RX_Voice Mixer", VOICE1, VOICE1 " Playback" },
	{ "QUAT_MI2S_RX_Voice Mixer", VOICE2, VOICE2 " Playback" },
	{ "QUAT_MI2S_RX", NULL, "QUAT_MI2S_RX_Voice Mixer" },
	{ "SLIM_0_RX_Voice Mixer", VOICE1, VOICE1 " Playback" },
	{ "SLIM_0_RX_Voice Mixer", VOICE2, VOICE2 " Playback" },
	{ "SLIMBUS_0_RX", NULL, "SLIM_0_RX_Voice Mixer" },
	{ "SLIM_6_RX_Voice Mixer", VOICE1, VOICE1 " Playback" },
	{ "SLIM_6_RX_Voice Mixer", VOICE2, VOICE2 " Playback" },
	{ "SLIMBUS_6_RX", NULL, "SLIM_6_RX_Voice Mixer" },
	{ VOICE1 "_Tx Mixer", "SLIM_0_TX_MMode1", "SLIMBUS_0_TX" },
	{ VOICE1 "_Tx Mixer", "SLIM_1_TX_MMode1", "SLIMBUS_1_TX" },
	{ VOICE1 " Capture", NULL, VOICE1 "_Tx Mixer" },
	{ VOICE2 "_Tx Mixer", "SLIM_0_TX_MMode2", "SLIMBUS_0_TX" },
	{ VOICE2 "_Tx Mixer", "SLIM_1_TX_MMode2", "SLIMBUS_1_TX" },
	{ VOICE2 " Capture", NULL, VOICE2 "_Tx Mixer" },
};

static const struct snd_soc_dapm_widget q6voice_bluetooth_playback =
	Q6VOICE_MIXER("SLIM_7_RX_Voice Mixer", q6voice_slim7_rx);
static const struct snd_soc_dapm_widget q6voice_usb_playback =
	Q6VOICE_MIXER("USB_AUDIO_RX_Voice Mixer", q6voice_usb_rx);
static const struct snd_soc_dapm_widget q6voice_dp_playback =
	Q6VOICE_MIXER("DISPLAY_PORT_RX_Voice Mixer", q6voice_dp_rx);
static const struct snd_soc_dapm_widget q6voice_afe_playback =
	Q6VOICE_MIXER("AFE_PCM_RX_Voice Mixer", q6voice_afe_rx);

static int q6voice_add_optional_routes(struct snd_soc_component *component)
{
	static const struct {
		const char *name;
		int dai_id;
		const char *aif;
		const struct snd_soc_dapm_widget *mixer;
		const char *tx_control[Q6VOICE_MODES];
	} optional[] = {
		{ "SLIMBUS_7_RX", SLIMBUS_7_RX, "SLIMBUS_7_RX", &q6voice_bluetooth_playback, {} },
		{ "SLIMBUS_7_TX", SLIMBUS_7_TX, "SLIMBUS_7_TX", NULL,
		  { "SLIM_7_TX_MMode1", "SLIM_7_TX_MMode2" } },
		{ "USB_RX", USB_RX, "USB_RX", &q6voice_usb_playback, {} },
		{ "USB_TX", USB_TX, "USB_TX", NULL,
		  { "USB_AUDIO_TX_MMode1", "USB_AUDIO_TX_MMode2" } },
		{ "DISPLAY_PORT_RX", DISPLAY_PORT_RX, NULL, &q6voice_dp_playback, {} },
		{ "AFE_PCM_RX", AFE_PCM_RX, "AFE_PCM_RX", &q6voice_afe_playback, {} },
		{ "AFE_PCM_TX", AFE_PCM_TX, "AFE_PCM_TX", NULL,
		  { "AFE_PCM_TX_MMode1", "AFE_PCM_TX_MMode2" } },
	};
	struct snd_soc_dapm_context *dapm = snd_soc_component_to_dapm(component);
	struct snd_soc_pcm_runtime *be;
	u32 added_mask = 0;
	int i, ret;

	for_each_card_rtds(component->card, be) {
		struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(be, 0);

		if (!be->dai_link->no_pcm)
			continue;
		for (i = 0; i < ARRAY_SIZE(optional); i++) {
			const struct snd_soc_dapm_widget *mixer = optional[i].mixer;
			int stream = mixer ? SNDRV_PCM_STREAM_PLAYBACK : SNDRV_PCM_STREAM_CAPTURE;
			const char *endpoint = optional[i].aif;

			if ((added_mask & BIT(i)) ||
			    (strcmp(be->dai_link->name, optional[i].name) &&
			     cpu->id != optional[i].dai_id))
				continue;
			if (!endpoint) {
				struct snd_soc_dapm_widget *widget =
					snd_soc_dai_get_widget(cpu, stream);

				if (!widget)
					continue;
				endpoint = widget->name;
			}
			if (mixer) {
				const struct snd_soc_dapm_route routes[] = {
					{ mixer->name, VOICE1, VOICE1 " Playback" },
					{ mixer->name, VOICE2, VOICE2 " Playback" },
					{ endpoint, NULL, mixer->name },
				};

				ret = snd_soc_dapm_new_controls(dapm, mixer, 1);
				if (ret)
					return ret;
				ret = snd_soc_dapm_add_routes(dapm, routes, ARRAY_SIZE(routes));
			} else {
				const struct snd_soc_dapm_route routes[] = {
					{ VOICE1 "_Tx Mixer", optional[i].tx_control[0], endpoint },
					{ VOICE2 "_Tx Mixer", optional[i].tx_control[1], endpoint },
				};

				ret = snd_soc_dapm_add_routes(dapm, routes, ARRAY_SIZE(routes));
			}
			if (ret)
				return ret;
			added_mask |= BIT(i);
		}
	}
	return 0;
}

static int q6voice_xlate_dai_name(struct snd_soc_component *component,
				  const struct of_phandle_args *args, const char **name)
{
	struct snd_soc_dai *dai;

	if (args->args_count != 1)
		return -EINVAL;
	for_each_component_dais(component, dai) {
		if (dai->id != args->args[0])
			continue;
		*name = snd_soc_dai_name_get(dai);
		return 0;
	}
	return -EINVAL;
}

static void q6voice_pcm_remove(struct snd_soc_component *component)
{
	guard(mutex)(&q6voice_pcm_lock);
	memset(q6voice_prepared, 0, sizeof(q6voice_prepared));
	memset(q6voice_paused, 0, sizeof(q6voice_paused));
	memset(q6voice_held, 0, sizeof(q6voice_held));
	q6voice_external_ec = false;
	q6voice_sidetone = false;
	q6voice_legacy_quat_rx = 0;
}

static const struct snd_soc_component_driver q6voice_component = {
	.name = "q6voice-pcm",
	.probe_order = SND_SOC_COMP_ORDER_LAST,
	.probe = q6voice_add_optional_routes,
	.remove = q6voice_pcm_remove,
	.controls = q6voice_controls,
	.num_controls = ARRAY_SIZE(q6voice_controls),
	.dapm_widgets = q6voice_widgets,
	.num_dapm_widgets = ARRAY_SIZE(q6voice_widgets),
	.dapm_routes = q6voice_routes,
	.num_dapm_routes = ARRAY_SIZE(q6voice_routes),
	.of_xlate_dai_name = q6voice_xlate_dai_name,
	.use_dai_pcm_id = 1,
	.pcm_new = q6voice_pcm_new,
	.open = q6voice_pcm_open,
	.prepare = q6voice_pcm_prepare,
	.hw_free = q6voice_pcm_hw_free,
	.trigger = q6voice_pcm_trigger,
	.user_ioctl = q6voice_pcm_user_ioctl,
};

#define Q6VOICE_STREAM(name) { \
	.stream_name = name, \
	.channels_min = 1, \
	.channels_max = 1, \
	.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000, \
	.formats = SNDRV_PCM_FMTBIT_S16_LE, \
}

static struct snd_soc_dai_driver q6voice_dais[] = {
	{
		.name = VOICE1,
		.id = Q6VOICE_PCM_MMODE1,
		.playback = Q6VOICE_STREAM(VOICE1 " Playback"),
		.capture = Q6VOICE_STREAM(VOICE1 " Capture"),
	},
	{
		.name = VOICE2,
		.id = Q6VOICE_PCM_MMODE2,
		.playback = Q6VOICE_STREAM(VOICE2 " Playback"),
		.capture = Q6VOICE_STREAM(VOICE2 " Capture"),
	},
};

int q6voice_pcm_register(struct device *dev)
{
	return devm_snd_soc_register_component(dev, &q6voice_component,
					       q6voice_dais, ARRAY_SIZE(q6voice_dais));
}
