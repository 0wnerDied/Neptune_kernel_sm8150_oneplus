// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2013-2019, The Linux Foundation. All rights reserved.

#include <dt-bindings/sound/qcom,q6afe.h>
#include <dt-bindings/sound/qcom,q6lsm.h>
#include <linux/compat.h>
#include <linux/device.h>
#include <linux/freezer.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/slimbus.h>
#include <linux/soc/qcom/apr.h>
#include <linux/uaccess.h>
#include <linux/uio.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <uapi/sound/lsm_params.h>

#include "q6adm.h"
#include "q6afe.h"
#include "q6dsp-common.h"
#include "q6lsm.h"
#include "q6routing.h"

#define LSM_PERIOD_MIN	320
#define LSM_PERIOD_MAX	61440
#define LSM_PERIODS_MAX	8
#define LSM_PARAM_MAX	32
#define LSM_MODEL_MAX	SZ_4M
#define LSM_APP_WORDS	128
#define LSM_APP_MAX	((LSM_APP_WORDS - 1) / 4)
#define LSM_CHANNEL_MIX_WORDS	128
#define LSM_RATES	(SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_48000)
#define LSM_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE)

enum q6lsm_port {
	LSM_PORT_NONE,
	LSM_PORT_SLIM1,
	LSM_PORT_SLIM5,
	LSM_PORT_ADM,
};

struct q6lsm_link {
	struct q6routing_app_config adm;
	enum q6lsm_port port;
	s32 channel_mix[LSM_CHANNEL_MIX_WORDS];
	bool unprocessed;
};

struct q6lsm_app {
	u32 type;
	u32 rate;
	u32 bits;
	u32 channels;
};

struct q6lsm_pcm_data {
	struct mutex lock; /* Serializes mixer configuration and its snapshots. */
	struct q6lsm_link link[Q6LSM_MAX_SESSIONS];
	struct q6lsm_app app[LSM_APP_MAX];
	unsigned int app_count;
	unsigned int mad[2];
	unsigned int rate;
	unsigned int format;
};

struct q6lsm_event {
	u32 timestamp_lsw;
	u32 timestamp_msw;
	u16 status;
	u16 bytes;
	bool generic;
	u8 data[] __counted_by(bytes);
};

struct q6lsm_read_done {
	u32 token;
	u32 status;
	phys_addr_t addr;
	u32 handle;
	u32 bytes;
	u32 offset;
};

struct q6lsm_pcm {
	struct q6lsm_session *session;
	struct snd_pcm_substream *substream;
	struct mutex lock; /* Serializes PCM setup, buffers and userspace commands. */
	spinlock_t event_lock; /* Protects replies shared with the APR receiver. */
	wait_queue_head_t wait;
	struct work_struct read_work;
	struct q6lsm_event *event;
	bool abort;
	bool generic;
	bool read_done;
	struct q6lsm_read_done read;
	struct q6lsm_buffer model[LSM_MAX_STAGES_PER_SESSION];
	struct q6lsm_buffer lab;
	struct snd_lsm_session_data_v2 config;
	struct snd_lsm_input_hw_params input;
	struct device *adm;
	struct q6copp *copp;
	snd_pcm_uframes_t produced;
	u32 period_bytes;
	u32 lab_stages;
	u32 sequence;
	u32 event_mode;
	bool opened;
	bool prepared;
	bool started;
	bool buffering;
	bool pending_read;
};

struct q6lsm_compat_params {
	compat_uptr_t params;
	u32 num_params;
	u32 data_size;
};

struct q6lsm_compat_param {
	u32 module;
	u32 param;
	u32 size;
	compat_uptr_t data;
	u32 type;
};

struct q6lsm_compat_param_v2 {
	struct q6lsm_compat_param param;
	u16 instance;
	u16 stage;
};

#define LSM_PARAMS_COMPAT	_IOW('U', 0x0b, struct q6lsm_compat_params)
#define LSM_PARAMS_COMPAT_V2	_IOW('U', 0x13, struct q6lsm_compat_params)

static_assert(LSM_PARAMS_COMPAT == 0x400c550b);
static_assert(LSM_PARAMS_COMPAT_V2 == 0x400c5513);
static_assert(sizeof(struct q6lsm_compat_param) == 20);
static_assert(sizeof(struct q6lsm_compat_param_v2) == 24);

static const char * const q6lsm_ports[] = {
	[LSM_PORT_NONE] = "None",
	[LSM_PORT_SLIM1] = "SLIMBUS_1_TX",
	[LSM_PORT_SLIM5] = "SLIMBUS_5_TX",
	[LSM_PORT_ADM] = "ADM_LSM_TX",
};
static const char * const q6lsm_functions[] = {
	"None", "AUDIO", "BEACON", "ULTRASOUND", "SWAUDIO",
};
static const char * const q6lsm_rates[] = { "KHZ_48", "KHZ_16" };
static const char * const q6lsm_formats[] = { "S16_LE", "S24_LE" };
static const struct snd_soc_component_driver q6lsm_pcm_component;
static int q6lsm_instance_id(struct snd_soc_card *card);

static const struct snd_pcm_hardware q6lsm_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_NO_REWINDS,
	.formats = LSM_FORMATS,
	.rates = LSM_RATES,
	.rate_min = 16000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = LSM_INPUT_NUM_CHANNELS_MAX,
	.buffer_bytes_max = LSM_PERIODS_MAX * LSM_PERIOD_MAX,
	.period_bytes_min = LSM_PERIOD_MIN,
	.period_bytes_max = LSM_PERIOD_MAX,
	.periods_min = 2,
	.periods_max = LSM_PERIODS_MAX,
};

static unsigned int q6lsm_slot(struct snd_soc_pcm_runtime *rtd)
{
	return snd_soc_rtd_to_cpu(rtd, 0)->id - Q6LSM_PCM_FIRST;
}

static struct q6lsm_pcm_data *q6lsm_control_data(struct snd_kcontrol *kcontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);

	return q6lsm_pcm_data(component->dev);
}

static int q6lsm_port_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct q6lsm_pcm_data *data = q6lsm_control_data(kcontrol);
	struct soc_enum *e = (void *)kcontrol->private_value;

	guard(mutex)(&data->lock);
	value->value.enumerated.item[0] = data->link[e->shift_l].port;
	return 0;
}

static int q6lsm_port_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct q6lsm_pcm_data *data = q6lsm_control_data(kcontrol);
	struct soc_enum *e = (void *)kcontrol->private_value;
	unsigned int port = value->value.enumerated.item[0];
	bool changed;

	if (port >= ARRAY_SIZE(q6lsm_ports))
		return -EINVAL;

	guard(mutex)(&data->lock);
	changed = port != data->link[e->shift_l].port;
	data->link[e->shift_l].port = port;
	return changed;
}

static int q6lsm_stream_cfg_info(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = 4;
	info->value.integer.min = -1;
	info->value.integer.max = INT_MAX;
	return 0;
}

static int q6lsm_stream_cfg_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct q6lsm_pcm_data *data = q6lsm_control_data(kcontrol);
	const struct q6routing_app_config *adm = &data->link[kcontrol->private_value].adm;

	guard(mutex)(&data->lock);
	value->value.integer.value[0] = adm->app_type;
	value->value.integer.value[1] = adm->acdb_id;
	value->value.integer.value[2] = adm->sample_rate;
	value->value.integer.value[3] = (s32)adm->legacy_be;
	return 0;
}

static int q6lsm_stream_cfg_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct q6lsm_pcm_data *data = q6lsm_control_data(kcontrol);
	struct q6routing_app_config *adm = &data->link[kcontrol->private_value].adm;
	const long *fields = value->value.integer.value;
	bool changed;

	if (fields[0] < 0 || fields[0] > INT_MAX || fields[1] < 0 || fields[1] > INT_MAX ||
	    (fields[2] != 16000 && fields[2] != 48000) || fields[3] < -1 || fields[3] > INT_MAX)
		return -EINVAL;

	guard(mutex)(&data->lock);
	changed = adm->app_type != fields[0] || adm->acdb_id != fields[1] ||
		  adm->sample_rate != fields[2] || (s32)adm->legacy_be != fields[3];
	*adm = (struct q6routing_app_config) {
		.app_type = fields[0],
		.acdb_id = fields[1],
		.sample_rate = fields[2],
		.legacy_be = fields[3],
	};
	return changed;
}

static int q6lsm_channel_mix_info(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = LSM_CHANNEL_MIX_WORDS;
	info->value.integer.min = INT_MIN;
	info->value.integer.max = INT_MAX;
	return 0;
}

static int q6lsm_channel_mix_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *value)
{
	struct q6lsm_pcm_data *data = q6lsm_control_data(kcontrol);
	const struct q6lsm_link *link = &data->link[kcontrol->private_value];

	guard(mutex)(&data->lock);
	for (unsigned int i = 0; i < ARRAY_SIZE(link->channel_mix); i++)
		value->value.integer.value[i] = link->channel_mix[i];
	return 0;
}

static int q6lsm_channel_mix_put(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *value)
{
	struct q6lsm_pcm_data *data = q6lsm_control_data(kcontrol);
	struct q6lsm_link *link = &data->link[kcontrol->private_value];
	const long *fields = value->value.integer.value;
	bool changed = false;

	for (unsigned int i = 0; i < ARRAY_SIZE(link->channel_mix); i++) {
		if (fields[i] < INT_MIN || fields[i] > INT_MAX)
			return -EINVAL;
	}

	guard(mutex)(&data->lock);
	for (unsigned int i = 0; i < ARRAY_SIZE(link->channel_mix); i++) {
		s32 word = fields[i];

		if (link->channel_mix[i] != word) {
			link->channel_mix[i] = word;
			changed = true;
		}
	}
	return changed;
}

static int q6lsm_unprocessed_info(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = 1;
	info->value.integer.min = 0;
	info->value.integer.max = 1;
	return 0;
}

static int q6lsm_unprocessed_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *value)
{
	struct q6lsm_pcm_data *data = q6lsm_control_data(kcontrol);
	const struct q6lsm_link *link = &data->link[kcontrol->private_value];

	guard(mutex)(&data->lock);
	value->value.integer.value[0] = link->unprocessed;
	return 0;
}

static int q6lsm_unprocessed_put(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *value)
{
	struct q6lsm_pcm_data *data = q6lsm_control_data(kcontrol);
	struct q6lsm_link *link = &data->link[kcontrol->private_value];
	long enable = value->value.integer.value[0];
	bool changed;

	if (enable < 0 || enable > 1)
		return -EINVAL;

	guard(mutex)(&data->lock);
	changed = link->unprocessed != (bool)enable;
	link->unprocessed = enable;
	return changed;
}

static int q6lsm_app_info(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = LSM_APP_WORDS;
	info->value.integer.min = 0;
	info->value.integer.max = INT_MAX;
	return 0;
}

static int q6lsm_app_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct q6lsm_pcm_data *data = q6lsm_control_data(kcontrol);
	long *fields = value->value.integer.value;

	guard(mutex)(&data->lock);
	fields[0] = data->app_count;
	for (unsigned int i = 0; i < data->app_count; i++) {
		fields[i * 4 + 1] = data->app[i].type;
		fields[i * 4 + 2] = data->app[i].rate;
		fields[i * 4 + 3] = data->app[i].bits;
		fields[i * 4 + 4] = data->app[i].channels;
	}
	return 0;
}

static int q6lsm_app_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct q6lsm_pcm_data *data = q6lsm_control_data(kcontrol);
	const long *fields = value->value.integer.value;
	struct q6lsm_app apps[LSM_APP_MAX] = {};
	long count = *fields++;

	if (count < 0 || count > ARRAY_SIZE(apps))
		return -EINVAL;
	for (unsigned int i = 0; i < count; i++, fields += 4) {
		if (fields[0] <= 0 || fields[0] > INT_MAX ||
		    (fields[1] != 16000 && fields[1] != 48000) ||
		    (fields[2] != 16 && fields[2] != 24) ||
		    fields[3] < 0 || fields[3] > LSM_INPUT_NUM_CHANNELS_MAX)
			return -EINVAL;
		apps[i] = (struct q6lsm_app) {
			.type = fields[0],
			.rate = fields[1],
			.bits = fields[2],
			.channels = fields[3],
		};
	}

	guard(mutex)(&data->lock);
	if (data->app_count == count && !memcmp(data->app, apps, sizeof(apps)))
		return 0;
	memcpy(data->app, apps, sizeof(apps));
	data->app_count = count;
	return 1;
}

static int q6lsm_backend_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct q6lsm_pcm_data *data = q6lsm_control_data(kcontrol);
	const struct soc_enum *e = (void *)kcontrol->private_value;

	guard(mutex)(&data->lock);
	if (e->texts == q6lsm_rates)
		value->value.enumerated.item[0] = data->rate;
	else if (e->texts == q6lsm_formats)
		value->value.enumerated.item[0] = data->format;
	else
		value->value.enumerated.item[0] = data->mad[e->shift_l];
	return 0;
}

static int q6lsm_backend_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct q6lsm_pcm_data *data = q6lsm_control_data(kcontrol);
	const struct soc_enum *e = (void *)kcontrol->private_value;
	unsigned int item = value->value.enumerated.item[0];
	unsigned int *field;
	bool changed;

	if (item >= e->items)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (e->texts == q6lsm_rates)
		field = &data->rate;
	else if (e->texts == q6lsm_formats)
		field = &data->format;
	else
		field = &data->mad[e->shift_l];
	changed = *field != item;
	*field = item;
	return changed;
}

int q6lsm_be_params(struct snd_soc_pcm_runtime *be, struct snd_pcm_hw_params *params)
{
	struct snd_soc_dpcm *dpcm;
	int port = snd_soc_rtd_to_cpu(be, 0)->id;

	if (port != SLIMBUS_1_TX && port != SLIMBUS_5_TX)
		return 0;

	snd_soc_dpcm_mutex_assert_held(be);
	for_each_dpcm_fe(be, SNDRV_PCM_STREAM_CAPTURE, dpcm) {
		struct snd_soc_dai *dai = snd_soc_rtd_to_cpu(dpcm->fe, 0);
		struct snd_interval *rate = hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE);
		struct snd_mask *format = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);
		struct q6lsm_pcm_data *data;

		if (dai->component->driver != &q6lsm_pcm_component)
			continue;

		data = q6lsm_pcm_data(dai->dev);
		guard(mutex)(&data->lock);
		rate->min = rate->max = port == SLIMBUS_5_TX || data->rate ? 16000 : 48000;
		snd_mask_none(format);
		snd_mask_set_format(format, port == SLIMBUS_1_TX && data->format ?
				    SNDRV_PCM_FORMAT_S24_LE : SNDRV_PCM_FORMAT_S16_LE);
		return 0;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(q6lsm_be_params);

static int q6lsm_mad_addresses(struct snd_soc_pcm_runtime *be, struct q6afe_mad_config *config)
{
	struct slim_device *codec = to_slim_device(snd_soc_rtd_to_codec(be, 0)->dev->parent);
	struct device_node *node __free(device_node) =
		of_parse_phandle(codec->dev.of_node, "slim-ifc-dev", 0);
	struct device *ifc_ref __free(put_device) = NULL;
	struct slim_device *ifc;
	int ret;

	if (!node)
		return -ENODEV;
	ifc = of_slim_get_device(codec->ctrl, node);
	if (!ifc)
		return -ENODEV;
	ifc_ref = &ifc->dev;
	ret = slim_get_logical_addr(ifc);
	if (ret)
		return ret;
	ret = slim_get_logical_addr(codec);
	if (ret)
		return ret;

	static_assert(sizeof(codec->e_addr) == 6);
	config->enumeration_address = codec->e_addr.instance | (codec->e_addr.dev_index << 8) |
		((u64)codec->e_addr.prod_code << 16) | ((u64)codec->e_addr.manf_id << 32);
	config->pgd = codec->laddr;
	config->interface = ifc->laddr;
	return 0;
}

int q6lsm_prepare_afe(struct snd_soc_pcm_runtime *be, struct q6afe_port *port, unsigned int id,
		      unsigned int rate)
{
	struct snd_soc_dpcm *dpcm;

	snd_soc_dpcm_mutex_assert_held(be);
	for_each_dpcm_fe(be, SNDRV_PCM_STREAM_CAPTURE, dpcm) {
		struct snd_soc_pcm_runtime *fe = dpcm->fe;
		struct snd_soc_dai *dai = snd_soc_rtd_to_cpu(fe, 0);
		struct snd_pcm_substream *substream;
		struct q6afe_mad_config mad = {};
		struct q6lsm_pcm_data *data;
		struct q6lsm_pcm *pcm;
		u32 acdb;
		int ret, instance;

		if (dai->component->driver != &q6lsm_pcm_component)
			continue;
		substream = snd_soc_dpcm_get_substream(fe, SNDRV_PCM_STREAM_CAPTURE);
		pcm = substream->runtime->private_data;
		data = q6lsm_pcm_data(dai->dev);
		scoped_guard(mutex, &data->lock) {
			acdb = data->link[q6lsm_slot(fe)].adm.acdb_id;
			if (id == SLIMBUS_5_TX)
				mad.mode = data->mad[1];
		}
		if (id == SLIMBUS_5_TX && mad.mode) {
			if (mad.mode != 1)
				return -EINVAL;
			ret = q6lsm_mad_addresses(be, &mad);
			if (ret)
				return ret;
		}
		if (!acdb)
			acdb = q6lsm_acdb_id(pcm->session);
		instance = q6lsm_instance_id(fe->card);
		if (instance < 0)
			return instance;
		return q6afe_prepare_listen(port, acdb, rate, instance, mad.mode ? &mad : NULL);
	}
	return 0;
}
EXPORT_SYMBOL_GPL(q6lsm_prepare_afe);

static enum q6lsm_port q6lsm_pcm_port(struct q6lsm_pcm *pcm)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(pcm->substream);
	struct q6lsm_pcm_data *data = q6lsm_pcm_data(snd_soc_rtd_to_cpu(rtd, 0)->dev);

	guard(mutex)(&data->lock);
	return data->link[q6lsm_slot(rtd)].port;
}

static int q6lsm_set_port(struct q6lsm_pcm *pcm)
{
	const bool legacy = !q6lsm_uses_topology(pcm->session);
	const struct q6lsm_param param = {
		.module = legacy ? Q6LSM_MOD_VOICE : Q6LSM_MOD_FRAMEWORK,
		.param = Q6LSM_PARAM_PORT,
	};
	enum q6lsm_port port = q6lsm_pcm_port(pcm);
	int dsp_port = Q6LSM_ADM_PORT;

	if (port != LSM_PORT_ADM)
		dsp_port = q6afe_get_port_id(port == LSM_PORT_SLIM1 ? SLIMBUS_1_TX : SLIMBUS_5_TX);
	if (dsp_port < 0)
		return dsp_port;

	const __le32 payload[] = { cpu_to_le32(1), cpu_to_le32(dsp_port) };

	return q6lsm_set_param(pcm->session, &param, payload, sizeof(payload), legacy);
}

static int q6lsm_set_media(struct q6lsm_pcm *pcm)
{
	static const u8 channels[] = {
		PCM_CHANNEL_FL, PCM_CHANNEL_FR, PCM_CHANNEL_FC, PCM_CHANNEL_LS, PCM_CHANNEL_RS,
		PCM_CHANNEL_LFE, PCM_CHANNEL_LB, PCM_CHANNEL_RB, PCM_CHANNEL_CS,
	};
	struct snd_lsm_input_hw_params *input = &pcm->input;
	const struct q6lsm_param param = { Q6LSM_MOD_FRAMEWORK, Q6LSM_PARAM_MEDIA_FMT };
	struct {
		__le32 version;
		__le32 rate;
		__le16 bits;
		__le16 channels;
		u8 map[ALIGN(ARRAY_SIZE(channels), 4)];
	} payload = {
		.version = cpu_to_le32(1),
		.rate = cpu_to_le32(input->sample_rate),
		.bits = cpu_to_le16(input->bit_width),
		.channels = cpu_to_le16(input->num_channels),
	};

	if (!q6lsm_uses_topology(pcm->session))
		return 0;
	memcpy(payload.map, channels, input->num_channels);
	if (input->num_channels == 1)
		payload.map[0] = PCM_CHANNEL_FC;
	if (input->num_channels == 4) {
		payload.map[2] = PCM_CHANNEL_LS;
		payload.map[3] = PCM_CHANNEL_RS;
	}
	return q6lsm_set_param(pcm->session, &param, &payload, offsetof(typeof(payload), map) +
			       ALIGN(input->num_channels, 4), false);
}

static void q6lsm_unroute_adm(struct q6lsm_pcm *pcm)
{
	if (pcm->copp) {
		q6adm_close(pcm->adm, pcm->copp);
		pcm->copp = NULL;
	}
}

static int q6lsm_route(struct q6lsm_pcm *pcm, struct snd_soc_pcm_runtime *fe)
{
	struct snd_soc_component *adm;
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(fe, 0);
	struct q6lsm_pcm_data *data = q6lsm_pcm_data(cpu->dev);
	struct snd_soc_pcm_runtime *be = NULL;
	struct q6routing_app_config config;
	struct snd_soc_dpcm *dpcm;
	struct q6lsm_app app = {};
	enum q6lsm_port port;
	struct route_payload route;
	int be_id, ret;

	snd_soc_dpcm_mutex_assert_held(fe);
	for_each_dpcm_be(fe, SNDRV_PCM_STREAM_CAPTURE, dpcm) {
		if (be)
			return -EBUSY;
		be = dpcm->be;
	}
	if (!be)
		return -ENOLINK;

	be_id = snd_soc_rtd_to_cpu(be, 0)->id;
	scoped_guard(mutex, &data->lock) {
		config = data->link[q6lsm_slot(fe)].adm;
		port = data->link[q6lsm_slot(fe)].port;
		for (unsigned int i = 0; i < data->app_count; i++)
			if (data->app[i].type == config.app_type) {
				app = data->app[i];
				break;
			}
	}
	if (port != LSM_PORT_ADM)
		return be_id == (port == LSM_PORT_SLIM1 ? SLIMBUS_1_TX : SLIMBUS_5_TX) ?
			0 : -ENOLINK;
	if (config.legacy_be != (u32)-1 &&
	    q6routing_legacy_backend_index(config.legacy_be, SNDRV_PCM_STREAM_CAPTURE) !=
	    q6routing_legacy_port_index(be_id))
		return -EINVAL;
	if (!config.app_type || !config.acdb_id || !config.sample_rate)
		return -ENODATA;

	adm = snd_soc_rtdcom_lookup(be, Q6ROUTING_COMPONENT_NAME);
	if (!adm)
		return -ENODEV;
	const struct snd_pcm_hw_params *params = &be->dpcm[SNDRV_PCM_STREAM_CAPTURE].hw_params;
	const struct q6adm_audproc_key key = {
		.acdb_id = config.acdb_id,
		.path = Q6ADM_CAL_LSM_TX,
		.app_type = config.app_type,
		.sample_rate = config.sample_rate,
	};
	struct q6copp *copp;

	copp = q6adm_open(adm->dev, be_id, ADM_PATH_LIVE_REC, config.sample_rate,
			  params_channels(params), NULL_COPP_TOPOLOGY, 0,
			  app.bits ?: params_width(params), NULL, &key, -1);
	if (IS_ERR(copp))
		return PTR_ERR(copp);
	route = (struct route_payload) {
		.num_copps = 1,
		.session_id = q6lsm_slot(fe) + 1,
		.copp_idx = { q6adm_get_copp_id(copp) },
		.port_id = { be_id },
	};
	ret = q6adm_matrix_map(adm->dev, ADM_PATH_LIVE_REC, route, true);
	if (ret < 0) {
		q6adm_close(adm->dev, copp);
		return ret;
	}
	q6lsm_unroute_adm(pcm);
	pcm->adm = adm->dev;
	pcm->copp = copp;
	return 0;
}

static void q6lsm_read_work(struct work_struct *work)
{
	struct q6lsm_pcm *pcm = container_of(work, struct q6lsm_pcm, read_work);
	struct snd_pcm_runtime *runtime = pcm->substream->runtime;
	bool elapsed = false;
	int err = 0;

	scoped_guard(mutex, &pcm->lock) {
		struct q6lsm_read_done read;
		bool done;
		snd_pcm_sframes_t avail;
		u32 offset;
		u32 period = pcm->period_bytes;

		if (!pcm->buffering || q6lsm_session_dead(pcm->session))
			return;

		scoped_guard(spinlock_irq, &pcm->event_lock) {
			done = pcm->read_done;
			read = pcm->read;
			pcm->read_done = false;
		}
		offset = frames_to_bytes(runtime, pcm->produced);
		if (done && pcm->pending_read && read.token == (pcm->sequence & U16_MAX)) {
			pcm->pending_read = false;
			if (read.status || read.addr != pcm->lab.addr + offset ||
			    read.handle != pcm->lab.handle || read.offset >= period ||
			    read.bytes > period - read.offset || !read.bytes) {
				err = -EIO;
				break;
			}
			if (read.offset)
				memmove(pcm->lab.dma.area + offset,
					pcm->lab.dma.area + offset + read.offset, read.bytes);
			if (read.bytes < period)
				memset(pcm->lab.dma.area + offset + read.bytes, 0,
				       period - read.bytes);
			scoped_guard(spinlock_irq, &pcm->event_lock) {
				pcm->produced += runtime->period_size;
				if (pcm->produced >= runtime->buffer_size)
					pcm->produced -= runtime->buffer_size;
			}
			elapsed = true;
		}

		/* ALSA RESET rebases appl_ptr while the Listen session stays open. */
		avail = pcm->produced - (READ_ONCE(runtime->control->appl_ptr) % runtime->buffer_size);
		if (avail < 0)
			avail += runtime->buffer_size;
		if (!pcm->pending_read && avail + runtime->period_size < runtime->buffer_size) {
			offset = frames_to_bytes(runtime, pcm->produced);
			pcm->sequence++;
			err = q6lsm_read_buffer(pcm->session, &pcm->lab, offset, period,
					       pcm->sequence);
			pcm->pending_read = !err;
		}
	}
	if (elapsed)
		snd_pcm_period_elapsed(pcm->substream);
	if (err)
		snd_pcm_stop_xrun(pcm->substream);
}

static void q6lsm_pcm_event(void *priv, const struct apr_resp_pkt *pkt)
{
	struct q6lsm_pcm *pcm = priv;
	const u8 *data;
	struct q6lsm_event *event;
	u16 status, bytes;
	u32 lsw = 0, msw = 0;
	bool generic = false;
	unsigned int header;

	if (!pkt) {
		wake_up_all(&pcm->wait);
		return;
	}
	data = pkt->payload;
	switch (pkt->hdr.opcode) {
	case APR_BASIC_RSP_RESULT:
		if (pkt->payload_size < 2 * sizeof(u32))
			return;
		scoped_guard(spinlock_irq, &pcm->event_lock) {
			pcm->read = (struct q6lsm_read_done) {
				.token = pkt->hdr.token >> 16,
				.status = get_unaligned_le32(data + sizeof(u32)),
			};
			pcm->read_done = true;
		}
		schedule_work(&pcm->read_work);
		return;
	case Q6LSM_EVENT_READ_DONE:
		if (pkt->payload_size < 6 * sizeof(u32))
			return;
		scoped_guard(spinlock_irq, &pcm->event_lock) {
			pcm->read = (struct q6lsm_read_done) {
				.token = pkt->hdr.token >> 16,
				.status = get_unaligned_le32(data),
				.addr = get_unaligned_le64(data + 4),
				.handle = get_unaligned_le32(data + 12),
				.bytes = get_unaligned_le32(data + 16),
				.offset = get_unaligned_le32(data + 20),
			};
			pcm->read_done = true;
		}
		schedule_work(&pcm->read_work);
		return;
	case Q6LSM_EVENT_STATUS:
		header = 4;
		if (pkt->payload_size < header)
			return;
		status = data[0];
		bytes = data[2];
		break;
	case Q6LSM_EVENT_STATUS_V2:
		header = 2;
		if (pkt->payload_size < header)
			return;
		status = data[0];
		bytes = data[1];
		break;
	case Q6LSM_EVENT_STATUS_V3:
		header = 10;
		if (pkt->payload_size < header)
			return;
		lsw = get_unaligned_le32(data);
		msw = get_unaligned_le32(data + 4);
		status = data[8];
		bytes = data[9];
		break;
	case Q6LSM_EVENT_GENERIC:
		header = 4;
		if (pkt->payload_size < header)
			return;
		status = get_unaligned_le16(data);
		bytes = get_unaligned_le16(data + 2);
		generic = true;
		break;
	default:
		return;
	}
	if (bytes > pkt->payload_size - header || generic != READ_ONCE(pcm->generic))
		return;
	event = kmalloc_flex(*event, data, bytes);
	if (!event)
		return;
	event->timestamp_lsw = lsw;
	event->timestamp_msw = msw;
	event->status = status;
	event->generic = generic;
	event->bytes = bytes;
	memcpy(event->data, data + header, bytes);

	scoped_guard(spinlock_irq, &pcm->event_lock)
		kfree(xchg(&pcm->event, event));
	wake_up_all(&pcm->wait);
}

static int q6lsm_wait_event(struct q6lsm_pcm *pcm, unsigned int cmd, void __user *arg)
{
	const bool timestamp = cmd == SNDRV_LSM_EVENT_STATUS_V3;
	const bool generic = cmd == SNDRV_LSM_GENERIC_DET_EVENT;
	const size_t size = timestamp ? sizeof(struct snd_lsm_event_status_v3) :
		sizeof(struct snd_lsm_event_status);
	struct snd_lsm_event_status_v3 header = {};
	struct q6lsm_event *event __free(kfree) = NULL;
	u16 capacity;
	int ret;

	if (get_user(capacity, (u16 __user *)(arg + size - sizeof(capacity))))
		return -EFAULT;

	do {
		ret = wait_event_freezable(pcm->wait, READ_ONCE(pcm->abort) ||
					   READ_ONCE(pcm->event) ||
					   q6lsm_session_dead(pcm->session));
		if (ret)
			return ret;
		if (q6lsm_session_dead(pcm->session))
			return -ESHUTDOWN;

		scoped_guard(spinlock_irq, &pcm->event_lock) {
			if (pcm->abort) {
				pcm->abort = false;
				return 0;
			}
			if (pcm->event) {
				if (pcm->event->bytes > capacity)
					return -ENOMEM;
				event = xchg(&pcm->event, NULL);
			}
		}
	} while (!event);
	if (event->generic != generic)
		return -EINVAL;

	header.timestamp_lsw = event->timestamp_lsw;
	header.timestamp_msw = event->timestamp_msw;
	header.status = event->status;
	header.payload_size = event->bytes;
	if (copy_to_user(arg, (u8 *)&header + sizeof(header) - size, size) ||
	    copy_to_user(arg + size, event->data, event->bytes))
		return -EFAULT;

	guard(mutex)(&pcm->lock);
	if (event->status == LSM_VOICE_WAKEUP_STATUS_DETECTED && pcm->started &&
	    pcm->lab.handle && (pcm->lab_stages & BIT(pcm->config.num_stages - 1)) &&
	    !pcm->buffering) {
		pcm->buffering = true;
		schedule_work(&pcm->read_work);
	}
	return 0;
}

static int q6lsm_end_buffer(struct q6lsm_pcm *pcm)
{
	int ret = 0;

	if (pcm->buffering) {
		ret = q6lsm_command(pcm->session, Q6LSM_END_BUFFER);
		pcm->buffering = false;
		pcm->pending_read = false;
	}
	return ret;
}

static int q6lsm_stop(struct q6lsm_pcm *pcm)
{
	int end = q6lsm_end_buffer(pcm);
	int ret;

	if (!pcm->started)
		return end;
	ret = q6lsm_command(pcm->session, Q6LSM_STOP);
	if (!ret)
		pcm->started = false;
	return ret ?: end;
}

static int q6lsm_set_lab(struct q6lsm_pcm *pcm, struct q6lsm_param param, unsigned int stage,
			 u32 enable)
{
	bool last = stage + 1 == pcm->config.num_stages;
	const __le32 on = cpu_to_le32(enable);
	const __le32 off = 0;
	const __le32 config[] = { cpu_to_le32(1), cpu_to_le32(250) };
	int ret;

	if (enable > 1 || (enable && last && !pcm->lab.dma.area))
		return -EINVAL;
	if (!!(pcm->lab_stages & BIT(stage)) == enable)
		return 0;

	if (last && enable) {
		ret = q6lsm_map_buffer(pcm->session, &pcm->lab);
		if (ret)
			return ret;
	}
	if (last && !enable) {
		ret = q6lsm_end_buffer(pcm);
		if (ret)
			return ret;
	}

	param.param = Q6LSM_PARAM_LAB_ENABLE;
	ret = q6lsm_set_param(pcm->session, &param, &on, sizeof(on), true);
	if (ret)
		return ret;
	if (enable) {
		param.param = Q6LSM_PARAM_LAB_CONFIG;
		ret = q6lsm_set_param(pcm->session, &param, config, sizeof(config), true);
		if (ret) {
			param.param = Q6LSM_PARAM_LAB_ENABLE;
			q6lsm_set_param(pcm->session, &param, &off, sizeof(off), true);
			return ret;
		}
		pcm->lab_stages |= BIT(stage);
	} else {
		pcm->lab_stages &= ~BIT(stage);
	}
	return 0;
}

static int q6lsm_parameter(struct q6lsm_pcm *pcm, const struct lsm_params_info_v2 *user)
{
	const struct q6lsm_param param = { user->module_id, user->param_id, user->instance_id };
	const void __user *data = (void __user *)(unsigned long)user->param_data;
	unsigned int stage = user->stage_idx;
	unsigned int bytes = user->param_size;

	void *buf __free(kvfree) = NULL;
	__le32 payload[3] = { cpu_to_le32(1) };
	size_t size;
	int ret;

	if (stage >= pcm->config.num_stages)
		return -EINVAL;

	switch (user->param_type) {
	case LSM_ENDPOINT_DETECT_THRESHOLD: {
		struct snd_lsm_ep_det_thres thresholds;

		if (bytes != sizeof(thresholds))
			return -EINVAL;
		if (copy_from_user(&thresholds, data, sizeof(thresholds)))
			return -EFAULT;
		payload[1] = cpu_to_le32(thresholds.epd_begin);
		payload[2] = cpu_to_le32(thresholds.epd_end);
		size = sizeof(payload);
		break;
	}
	case LSM_OPERATION_MODE: {
		struct snd_lsm_detect_mode mode;

		if (bytes != sizeof(mode))
			return -EINVAL;
		if (copy_from_user(&mode, data, sizeof(mode)))
			return -EFAULT;
		if (mode.mode != LSM_MODE_KEYWORD_ONLY_DETECTION &&
		    mode.mode != LSM_MODE_USER_KEYWORD_DETECTION)
			return -EINVAL;
		payload[1] = cpu_to_le32((mode.mode == LSM_MODE_KEYWORD_ONLY_DETECTION ? 1 : 3) |
					(mode.detect_failure ? BIT(2) : 0));
		size = 2 * sizeof(u32);
		break;
	}
	case LSM_POLLING_ENABLE: {
		struct snd_lsm_poll_enable poll;

		if (bytes != sizeof(poll))
			return -EINVAL;
		if (copy_from_user(&poll, data, sizeof(poll)))
			return -EFAULT;
		payload[1] = cpu_to_le32(!!poll.poll_en);
		size = 2 * sizeof(u32);
		break;
	}
	case LSM_GAIN: {
		struct snd_lsm_gain gain;

		if (bytes != sizeof(gain))
			return -EINVAL;
		if (copy_from_user(&gain, data, sizeof(gain)))
			return -EFAULT;
		payload[1] = cpu_to_le32(gain.gain);
		size = 2 * sizeof(u32);
		break;
	}
	case LSM_MIN_CONFIDENCE_LEVELS: {
		u8 confidence[256] = {};

		if (!bytes || bytes > U8_MAX)
			return -EINVAL;
		confidence[0] = bytes;
		if (copy_from_user(confidence + 1, data, bytes))
			return -EFAULT;
		return q6lsm_set_param(pcm->session, &param, confidence,
				       ALIGN(bytes + 1, 4), false);
	}
	case LSM_REG_SND_MODEL:
	case LSM_CUSTOM_PARAMS: {
		u32 limit = user->param_type == LSM_REG_SND_MODEL ? LSM_MODEL_MAX : U16_MAX;

		if (!bytes || bytes > limit)
			return -EINVAL;
		buf = vmemdup_user(data, bytes);
		if (IS_ERR(buf)) {
			ret = PTR_ERR(buf);
			buf = NULL;
			return ret;
		}
		if (user->param_type == LSM_CUSTOM_PARAMS)
			return q6lsm_set_custom_params(pcm->session, buf, bytes);
		return q6lsm_set_model(pcm->session, &pcm->model[stage], &param, buf, bytes,
				       pcm->config.stage_info[stage].app_type);
	}
	case LSM_DEREG_SND_MODEL:
		ret = q6lsm_set_param(pcm->session, &param, NULL, 0, false);
		if (!ret)
			q6lsm_release_buffer(pcm->session, &pcm->model[stage]);
		return ret;
	case LSM_LAB_CONTROL: {
		u32 enable;

		if (bytes != sizeof(enable))
			return -EINVAL;
		if (get_user(enable, (u32 __user *)data))
			return -EFAULT;
		return q6lsm_set_lab(pcm, param, stage, enable);
	}
	case LSM_DET_EVENT_TYPE: {
		struct snd_lsm_det_event_type type;

		if (bytes != sizeof(type))
			return -EINVAL;
		if (copy_from_user(&type, data, sizeof(type)))
			return -EFAULT;
		if (type.event_type > LSM_DET_EVENT_TYPE_GENERIC)
			return -EINVAL;
		payload[1] = cpu_to_le32(type.event_type);
		payload[2] = cpu_to_le32(type.mode);
		ret = q6lsm_set_param(pcm->session, &param, payload, sizeof(payload), false);
		if (!ret)
			WRITE_ONCE(pcm->generic, type.event_type == LSM_DET_EVENT_TYPE_GENERIC);
		return ret;
	}
	default:
		return -EINVAL;
	}
	return q6lsm_set_param(pcm->session, &param, payload, size, false);
}

static int q6lsm_params(struct q6lsm_pcm *pcm, unsigned int cmd, const void __user *arg)
{
	const bool compat = in_compat_syscall();
	const bool v2 = _IOC_NR(cmd) == _IOC_NR(SNDRV_LSM_SET_MODULE_PARAMS_V2);
	struct snd_lsm_module_params cfg;
	const void __user *params;
	unsigned int stride;
	int ret;

	if (compat) {
		struct q6lsm_compat_params c;

		if (cmd != (v2 ? LSM_PARAMS_COMPAT_V2 : LSM_PARAMS_COMPAT))
			return -ENOTTY;
		if (copy_from_user(&c, arg, sizeof(c)))
			return -EFAULT;
		cfg.num_params = c.num_params;
		cfg.data_size = c.data_size;
		params = compat_ptr(c.params);
		stride = v2 ? sizeof(struct q6lsm_compat_param_v2) :
			      sizeof(struct q6lsm_compat_param);
	} else {
		if (cmd != (v2 ? SNDRV_LSM_SET_MODULE_PARAMS_V2 : SNDRV_LSM_SET_MODULE_PARAMS))
			return -ENOTTY;
		if (copy_from_user(&cfg, arg, sizeof(cfg)))
			return -EFAULT;
		params = (void __user *)(unsigned long)cfg.params;
		stride = v2 ? sizeof(struct lsm_params_info_v2) : sizeof(struct lsm_params_info);
	}
	if (!cfg.num_params || cfg.num_params > LSM_PARAM_MAX ||
	    cfg.data_size != cfg.num_params * stride)
		return -EINVAL;

	for (unsigned int i = 0; i < cfg.num_params; i++) {
		struct lsm_params_info_v2 param = {};
		const void __user *item = params + i * stride;

		if (compat) {
			struct q6lsm_compat_param_v2 c = {};

			if (copy_from_user(&c, item, stride))
				return -EFAULT;
			param = (struct lsm_params_info_v2) {
				.module_id = c.param.module,
				.param_id = c.param.param,
				.param_size = c.param.size,
				.param_data = (void *)(unsigned long)compat_ptr(c.param.data),
				.param_type = c.param.type,
				.instance_id = c.instance,
				.stage_idx = c.stage,
			};
		} else if (v2) {
			if (copy_from_user(&param, item, stride))
				return -EFAULT;
		} else {
			struct lsm_params_info old;

			if (copy_from_user(&old, item, stride))
				return -EFAULT;
			param = (struct lsm_params_info_v2) {
				.module_id = old.module_id,
				.param_id = old.param_id,
				.param_size = old.param_size,
				.param_data = old.param_data,
				.param_type = old.param_type,
			};
		}
		ret = q6lsm_parameter(pcm, &param);
		if (ret)
			return ret;
	}
	return 0;
}

static int q6lsm_instance_id(struct snd_soc_card *card)
{
	struct snd_soc_pcm_runtime *be;

	for_each_card_rtds(card, be) {
		struct snd_soc_component *routing;

		routing = snd_soc_rtdcom_lookup(be, Q6ROUTING_COMPONENT_NAME);

		if (routing)
			return q6adm_get_instance_id_support(routing->dev->parent);
	}
	return -ENODEV;
}

static int q6lsm_pcm_ioctl(struct snd_soc_component *component, struct snd_pcm_substream *substream,
			   unsigned int cmd, void __user *arg)
{
	struct q6lsm_pcm *pcm = substream->runtime->private_data;
	u32 value;
	int ret;

	if (cmd == SNDRV_LSM_EVENT_STATUS || cmd == SNDRV_LSM_EVENT_STATUS_V3 ||
	    cmd == SNDRV_LSM_GENERIC_DET_EVENT)
		return q6lsm_wait_event(pcm, cmd, arg);
	if (cmd == SNDRV_LSM_ABORT_EVENT) {
		scoped_guard(spinlock_irq, &pcm->event_lock)
			pcm->abort = true;
		wake_up_all(&pcm->wait);
		return 0;
	}

	guard(mutex)(&pcm->lock);
	if (q6lsm_session_dead(pcm->session))
		return -ESHUTDOWN;

	if (cmd == SNDRV_LSM_SET_SESSION_DATA || cmd == SNDRV_LSM_SET_SESSION_DATA_V2) {
		struct snd_lsm_session_data_v2 config = { .num_stages = 1 };

		if (pcm->opened)
			return -EBUSY;
		if (copy_from_user(&config, arg, _IOC_SIZE(cmd)))
			return -EFAULT;
		if (config.app_id != LSM_VOICE_WAKEUP_APP_ID_V2 || !config.num_stages ||
		    config.num_stages > LSM_MAX_STAGES_PER_SESSION)
			return -EINVAL;
		for (unsigned int i = 0; i < config.num_stages; i++)
			if (config.stage_info[i].lpi_enable > 1)
				return -EINVAL;
		ret = q6lsm_instance_id(component->card);
		if (ret < 0)
			return ret;
		ret = q6lsm_open_session(pcm->session, &config, ret);
		if (ret == -ETIMEDOUT)
			q6lsm_retire_session(pcm->session);
		if (!ret) {
			pcm->config = config;
			pcm->opened = true;
		}
		return ret;
	}

	if (_IOC_TYPE(cmd) != 'U' || !_IOC_NR(cmd) || _IOC_NR(cmd) > 0x13)
		return -ENOTTY;
	if (!pcm->opened)
		return -EBADFD;
	if (_IOC_NR(cmd) == _IOC_NR(SNDRV_LSM_SET_MODULE_PARAMS) ||
	    _IOC_NR(cmd) == _IOC_NR(SNDRV_LSM_SET_MODULE_PARAMS_V2))
		return q6lsm_params(pcm, cmd, arg);

	switch (cmd) {
	case SNDRV_LSM_SET_INPUT_HW_PARAMS: {
		struct snd_lsm_input_hw_params input;

		if (copy_from_user(&input, arg, sizeof(input)))
			return -EFAULT;
		if ((input.sample_rate != 16000 && input.sample_rate != 48000) ||
		    (input.bit_width != 16 && input.bit_width != 24) || !input.num_channels ||
		    input.num_channels > LSM_INPUT_NUM_CHANNELS_MAX)
			return -EINVAL;
		pcm->input = input;
		return 0;
	}
	case SNDRV_LSM_SET_PORT:
		return q6lsm_set_port(pcm);
	case SNDRV_LSM_SET_FWK_MODE_CONFIG: {
		const struct q6lsm_param param = { Q6LSM_MOD_FRAMEWORK, Q6LSM_PARAM_EVENT_MODE };

		if (get_user(value, (u32 __user *)arg))
			return -EFAULT;
		if (value == pcm->event_mode || !q6lsm_uses_topology(pcm->session))
			return 0;
		if (value > LSM_EVENT_TIME_STAMP_MODE)
			return -EINVAL;
		const __le32 data[] = { cpu_to_le32(1), cpu_to_le32(value) };

		ret = q6lsm_set_param(pcm->session, &param, data, sizeof(data), false);
		if (!ret)
			pcm->event_mode = value;
		return ret;
	}
	case SNDRV_LSM_LAB_CONTROL:
		if (get_user(value, (u32 __user *)arg))
			return -EFAULT;
		if (pcm->config.num_stages != 1)
			return -EINVAL;
		return q6lsm_set_lab(pcm, (struct q6lsm_param) { Q6LSM_MOD_LAB }, 0, value);
	case SNDRV_LSM_STOP_LAB:
		return q6lsm_end_buffer(pcm);
	case SNDRV_LSM_START:
		if (!pcm->prepared)
			return -EBADFD;
		if (pcm->started)
			return 0;
		ret = q6lsm_command(pcm->session, Q6LSM_START);
		if (!ret)
			pcm->started = true;
		return ret;
	case SNDRV_LSM_STOP:
		return q6lsm_stop(pcm);
	default:
		return -ENOTTY;
	}
}

static int q6lsm_pcm_open(struct snd_soc_component *component, struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct q6lsm_pcm *pcm __free(kfree) = NULL;
	int ret;

	snd_soc_set_runtime_hwparams(substream, &q6lsm_hw);
	ret = snd_pcm_hw_constraint_integer(substream->runtime, SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret)
		return ret;

	pcm = kzalloc_obj(*pcm);
	if (!pcm)
		return -ENOMEM;
	pcm->substream = substream;
	init_waitqueue_head(&pcm->wait);
	mutex_init(&pcm->lock);
	spin_lock_init(&pcm->event_lock);
	INIT_WORK(&pcm->read_work, q6lsm_read_work);
	pcm->session = q6lsm_alloc_session(component->dev, q6lsm_slot(rtd) + 1,
					   q6lsm_pcm_event, pcm);
	if (IS_ERR(pcm->session))
		return PTR_ERR(pcm->session);
	substream->runtime->private_data = no_free_ptr(pcm);
	return 0;
}

static int q6lsm_pcm_hw_params(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params)
{
	struct q6lsm_pcm *pcm = substream->runtime->private_data;
	int ret;

	guard(mutex)(&pcm->lock);
	pcm->period_bytes = params_period_bytes(params);
	pcm->input = (struct snd_lsm_input_hw_params) {
		.sample_rate = params_rate(params),
		.bit_width = params_width(params),
		.num_channels = params_channels(params),
	};
	ret = q6lsm_alloc_buffer(pcm->session, &pcm->lab, params_buffer_bytes(params));
	if (!ret && pcm->lab_stages & BIT(pcm->config.num_stages - 1))
		ret = q6lsm_map_buffer(pcm->session, &pcm->lab);
	return ret;
}

static int q6lsm_pcm_prepare(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream)
{
	struct q6lsm_pcm *pcm = substream->runtime->private_data;
	int ret;

	guard(mutex)(&pcm->lock);
	if (!pcm->opened)
		return -EBADFD;
	ret = q6lsm_end_buffer(pcm);
	if (ret)
		return ret;
	scoped_guard(spinlock_irq, &pcm->event_lock)
		pcm->produced = 0;
	if (pcm->prepared)
		return 0;
	ret = q6lsm_set_media(pcm);
	if (!ret)
		ret = q6lsm_route(pcm, snd_soc_substream_to_rtd(substream));
	if (!ret)
		pcm->prepared = true;
	return ret;
}

static int q6lsm_pcm_hw_free(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream)
{
	struct q6lsm_pcm *pcm = substream->runtime->private_data;
	int ret;

	guard(mutex)(&pcm->lock);
	ret = q6lsm_stop(pcm);
	pcm->prepared = false;
	q6lsm_unroute_adm(pcm);
	q6lsm_release_buffer(pcm->session, &pcm->lab);
	return ret;
}

static int q6lsm_pcm_trigger(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream, int cmd)
{
	struct q6lsm_pcm *pcm = substream->runtime->private_data;
	int ret;

	if (cmd != SNDRV_PCM_TRIGGER_STOP)
		return 0;

	guard(mutex)(&pcm->lock);
	ret = q6lsm_stop(pcm);
	if (ret && ret != -ESHUTDOWN)
		dev_dbg(component->dev, "failed to stop Listen session: %d\n", ret);
	pcm->prepared = false;
	q6lsm_unroute_adm(pcm);
	return 0;
}

static int q6lsm_pcm_close(struct snd_soc_component *component, struct snd_pcm_substream *substream)
{
	struct q6lsm_pcm *pcm = substream->runtime->private_data;

	scoped_guard(mutex, &pcm->lock) {
		q6lsm_stop(pcm);
		if (pcm->opened && q6lsm_command(pcm->session, Q6LSM_CLOSE_TX))
			q6lsm_retire_session(pcm->session);
		for (unsigned int i = 0; i < ARRAY_SIZE(pcm->model); i++)
			q6lsm_release_buffer(pcm->session, &pcm->model[i]);
		q6lsm_release_buffer(pcm->session, &pcm->lab);
	}
	q6lsm_free_session(pcm->session);
	cancel_work_sync(&pcm->read_work);
	kfree(pcm->event);
	kfree(pcm);
	substream->runtime->private_data = NULL;
	return 0;
}

static snd_pcm_uframes_t q6lsm_pcm_pointer(struct snd_soc_component *component,
					  struct snd_pcm_substream *substream)
{
	struct q6lsm_pcm *pcm = substream->runtime->private_data;

	guard(spinlock_irq)(&pcm->event_lock);
	return pcm->produced;
}

static int q6lsm_pcm_copy(struct snd_soc_component *component, struct snd_pcm_substream *substream,
			   int channel, unsigned long pos, struct iov_iter *iter,
			   unsigned long bytes)
{
	struct q6lsm_pcm *pcm = substream->runtime->private_data;

	guard(mutex)(&pcm->lock);
	if (!pcm->lab.dma.area || pos > pcm->lab.dma.bytes || bytes > pcm->lab.dma.bytes - pos)
		return -EINVAL;
	if (copy_to_iter(pcm->lab.dma.area + pos, bytes, iter) != bytes)
		return -EFAULT;
	return 0;
}

static int q6lsm_pcm_ack(struct snd_soc_component *component, struct snd_pcm_substream *substream)
{
	struct q6lsm_pcm *pcm = substream->runtime->private_data;

	if (READ_ONCE(pcm->buffering))
		schedule_work(&pcm->read_work);
	return 0;
}

static int q6lsm_pcm_new(struct snd_soc_component *component, struct snd_soc_pcm_runtime *rtd)
{
	char cfg_name[SNDRV_CTL_ELEM_ID_NAME_MAXLEN];
	char mix_name[SNDRV_CTL_ELEM_ID_NAME_MAXLEN];
	char raw_name[SNDRV_CTL_ELEM_ID_NAME_MAXLEN];
	unsigned int slot = q6lsm_slot(rtd);
	struct snd_kcontrol_new ctls[] = {
		{
			.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
			.name = cfg_name,
			.info = q6lsm_stream_cfg_info,
			.get = q6lsm_stream_cfg_get,
			.put = q6lsm_stream_cfg_put,
			.private_value = slot,
		},
		{
			.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
			.name = mix_name,
			.info = q6lsm_channel_mix_info,
			.get = q6lsm_channel_mix_get,
			.put = q6lsm_channel_mix_put,
			.private_value = slot,
		},
		{
			.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
			.name = raw_name,
			.info = q6lsm_unprocessed_info,
			.get = q6lsm_unprocessed_get,
			.put = q6lsm_unprocessed_put,
			.private_value = slot,
		},
	};

	snprintf(cfg_name, sizeof(cfg_name), "Listen Stream %d App Type Cfg", rtd->pcm->device);
	snprintf(mix_name, sizeof(mix_name), "Listen Stream %d Channel Mix Cfg", rtd->pcm->device);
	snprintf(raw_name, sizeof(raw_name), "Listen Stream %d Unprocessed Data", rtd->pcm->device);
	return snd_soc_add_component_controls(component, ctls, ARRAY_SIZE(ctls));
}

#define LSM_FE(x) "LSM" #x
#define LSM_DAI(x) { \
	.name = LSM_FE(x), \
	.id = Q6LSM_PCM_FIRST + x - 1, \
	.capture = { \
		.stream_name = LSM_FE(x) " Capture", \
		.channels_min = 1, \
		.channels_max = LSM_INPUT_NUM_CHANNELS_MAX, \
		.rates = LSM_RATES, \
		.formats = LSM_FORMATS, \
	}, \
}

#define LSM_LINK(x) \
	static const struct soc_enum q6lsm_port##x = \
		SOC_ENUM_SINGLE(SND_SOC_NOPM, x - 1, ARRAY_SIZE(q6lsm_ports), q6lsm_ports); \
	static const struct snd_kcontrol_new q6lsm_switches##x[] = { \
		SOC_DAPM_SINGLE("SLIMBUS_1_TX", SND_SOC_NOPM, 0, 1, 0), \
		SOC_DAPM_SINGLE("SLIMBUS_5_TX", SND_SOC_NOPM, 0, 1, 0), \
	}

LSM_LINK(1);
LSM_LINK(2);
LSM_LINK(3);
LSM_LINK(4);
LSM_LINK(5);
LSM_LINK(6);
LSM_LINK(7);
LSM_LINK(8);

#define LSM_PORT_CTL(x) \
	SOC_ENUM_EXT(LSM_FE(x) " Port", q6lsm_port##x, q6lsm_port_get, q6lsm_port_put)
#define LSM_WIDGET(x) \
	SND_SOC_DAPM_MIXER(LSM_FE(x) " Mixer", SND_SOC_NOPM, 0, 0, \
			   q6lsm_switches##x, ARRAY_SIZE(q6lsm_switches##x))
#define LSM_ROUTE(x, name) \
	{ LSM_FE(x) " Mixer", name, name }
#define LSM_CAPTURE(x) \
	{ LSM_FE(x) " Capture", NULL, LSM_FE(x) " Mixer" }

static const struct soc_enum q6lsm_mad1 =
	SOC_ENUM_SINGLE(SND_SOC_NOPM, 0, ARRAY_SIZE(q6lsm_functions), q6lsm_functions);
static const struct soc_enum q6lsm_mad5 =
	SOC_ENUM_SINGLE(SND_SOC_NOPM, 1, ARRAY_SIZE(q6lsm_functions), q6lsm_functions);
static const struct soc_enum q6lsm_rate = SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(q6lsm_rates), q6lsm_rates);
static const struct soc_enum q6lsm_format =
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(q6lsm_formats), q6lsm_formats);

static const struct snd_kcontrol_new q6lsm_controls[] = {
	LSM_PORT_CTL(1), LSM_PORT_CTL(2), LSM_PORT_CTL(3), LSM_PORT_CTL(4),
	LSM_PORT_CTL(5), LSM_PORT_CTL(6), LSM_PORT_CTL(7), LSM_PORT_CTL(8),
	SOC_ENUM_EXT("SLIMBUS_1_TX LSM Function", q6lsm_mad1, q6lsm_backend_get, q6lsm_backend_put),
	SOC_ENUM_EXT("SLIMBUS_5_TX LSM Function", q6lsm_mad5, q6lsm_backend_get, q6lsm_backend_put),
	SOC_ENUM_EXT("SLIM_1_TX SampleRate", q6lsm_rate, q6lsm_backend_get, q6lsm_backend_put),
	SOC_ENUM_EXT("SLIM_1_TX Format", q6lsm_format, q6lsm_backend_get, q6lsm_backend_put),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Listen App Type Config V2",
		.info = q6lsm_app_info,
		.get = q6lsm_app_get,
		.put = q6lsm_app_put,
	},
};

static const struct snd_soc_dapm_widget q6lsm_widgets[] = {
	LSM_WIDGET(1), LSM_WIDGET(2), LSM_WIDGET(3), LSM_WIDGET(4),
	LSM_WIDGET(5), LSM_WIDGET(6), LSM_WIDGET(7), LSM_WIDGET(8),
};

static const struct snd_soc_dapm_route q6lsm_routes[] = {
	LSM_ROUTE(1, "SLIMBUS_1_TX"), LSM_ROUTE(1, "SLIMBUS_5_TX"), LSM_CAPTURE(1),
	LSM_ROUTE(2, "SLIMBUS_1_TX"), LSM_ROUTE(2, "SLIMBUS_5_TX"), LSM_CAPTURE(2),
	LSM_ROUTE(3, "SLIMBUS_1_TX"), LSM_ROUTE(3, "SLIMBUS_5_TX"), LSM_CAPTURE(3),
	LSM_ROUTE(4, "SLIMBUS_1_TX"), LSM_ROUTE(4, "SLIMBUS_5_TX"), LSM_CAPTURE(4),
	LSM_ROUTE(5, "SLIMBUS_1_TX"), LSM_ROUTE(5, "SLIMBUS_5_TX"), LSM_CAPTURE(5),
	LSM_ROUTE(6, "SLIMBUS_1_TX"), LSM_ROUTE(6, "SLIMBUS_5_TX"), LSM_CAPTURE(6),
	LSM_ROUTE(7, "SLIMBUS_1_TX"), LSM_ROUTE(7, "SLIMBUS_5_TX"), LSM_CAPTURE(7),
	LSM_ROUTE(8, "SLIMBUS_1_TX"), LSM_ROUTE(8, "SLIMBUS_5_TX"), LSM_CAPTURE(8),
};

static struct snd_soc_dai_driver q6lsm_dais[] = {
	LSM_DAI(1), LSM_DAI(2), LSM_DAI(3), LSM_DAI(4),
	LSM_DAI(5), LSM_DAI(6), LSM_DAI(7), LSM_DAI(8),
};

static int q6lsm_xlate(struct snd_soc_component *component, const struct of_phandle_args *args,
		       const char **name)
{
	unsigned int slot;

	if (args->args_count != 1)
		return -EINVAL;
	slot = args->args[0] - Q6LSM_PCM_FIRST;
	if (slot >= ARRAY_SIZE(q6lsm_dais))
		return -EINVAL;
	*name = q6lsm_dais[slot].name;
	return 0;
}

static const struct snd_soc_component_driver q6lsm_pcm_component = {
	.name = "q6lsm-pcm",
	.controls = q6lsm_controls,
	.num_controls = ARRAY_SIZE(q6lsm_controls),
	.dapm_widgets = q6lsm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(q6lsm_widgets),
	.dapm_routes = q6lsm_routes,
	.num_dapm_routes = ARRAY_SIZE(q6lsm_routes),
	.of_xlate_dai_name = q6lsm_xlate,
	.use_dai_pcm_id = true,
	.pcm_new = q6lsm_pcm_new,
	.open = q6lsm_pcm_open,
	.close = q6lsm_pcm_close,
	.hw_params = q6lsm_pcm_hw_params,
	.prepare = q6lsm_pcm_prepare,
	.hw_free = q6lsm_pcm_hw_free,
	.trigger = q6lsm_pcm_trigger,
	.user_ioctl = q6lsm_pcm_ioctl,
	.pointer = q6lsm_pcm_pointer,
	.copy = q6lsm_pcm_copy,
	.ack = q6lsm_pcm_ack,
};

int q6lsm_register_pcm(struct device *dev)
{
	struct q6lsm_pcm_data *data;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	mutex_init(&data->lock);
	for (unsigned int i = 0; i < Q6LSM_MAX_SESSIONS; i++)
		data->link[i].adm.legacy_be = -1;
	q6lsm_set_pcm_data(dev, data);

	return devm_snd_soc_register_component(dev, &q6lsm_pcm_component, q6lsm_dais,
					       ARRAY_SIZE(q6lsm_dais));
}
