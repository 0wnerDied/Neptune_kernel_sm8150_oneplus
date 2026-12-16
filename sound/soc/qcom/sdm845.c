// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2018, The Linux Foundation. All rights reserved.
 */

#include <dt-bindings/sound/qcom,q6afe.h>
#include <dt-bindings/sound/qcom,q6asm.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/mfd/wcd934x/wcd934x.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/oneplus/guacamole.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_qos.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/remoteproc/qcom_rproc.h>
#include <linux/soc/qcom/apr.h>
#include <linux/workqueue.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/jack.h>
#include <sound/soc.h>
#include <linux/soundwire/sdw.h>
#include <uapi/linux/input-event-codes.h>
#include "common.h"
#include "qdsp6/q6afe.h"
#include "qdsp6/q6core.h"
#include "qdsp6/q6lsm.h"
#include "qdsp6/q6afe-proxy.h"
#include "qdsp6/q6elliptic.h"
#include "qdsp6/q6routing.h"
#include "qdsp6/q6voice.h"
#include "sdm845-displayport.h"
#include "sdw.h"
#include "../codecs/rt5663.h"

#define DRIVER_NAME	"sdm845"
#define DEFAULT_SAMPLE_RATE_48K		48000
#define DEFAULT_MCLK_RATE		24576000
#define TDM_BCLK_RATE		6144000
#define MI2S_BCLK_RATE		1536000
#define LEFT_SPK_TDM_TX_MASK    0x30
#define RIGHT_SPK_TDM_TX_MASK   0xC0
#define SPK_TDM_RX_MASK         0x03
#define NUM_TDM_SLOTS           8
#define SLIM_MAX_TX_PORTS 16
#define SLIM_MAX_RX_PORTS 13
#define WCD934X_DEFAULT_MCLK_RATE	9600000
#define GUACAMOLE_BT_RX_CHANNEL		157
#define GUACAMOLE_BT_TX_CHANNEL		161
#define GUACAMOLE_QUAT_MI2S_BCLK	(DEFAULT_SAMPLE_RATE_48K * 2 * 32)
#define GUACAMOLE_SLIM0_HOSTLESS_PCM	5
#define GUACAMOLE_VI_PCM_DEVICE		35
#define GUACAMOLE_A2DP_ABR_PCM		40
#define GUACAMOLE_ULTRASOUND_RX_PCM	44
#define GUACAMOLE_ULTRASOUND_TX_PCM	37
#define GUACAMOLE_RECEIVER_BOB_UA	2000000
#define GUACAMOLE_RECEIVER_LDO_UV	3312000
#define GUACAMOLE_LL_QOS_US		300

enum guacamole_bt_rate_scope {
	GUACAMOLE_BT_RATE_BOTH,
	GUACAMOLE_BT_RATE_RX,
	GUACAMOLE_BT_RATE_TX,
};

enum guacamole_be_id {
	GUACAMOLE_BE_SLIM0_RX,
	GUACAMOLE_BE_SLIM1_RX,
	GUACAMOLE_BE_SLIM2_RX,
	GUACAMOLE_BE_SLIM5_RX,
	GUACAMOLE_BE_SLIM6_RX,
	GUACAMOLE_BE_SLIM0_TX,
	GUACAMOLE_BE_SLIM1_TX,
	GUACAMOLE_BE_QUAT_MI2S_RX,
	GUACAMOLE_BE_QUAT_MI2S_TX,
	GUACAMOLE_BE_AFE_LOOPBACK_TX,
	GUACAMOLE_BE_VI_FEED_TX,
	GUACAMOLE_BE_COUNT,
};

struct guacamole_be_cfg {
	unsigned int channels;
	unsigned int format;
	unsigned int rate;
};

enum guacamole_receiver_power_state {
	GUACAMOLE_RECEIVER_OFF,
	GUACAMOLE_RECEIVER_BOB_ON,
	GUACAMOLE_RECEIVER_LDO_VOLTAGE,
	GUACAMOLE_RECEIVER_LDO_ON,
};

struct guacamole_receiver_power {
	struct regulator *bob;
	struct regulator *ldo;
	struct mutex lock; /* Protects the ordered supply transitions. */
	enum guacamole_receiver_power_state state;
	bool manual;
	bool ultrasound;
};

struct sdm845_snd_data {
	struct snd_soc_jack jack;
	struct snd_soc_jack buttons;
	struct notifier_block button_nb;
	struct guacamole_dp_audio dp;
	bool jack_setup;
	bool slim_port_setup;
	struct mutex bt_rate_lock; /* Protects paired RX and TX rate updates. */
	unsigned int bt_rate[SNDRV_PCM_STREAM_LAST + 1];
	struct mutex be_cfg_lock; /* Protects backend channel, format and rate updates. */
	struct guacamole_be_cfg be_cfg[GUACAMOLE_BE_COUNT];
	struct mutex ll_qos_lock; /* Serializes MultiMedia5_RX CPU latency QoS votes. */
	struct pm_qos_request ll_qos_req;
	bool ll_qos_active;
	bool stream_prepared[AFE_PORT_MAX];
	struct pinctrl *quat_pinctrl;
	struct pinctrl_state *quat_mi2s_active;
	struct pinctrl_state *quat_mi2s_idle;
	struct guacamole_receiver_power receiver_power;
	uint32_t pri_mi2s_clk_count;
	uint32_t sec_mi2s_clk_count;
	uint32_t quat_mi2s_clk_count;
	uint32_t quat_tdm_clk_count;
	struct snd_soc_card *card;
	struct mutex ssr_lock; /* Serializes sound card OFFLINE/ONLINE updates. */
	struct work_struct ssr_online_work;
	struct notifier_block lpass_ssr_nb;
	void *lpass_ssr_handle;
	struct notifier_block wcd_ssr_nb;
	struct wcd934x_ddata *wcd_ddata;
	struct device *wcd_dev;
	struct apr_device *ssr_apr_devs[8];
	unsigned int num_ssr_apr_devs;
	bool wcd_ssr_registered;
	bool card_offline;
	bool ssr_want_online;
};

static struct snd_soc_jack_pin sdm845_jack_pins[] = {
	{
		.pin = "Headphone Jack",
		.mask = SND_JACK_HEADPHONE,
	},
	{
		.pin = "Headset Mic",
		.mask = SND_JACK_MICROPHONE,
	},
};

static unsigned int tdm_slot_offset[8] = {0, 4, 8, 12, 16, 20, 24, 28};

static const char * const guacamole_bt_rate_names[] = {
	"KHZ_8", "KHZ_16", "KHZ_44P1", "KHZ_48", "KHZ_88P2", "KHZ_96",
};

static const unsigned int guacamole_bt_rates[] = {
	8000, 16000, 44100, 48000, 88200, 96000,
};

static_assert(ARRAY_SIZE(guacamole_bt_rate_names) == ARRAY_SIZE(guacamole_bt_rates));

static SOC_ENUM_SINGLE_DECL(guacamole_bt_rate, SND_SOC_NOPM,
			    GUACAMOLE_BT_RATE_BOTH, guacamole_bt_rate_names);
static SOC_ENUM_SINGLE_DECL(guacamole_bt_rate_rx, SND_SOC_NOPM,
			    GUACAMOLE_BT_RATE_RX, guacamole_bt_rate_names);
static SOC_ENUM_SINGLE_DECL(guacamole_bt_rate_tx, SND_SOC_NOPM,
			    GUACAMOLE_BT_RATE_TX, guacamole_bt_rate_names);

static int guacamole_bt_rate_get(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(control);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	int stream = e->shift_l == GUACAMOLE_BT_RATE_TX ?
		     SNDRV_PCM_STREAM_CAPTURE : SNDRV_PCM_STREAM_PLAYBACK;

	guard(mutex)(&data->bt_rate_lock);
	value->value.enumerated.item[0] = data->bt_rate[stream];
	return 0;
}

static int guacamole_bt_rate_put(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(control);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int rate = value->value.enumerated.item[0];
	bool changed = false;

	if (rate >= ARRAY_SIZE(guacamole_bt_rates))
		return -EINVAL;

	guard(mutex)(&data->bt_rate_lock);
	if (e->shift_l != GUACAMOLE_BT_RATE_TX &&
	    data->bt_rate[SNDRV_PCM_STREAM_PLAYBACK] != rate) {
		data->bt_rate[SNDRV_PCM_STREAM_PLAYBACK] = rate;
		changed = true;
	}
	if (e->shift_l != GUACAMOLE_BT_RATE_RX &&
	    data->bt_rate[SNDRV_PCM_STREAM_CAPTURE] != rate) {
		data->bt_rate[SNDRV_PCM_STREAM_CAPTURE] = rate;
		changed = true;
	}

	return changed;
}

static const struct snd_kcontrol_new guacamole_bt_controls[] = {
	SOC_ENUM_EXT("BT SampleRate", guacamole_bt_rate,
		     guacamole_bt_rate_get, guacamole_bt_rate_put),
	SOC_ENUM_EXT("BT SampleRate RX", guacamole_bt_rate_rx,
		     guacamole_bt_rate_get, guacamole_bt_rate_put),
	SOC_ENUM_EXT("BT SampleRate TX", guacamole_bt_rate_tx,
		     guacamole_bt_rate_get, guacamole_bt_rate_put),
};

#define GUACAMOLE_FMT_S16_LE		0
#define GUACAMOLE_FMT_S24_LE		1
#define GUACAMOLE_SLIM2_FMT_UNPACKED	0
#define GUACAMOLE_SLIM2_FMT_PACKED_16B	1
#define GUACAMOLE_SLIM_RATE_44P1K	3
#define GUACAMOLE_SLIM_RATE_48K		4
#define GUACAMOLE_MI2S_RATE_48K		6

static const char * const guacamole_be_rx_ch_names[] = {
	"One", "Two",
};

static const char * const guacamole_be_tx_ch_names[] = {
	"One", "Two", "Three", "Four",
};

static const char * const guacamole_mi2s_ch_names[] = {
	"One", "Two", "Three", "Four", "Five", "Six", "Seven", "Eight",
};

static const char * const guacamole_be_format_names[] = {
	"S16_LE", "S24_LE", "S24_3LE", "S32_LE",
};

static const char * const guacamole_slim2_format_names[] = {
	"UNPACKED", "PACKED_16B", "DSD_DOP",
};

static const char * const guacamole_qos_vote_names[] = {
	"Disable", "Enable",
};

static const snd_pcm_format_t guacamole_be_formats[] = {
	SNDRV_PCM_FORMAT_S16_LE,
	SNDRV_PCM_FORMAT_S24_LE,
	SNDRV_PCM_FORMAT_S24_3LE,
	SNDRV_PCM_FORMAT_S32_LE,
};

static_assert(ARRAY_SIZE(guacamole_be_format_names) == ARRAY_SIZE(guacamole_be_formats));

static const char * const guacamole_slim_rate_names[] = {
	"KHZ_8", "KHZ_16", "KHZ_32", "KHZ_44P1", "KHZ_48",
	"KHZ_88P2", "KHZ_96", "KHZ_176P4", "KHZ_192", "KHZ_352P8", "KHZ_384",
};

static const unsigned int guacamole_slim_rates[] = {
	8000, 16000, 32000, 44100, 48000,
	88200, 96000, 176400, 192000, 352800, 384000,
};

static_assert(ARRAY_SIZE(guacamole_slim_rate_names) == ARRAY_SIZE(guacamole_slim_rates));

static const char * const guacamole_mi2s_rate_names[] = {
	"KHZ_8", "KHZ_11P025", "KHZ_16", "KHZ_22P05", "KHZ_32",
	"KHZ_44P1", "KHZ_48", "KHZ_96", "KHZ_192",
};

static const unsigned int guacamole_mi2s_rates[] = {
	8000, 11025, 16000, 22050, 32000, 44100, 48000, 96000, 192000,
};

static_assert(ARRAY_SIZE(guacamole_mi2s_rate_names) == ARRAY_SIZE(guacamole_mi2s_rates));

static SOC_ENUM_SINGLE_DECL(guacamole_slim0_rx_chs, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM0_RX, guacamole_be_rx_ch_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim0_rx_fmt, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM0_RX, guacamole_be_format_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim0_rx_rate, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM0_RX, guacamole_slim_rate_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim6_rx_chs, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM6_RX, guacamole_be_rx_ch_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim6_rx_fmt, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM6_RX, guacamole_be_format_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim6_rx_rate, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM6_RX, guacamole_slim_rate_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim0_tx_chs, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM0_TX, guacamole_be_tx_ch_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim0_tx_fmt, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM0_TX, guacamole_be_format_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim0_tx_rate, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM0_TX, guacamole_slim_rate_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim1_tx_chs, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM1_TX, guacamole_be_tx_ch_names);
static SOC_ENUM_SINGLE_DECL(guacamole_quat_tx_chs, SND_SOC_NOPM,
			    GUACAMOLE_BE_QUAT_MI2S_TX, guacamole_be_tx_ch_names);
static SOC_ENUM_SINGLE_DECL(guacamole_quat_tx_fmt, SND_SOC_NOPM,
			    GUACAMOLE_BE_QUAT_MI2S_TX, guacamole_be_format_names);
static SOC_ENUM_SINGLE_DECL(guacamole_quat_tx_rate, SND_SOC_NOPM,
			    GUACAMOLE_BE_QUAT_MI2S_TX, guacamole_mi2s_rate_names);
static SOC_ENUM_SINGLE_DECL(guacamole_afe_lb_tx_chs, SND_SOC_NOPM,
			    GUACAMOLE_BE_AFE_LOOPBACK_TX, guacamole_be_rx_ch_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim1_rx_chs, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM1_RX, guacamole_be_rx_ch_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim1_rx_fmt, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM1_RX, guacamole_be_format_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim1_rx_rate, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM1_RX, guacamole_slim_rate_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim2_rx_chs, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM2_RX, guacamole_be_rx_ch_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim2_rx_fmt, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM2_RX, guacamole_slim2_format_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim2_rx_rate, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM2_RX, guacamole_slim_rate_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim5_rx_chs, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM5_RX, guacamole_be_rx_ch_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim5_rx_fmt, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM5_RX, guacamole_be_format_names);
static SOC_ENUM_SINGLE_DECL(guacamole_slim5_rx_rate, SND_SOC_NOPM,
			    GUACAMOLE_BE_SLIM5_RX, guacamole_slim_rate_names);
static SOC_ENUM_SINGLE_DECL(guacamole_quat_rx_chs, SND_SOC_NOPM,
			    GUACAMOLE_BE_QUAT_MI2S_RX, guacamole_mi2s_ch_names);
static SOC_ENUM_SINGLE_DECL(guacamole_quat_rx_fmt, SND_SOC_NOPM,
			    GUACAMOLE_BE_QUAT_MI2S_RX, guacamole_be_format_names);
static SOC_ENUM_SINGLE_DECL(guacamole_vi_feed_tx_chs, SND_SOC_NOPM,
			    GUACAMOLE_BE_VI_FEED_TX, guacamole_be_rx_ch_names);
static SOC_ENUM_SINGLE_EXT_DECL(guacamole_ll_qos_enum, guacamole_qos_vote_names);

static snd_pcm_format_t guacamole_slim_format(snd_pcm_format_t format)
{
	return format == SNDRV_PCM_FORMAT_S24_3LE ? SNDRV_PCM_FORMAT_S24_LE : format;
}

static int guacamole_be_ch_get(struct snd_kcontrol *control,
			       struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(control);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int idx = e->shift_l;

	if (idx >= ARRAY_SIZE(data->be_cfg))
		return -EINVAL;

	guard(mutex)(&data->be_cfg_lock);
	value->value.enumerated.item[0] = data->be_cfg[idx].channels - 1;
	return 0;
}

static int guacamole_be_ch_put(struct snd_kcontrol *control,
			       struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(control);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int idx = e->shift_l;
	unsigned int item = value->value.enumerated.item[0];

	if (idx >= ARRAY_SIZE(data->be_cfg) || item >= e->items)
		return -EINVAL;

	guard(mutex)(&data->be_cfg_lock);
	if (data->be_cfg[idx].channels == item + 1)
		return 0;

	data->be_cfg[idx].channels = item + 1;
	return 1;
}

static int guacamole_be_fmt_get(struct snd_kcontrol *control,
				struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(control);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int idx = e->shift_l;

	if (idx >= ARRAY_SIZE(data->be_cfg))
		return -EINVAL;

	guard(mutex)(&data->be_cfg_lock);
	value->value.enumerated.item[0] = data->be_cfg[idx].format;
	return 0;
}

static int guacamole_be_fmt_put(struct snd_kcontrol *control,
				struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(control);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int idx = e->shift_l;
	unsigned int item = value->value.enumerated.item[0];

	if (idx >= ARRAY_SIZE(data->be_cfg) || item >= e->items)
		return -EINVAL;

	guard(mutex)(&data->be_cfg_lock);
	if (data->be_cfg[idx].format == item)
		return 0;

	data->be_cfg[idx].format = item;
	return 1;
}

static int guacamole_be_rate_get(struct snd_kcontrol *control,
				 struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(control);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int idx = e->shift_l;

	if (idx >= ARRAY_SIZE(data->be_cfg))
		return -EINVAL;

	guard(mutex)(&data->be_cfg_lock);
	value->value.enumerated.item[0] = data->be_cfg[idx].rate;
	return 0;
}

static int guacamole_be_rate_put(struct snd_kcontrol *control,
				 struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(control);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	const struct soc_enum *e = (const struct soc_enum *)control->private_value;
	unsigned int idx = e->shift_l;
	unsigned int item = value->value.enumerated.item[0];

	if (idx >= ARRAY_SIZE(data->be_cfg) || item >= e->items)
		return -EINVAL;

	guard(mutex)(&data->be_cfg_lock);
	if (data->be_cfg[idx].rate == item)
		return 0;

	data->be_cfg[idx].rate = item;
	return 1;
}

static void guacamole_ll_qos_cleanup(void *priv)
{
	struct sdm845_snd_data *data = priv;

	guard(mutex)(&data->ll_qos_lock);
	if (data->ll_qos_active) {
		cpu_latency_qos_remove_request(&data->ll_qos_req);
		data->ll_qos_active = false;
	}
}

static int guacamole_ll_qos_get(struct snd_kcontrol *control,
				struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(control);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);

	guard(mutex)(&data->ll_qos_lock);
	value->value.enumerated.item[0] = data->ll_qos_active;
	return 0;
}

static int guacamole_ll_qos_put(struct snd_kcontrol *control,
				struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(control);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	unsigned int item = value->value.enumerated.item[0];
	bool enable;

	if (item > 1)
		return -EINVAL;

	enable = item != 0;
	guard(mutex)(&data->ll_qos_lock);
	if (data->ll_qos_active == enable)
		return 0;

	if (enable)
		cpu_latency_qos_add_request(&data->ll_qos_req, GUACAMOLE_LL_QOS_US);
	else
		cpu_latency_qos_remove_request(&data->ll_qos_req);
	data->ll_qos_active = enable;
	return 1;
}

static const struct snd_kcontrol_new guacamole_be_controls[] = {
	SOC_ENUM_EXT("SLIM_0_RX Channels", guacamole_slim0_rx_chs,
		     guacamole_be_ch_get, guacamole_be_ch_put),
	SOC_ENUM_EXT("SLIM_0_RX Format", guacamole_slim0_rx_fmt,
		     guacamole_be_fmt_get, guacamole_be_fmt_put),
	SOC_ENUM_EXT("SLIM_0_RX SampleRate", guacamole_slim0_rx_rate,
		     guacamole_be_rate_get, guacamole_be_rate_put),
	SOC_ENUM_EXT("SLIM_6_RX Channels", guacamole_slim6_rx_chs,
		     guacamole_be_ch_get, guacamole_be_ch_put),
	SOC_ENUM_EXT("SLIM_6_RX Format", guacamole_slim6_rx_fmt,
		     guacamole_be_fmt_get, guacamole_be_fmt_put),
	SOC_ENUM_EXT("SLIM_6_RX SampleRate", guacamole_slim6_rx_rate,
		     guacamole_be_rate_get, guacamole_be_rate_put),
	SOC_ENUM_EXT("SLIM_0_TX Channels", guacamole_slim0_tx_chs,
		     guacamole_be_ch_get, guacamole_be_ch_put),
	SOC_ENUM_EXT("SLIM_0_TX Format", guacamole_slim0_tx_fmt,
		     guacamole_be_fmt_get, guacamole_be_fmt_put),
	SOC_ENUM_EXT("SLIM_0_TX SampleRate", guacamole_slim0_tx_rate,
		     guacamole_be_rate_get, guacamole_be_rate_put),
	SOC_ENUM_EXT("SLIM_1_TX Channels", guacamole_slim1_tx_chs,
		     guacamole_be_ch_get, guacamole_be_ch_put),
	SOC_ENUM_EXT("QUAT_MI2S_TX Channels", guacamole_quat_tx_chs,
		     guacamole_be_ch_get, guacamole_be_ch_put),
	SOC_ENUM_EXT("QUAT_MI2S_TX Format", guacamole_quat_tx_fmt,
		     guacamole_be_fmt_get, guacamole_be_fmt_put),
	SOC_ENUM_EXT("QUAT_MI2S_TX SampleRate", guacamole_quat_tx_rate,
		     guacamole_be_rate_get, guacamole_be_rate_put),
	SOC_ENUM_EXT("AFE_LOOPBACK_TX Channels", guacamole_afe_lb_tx_chs,
		     guacamole_be_ch_get, guacamole_be_ch_put),
	SOC_ENUM_EXT("SLIM_1_RX Channels", guacamole_slim1_rx_chs,
		     guacamole_be_ch_get, guacamole_be_ch_put),
	SOC_ENUM_EXT("SLIM_1_RX Format", guacamole_slim1_rx_fmt,
		     guacamole_be_fmt_get, guacamole_be_fmt_put),
	SOC_ENUM_EXT("SLIM_1_RX SampleRate", guacamole_slim1_rx_rate,
		     guacamole_be_rate_get, guacamole_be_rate_put),
	SOC_ENUM_EXT("SLIM_2_RX Channels", guacamole_slim2_rx_chs,
		     guacamole_be_ch_get, guacamole_be_ch_put),
	SOC_ENUM_EXT("SLIM_2_RX Format", guacamole_slim2_rx_fmt,
		     guacamole_be_fmt_get, guacamole_be_fmt_put),
	SOC_ENUM_EXT("SLIM_2_RX SampleRate", guacamole_slim2_rx_rate,
		     guacamole_be_rate_get, guacamole_be_rate_put),
	SOC_ENUM_EXT("SLIM_5_RX Channels", guacamole_slim5_rx_chs,
		     guacamole_be_ch_get, guacamole_be_ch_put),
	SOC_ENUM_EXT("SLIM_5_RX Format", guacamole_slim5_rx_fmt,
		     guacamole_be_fmt_get, guacamole_be_fmt_put),
	SOC_ENUM_EXT("SLIM_5_RX SampleRate", guacamole_slim5_rx_rate,
		     guacamole_be_rate_get, guacamole_be_rate_put),
	SOC_ENUM_EXT("QUAT_MI2S_RX Channels", guacamole_quat_rx_chs,
		     guacamole_be_ch_get, guacamole_be_ch_put),
	SOC_ENUM_EXT("QUAT_MI2S_RX Format", guacamole_quat_rx_fmt,
		     guacamole_be_fmt_get, guacamole_be_fmt_put),
	SOC_ENUM_EXT("VI_FEED_TX Channels", guacamole_vi_feed_tx_chs,
		     guacamole_be_ch_get, guacamole_be_ch_put),
	SOC_ENUM_EXT("MultiMedia5_RX QOS Vote", guacamole_ll_qos_enum,
		     guacamole_ll_qos_get, guacamole_ll_qos_put),
};

static int guacamole_receiver_power_off(struct guacamole_receiver_power *power)
{
	int ret;

	if (power->state == GUACAMOLE_RECEIVER_LDO_ON) {
		ret = regulator_disable(power->ldo);
		if (ret)
			return ret;
		power->state = GUACAMOLE_RECEIVER_LDO_VOLTAGE;
	}

	if (power->state == GUACAMOLE_RECEIVER_LDO_VOLTAGE) {
		ret = regulator_set_voltage(power->ldo, 0, GUACAMOLE_RECEIVER_LDO_UV);
		if (ret)
			return ret;
		power->state = GUACAMOLE_RECEIVER_BOB_ON;
	}

	if (power->state == GUACAMOLE_RECEIVER_BOB_ON) {
		/* Keep the enable reference if dropping the load fails. */
		ret = regulator_set_load(power->bob, 0);
		if (ret)
			return ret;
		ret = regulator_disable(power->bob);
		if (ret)
			return ret;
		power->state = GUACAMOLE_RECEIVER_OFF;
	}

	return 0;
}

static int guacamole_receiver_power_on(struct guacamole_receiver_power *power)
{
	int ret;

	ret = regulator_set_load(power->bob, GUACAMOLE_RECEIVER_BOB_UA);
	if (ret)
		return ret;
	if (power->state == GUACAMOLE_RECEIVER_OFF) {
		ret = regulator_enable(power->bob);
		if (ret) {
			regulator_set_load(power->bob, 0);
			return ret;
		}
		power->state = GUACAMOLE_RECEIVER_BOB_ON;
	}

	if (regulator_get_mode(power->bob) != REGULATOR_MODE_FAST)
		return -EOPNOTSUPP;

	if (power->state == GUACAMOLE_RECEIVER_BOB_ON) {
		ret = regulator_set_voltage(power->ldo, GUACAMOLE_RECEIVER_LDO_UV,
					    GUACAMOLE_RECEIVER_LDO_UV);
		if (ret)
			return ret;
		power->state = GUACAMOLE_RECEIVER_LDO_VOLTAGE;
	}

	ret = regulator_enable(power->ldo);
	if (ret)
		return ret;
	power->state = GUACAMOLE_RECEIVER_LDO_ON;

	return 0;
}

static int guacamole_receiver_power_get(struct snd_kcontrol *control,
					struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(control);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	struct guacamole_receiver_power *power = &data->receiver_power;

	guard(mutex)(&power->lock);
	value->value.enumerated.item[0] = power->manual;
	return 0;
}

static int guacamole_mute_receiver(struct snd_soc_card *card)
{
	struct snd_soc_pcm_runtime *rtd;

	for_each_card_rtds(card, rtd) {
		struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);

		if (!rtd->dai_link->no_pcm || cpu->id != QUATERNARY_MI2S_RX)
			continue;
		if (q6afe_check_quat_rx(cpu->dev->parent, true) == -ENODATA)
			break;
		return snd_soc_dai_digital_mute(snd_soc_rtd_to_codec(rtd, 0), 1,
						SNDRV_PCM_STREAM_PLAYBACK);
	}
	return 0;
}

static int guacamole_receiver_power_put(struct snd_kcontrol *control,
					struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(control);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	struct guacamole_receiver_power *power = &data->receiver_power;
	unsigned int enable = value->value.enumerated.item[0];
	bool was_enabled;
	int ret, rollback;

	if (enable > 1)
		return -EINVAL;

	guard(mutex)(&card->pcm_mutex);
	guard(mutex)(&power->lock);
	was_enabled = power->manual;
	if (power->ultrasound || (enable && power->state == GUACAMOLE_RECEIVER_LDO_ON)) {
		power->manual = enable;
		return was_enabled != enable;
	}

	if (!enable) {
		if (power->state == GUACAMOLE_RECEIVER_OFF)
			return 0;
		ret = guacamole_mute_receiver(card);
		if (ret)
			return ret;
		ret = guacamole_receiver_power_off(power);
		if (!ret)
			power->manual = false;
		return ret ?: was_enabled;
	}

	ret = guacamole_receiver_power_on(power);
	if (!ret) {
		power->manual = true;
		return 1;
	}

	rollback = guacamole_receiver_power_off(power);
	if (rollback)
		dev_err(card->dev, "Failed to roll back receiver power: %pe\n",
			ERR_PTR(rollback));
	return ret;
}

static const char * const guacamole_receiver_power_names[] = { "Disable", "Enable" };
static SOC_ENUM_SINGLE_DECL(guacamole_receiver_power_enum, SND_SOC_NOPM, 0,
			    guacamole_receiver_power_names);

static const struct snd_kcontrol_new guacamole_receiver_power_control =
	SOC_ENUM_EXT("Bob Regulator", guacamole_receiver_power_enum,
		     guacamole_receiver_power_get, guacamole_receiver_power_put);

static int guacamole_receiver_power_remove(struct snd_soc_card *card)
{
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	struct guacamole_receiver_power *power = &data->receiver_power;

	guard(mutex)(&power->lock);
	return guacamole_receiver_power_off(power);
}

static bool sdm845_is_guacamole_card(struct snd_soc_card *card)
{
	return of_device_is_compatible(card->dev->of_node, "oneplus,guacamole-sndcard");
}

bool sdm845_guacamole_receiver_powered(struct snd_soc_card *card)
{
	struct guacamole_receiver_power *power;
	struct sdm845_snd_data *data;

	snd_soc_dpcm_mutex_assert_held(card);
	if (!sdm845_is_guacamole_card(card))
		return false;
	data = snd_soc_card_get_drvdata(card);
	power = &data->receiver_power;
	if (!power->bob)
		return false;
	guard(mutex)(&power->lock);
	return power->state == GUACAMOLE_RECEIVER_LDO_ON;
}
EXPORT_SYMBOL_GPL(sdm845_guacamole_receiver_powered);

static bool guacamole_is_vi_pcm(struct snd_soc_card *card, struct snd_soc_dai_link *link)
{
	return sdm845_is_guacamole_card(card) && link->id == QUATERNARY_MI2S_TX &&
	       !link->dynamic && !link->no_pcm;
}

static bool guacamole_is_ultrasound_rx(struct snd_soc_card *card, struct snd_soc_dai_link *link)
{
	return IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC) && sdm845_is_guacamole_card(card) &&
	       link->dynamic && !strcmp(link->name, Q6ELLIPTIC_RX_LINK);
}

static bool guacamole_is_a2dp_abr(struct snd_soc_card *card, struct snd_soc_dai_link *link)
{
	return sdm845_is_guacamole_card(card) && link->dynamic &&
	       !strcmp(link->name, Q6ROUTING_BT_ABR_LINK);
}

static bool guacamole_is_slim0_hostless(struct snd_soc_card *card, struct snd_soc_dai_link *link)
{
	return sdm845_is_guacamole_card(card) && link->dynamic &&
	       !strcmp(link->name, Q6ROUTING_SLIM0_HL_LINK);
}

static bool guacamole_is_ultrasound_tx(struct snd_soc_card *card, struct snd_soc_dai_link *link)
{
	return IS_ENABLED(CONFIG_SND_SOC_QDSP6_ELLIPTIC) && sdm845_is_guacamole_card(card) &&
	       link->id == SLIMBUS_2_TX && !link->dynamic && !link->no_pcm;
}

static int guacamole_ultrasound_power(struct snd_soc_card *card, bool enable)
{
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	struct guacamole_receiver_power *power = &data->receiver_power;
	int ret;

	snd_soc_dpcm_mutex_assert_held(card);
	guard(mutex)(&power->lock);
	if (!power->bob || !power->ldo)
		return -ENODEV;
	if (power->manual || (enable && power->state == GUACAMOLE_RECEIVER_LDO_ON)) {
		power->ultrasound = enable;
		return 0;
	}
	if (enable) {
		ret = guacamole_receiver_power_on(power);
		if (ret) {
			int rollback = guacamole_receiver_power_off(power);

			if (rollback)
				dev_err(card->dev, "Failed to roll back ultrasound power: %d\n", rollback);
			return ret;
		}
		power->ultrasound = true;
		return 0;
	}
	power->ultrasound = false;
	ret = guacamole_mute_receiver(card);
	return ret ?: guacamole_receiver_power_off(power);
}

static bool sdm845_is_guacamole_bt_link(struct snd_soc_pcm_runtime *rtd)
{
	int id = snd_soc_rtd_to_cpu(rtd, 0)->id;

	return (id == SLIMBUS_7_RX || id == SLIMBUS_7_TX) &&
	       rtd->dai_link->no_pcm &&
	       sdm845_is_guacamole_card(rtd->card);
}

static int guacamole_bt_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec;
	unsigned int rx_channel = GUACAMOLE_BT_RX_CHANNEL;
	unsigned int tx_channel = GUACAMOLE_BT_TX_CHANNEL;
	bool playback = cpu->id == SLIMBUS_7_RX;
	int ret;

	if (rtd->dai_link->num_codecs != 1)
		return -EINVAL;

	codec = snd_soc_rtd_to_codec(rtd, 0);
	if (!of_device_is_compatible(codec->component->dev->of_node, "slim217,220"))
		return -EINVAL;

	ret = snd_soc_dai_set_channel_map(codec, !playback, playback ? NULL : &tx_channel,
					  playback, playback ? &rx_channel : NULL);
	if (ret)
		return ret;

	return snd_soc_dai_set_channel_map(cpu, !playback, playback ? NULL : &tx_channel,
					    playback, playback ? &rx_channel : NULL);
}

#define GUACAMOLE_SSR_ONLINE_TIMEOUT_MS	15000

static void guacamole_ssr_mark_offline(struct sdm845_snd_data *data)
{
	WRITE_ONCE(data->ssr_want_online, false);
	cancel_work_sync(&data->ssr_online_work);

	guard(mutex)(&data->ssr_lock);
	if (!data->card_offline) {
		data->card_offline = true;
		snd_soc_card_change_online_state(data->card, false);
		dev_info(data->card->dev, "Sound card marked offline for ADSP SSR\n");
	}
}

static void guacamole_ssr_schedule_online(struct sdm845_snd_data *data)
{
	scoped_guard(mutex, &data->ssr_lock) {
		if (!data->card_offline)
			return;
	}
	WRITE_ONCE(data->ssr_want_online, true);
	schedule_work(&data->ssr_online_work);
}

static bool guacamole_ssr_dependencies_ready(struct sdm845_snd_data *data)
{
	unsigned int i;

	if (data->wcd_ddata && !READ_ONCE(data->wcd_ddata->slim_up))
		return false;
	for (i = 0; i < data->num_ssr_apr_devs; i++) {
		if (!apr_device_is_online(data->ssr_apr_devs[i]))
			return false;
	}
	return q6core_is_adsp_ready();
}

static void guacamole_ssr_online_work(struct work_struct *work)
{
	struct sdm845_snd_data *data =
		container_of(work, struct sdm845_snd_data, ssr_online_work);
	unsigned long deadline = jiffies + msecs_to_jiffies(GUACAMOLE_SSR_ONLINE_TIMEOUT_MS);

	while (READ_ONCE(data->ssr_want_online)) {
		if (guacamole_ssr_dependencies_ready(data)) {
			guard(mutex)(&data->ssr_lock);
			if (data->card_offline && READ_ONCE(data->ssr_want_online)) {
				data->card_offline = false;
				snd_soc_card_change_online_state(data->card, true);
				dev_info(data->card->dev,
					 "Sound card online after ADSP SSR\n");
			}
			return;
		}
		if (time_after(jiffies, deadline)) {
			dev_err(data->card->dev,
				"Timed out waiting for ADSP audio recovery\n");
			return;
		}
		msleep(50);
	}
}

static int guacamole_lpass_ssr_notify(struct notifier_block *nb,
				      unsigned long action, void *arg)
{
	struct sdm845_snd_data *data =
		container_of(nb, struct sdm845_snd_data, lpass_ssr_nb);

	switch (action) {
	case QCOM_SSR_BEFORE_SHUTDOWN:
		guacamole_ssr_mark_offline(data);
		break;
	case QCOM_SSR_AFTER_POWERUP:
		guacamole_ssr_schedule_online(data);
		break;
	default:
		break;
	}

	return NOTIFY_OK;
}

static int guacamole_wcd_ssr_notify(struct notifier_block *nb,
				    unsigned long action, void *arg)
{
	struct sdm845_snd_data *data =
		container_of(nb, struct sdm845_snd_data, wcd_ssr_nb);

	switch (action) {
	case WCD934X_SSR_DOWN:
		guacamole_ssr_mark_offline(data);
		break;
	case WCD934X_SSR_UP:
		guacamole_ssr_schedule_online(data);
		break;
	default:
		break;
	}

	return NOTIFY_OK;
}

static void guacamole_ssr_track_apr(struct sdm845_snd_data *data,
				    struct device *dev)
{
	struct apr_device *adev;
	unsigned int i;

	if (!dev || dev->bus != &aprbus)
		return;
	adev = to_apr_device(dev);
	for (i = 0; i < data->num_ssr_apr_devs; i++) {
		if (data->ssr_apr_devs[i] == adev)
			return;
	}
	if (data->num_ssr_apr_devs < ARRAY_SIZE(data->ssr_apr_devs)) {
		get_device(&adev->dev);
		data->ssr_apr_devs[data->num_ssr_apr_devs++] = adev;
	}
}

static void guacamole_ssr_cleanup(struct sdm845_snd_data *data)
{
	unsigned int i;

	if (IS_REACHABLE(CONFIG_QCOM_RPROC_COMMON) && data->lpass_ssr_handle) {
		qcom_unregister_ssr_notifier(data->lpass_ssr_handle,
					     &data->lpass_ssr_nb);
		data->lpass_ssr_handle = NULL;
	}
	if (data->wcd_ssr_registered && data->wcd_ddata) {
		blocking_notifier_chain_unregister(&data->wcd_ddata->ssr_notifier,
						   &data->wcd_ssr_nb);
		data->wcd_ssr_registered = false;
	}
	WRITE_ONCE(data->ssr_want_online, false);
	cancel_work_sync(&data->ssr_online_work);
	for (i = 0; i < data->num_ssr_apr_devs; i++) {
		put_device(&data->ssr_apr_devs[i]->dev);
		data->ssr_apr_devs[i] = NULL;
	}
	data->num_ssr_apr_devs = 0;
	put_device(data->wcd_dev);
	data->wcd_dev = NULL;
	data->wcd_ddata = NULL;
}

static int guacamole_ssr_init(struct snd_soc_card *card)
{
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	struct snd_soc_component *comp;
	int ret;

	data->card = card;
	INIT_WORK(&data->ssr_online_work, guacamole_ssr_online_work);
	for_each_card_components(card, comp) {
		if (!comp->dev)
			continue;
		guacamole_ssr_track_apr(data, comp->dev);
		guacamole_ssr_track_apr(data, comp->dev->parent);
		if (!data->wcd_ddata && comp->dev->parent &&
		    of_device_is_compatible(comp->dev->parent->of_node, "slim217,250")) {
			data->wcd_dev = get_device(comp->dev->parent);
			data->wcd_ddata = dev_get_drvdata(data->wcd_dev);
		}
	}

	if (data->wcd_ddata) {
		data->wcd_ssr_nb.notifier_call = guacamole_wcd_ssr_notify;
		ret = blocking_notifier_chain_register(&data->wcd_ddata->ssr_notifier,
						       &data->wcd_ssr_nb);
		if (ret) {
			guacamole_ssr_cleanup(data);
			return ret;
		}
		data->wcd_ssr_registered = true;
	}

	if (IS_REACHABLE(CONFIG_QCOM_RPROC_COMMON)) {
		data->lpass_ssr_nb.notifier_call = guacamole_lpass_ssr_notify;
		data->lpass_ssr_handle = qcom_register_ssr_notifier("lpass",
								    &data->lpass_ssr_nb);
		if (IS_ERR(data->lpass_ssr_handle)) {
			ret = PTR_ERR(data->lpass_ssr_handle);
			data->lpass_ssr_handle = NULL;
			guacamole_ssr_cleanup(data);
			return ret;
		}
	}

	return 0;
}

static int guacamole_snd_card_remove(struct snd_soc_card *card)
{
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);

	guacamole_ssr_cleanup(data);
	if (data->receiver_power.bob)
		return guacamole_receiver_power_remove(card);
	return 0;
}

static int guacamole_snd_late_probe(struct snd_soc_card *card)
{
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	struct snd_soc_pcm_runtime *rtd;
	bool has_bt = false;
	int ret;

	if (data->receiver_power.bob) {
		ret = snd_soc_add_card_controls(card, &guacamole_receiver_power_control, 1);
		if (ret)
			return ret;
	}

	ret = snd_soc_add_card_controls(card, guacamole_be_controls,
					ARRAY_SIZE(guacamole_be_controls));
	if (ret)
		return ret;

	for_each_card_rtds(card, rtd) {
		if (sdm845_is_guacamole_bt_link(rtd)) {
			has_bt = true;
			break;
		}
	}

	if (has_bt) {
		ret = snd_soc_add_card_controls(card, guacamole_bt_controls,
						ARRAY_SIZE(guacamole_bt_controls));
		if (ret)
			return ret;
	}

	return guacamole_ssr_init(card);
}

static int sdm845_slim_snd_hw_params(struct snd_pcm_substream *substream,
				     struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai;
	u32 rx_ch[SLIM_MAX_RX_PORTS], tx_ch[SLIM_MAX_TX_PORTS];
	u32 rx_ch_cnt = 0, tx_ch_cnt = 0;
	bool playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
	int ret = 0, i;

	for_each_rtd_codec_dais(rtd, i, codec_dai) {
		ret = snd_soc_dai_get_channel_map(codec_dai,
				&tx_ch_cnt, tx_ch, &rx_ch_cnt, rx_ch);

		if (ret != 0 && ret != -ENOTSUPP) {
			pr_err("failed to get codec chan map, err:%d\n", ret);
			return ret;
		} else if (ret == -ENOTSUPP) {
			/* Ignore unsupported */
			continue;
		}

		if (sdm845_is_guacamole_card(rtd->card) &&
		    (cpu_dai->id == SLIMBUS_6_RX || cpu_dai->id == SLIMBUS_0_TX ||
		     cpu_dai->id == SLIMBUS_1_TX || cpu_dai->id == SLIMBUS_5_TX ||
		     guacamole_is_ultrasound_tx(rtd->card, rtd->dai_link)) &&
		    (playback ? rx_ch_cnt : tx_ch_cnt) != params_channels(params))
			return -EINVAL;

		if (playback)
			ret = snd_soc_dai_set_channel_map(cpu_dai, 0, NULL,
							  rx_ch_cnt, rx_ch);
		else
			ret = snd_soc_dai_set_channel_map(cpu_dai, tx_ch_cnt,
							  tx_ch, 0, NULL);
		if (ret != 0 && ret != -ENOTSUPP) {
			dev_err(rtd->dev, "failed to set cpu chan map, err:%d\n", ret);
			return ret;
		}
	}

	return 0;
}

static int sdm845_tdm_snd_hw_params(struct snd_pcm_substream *substream,
					struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai;
	int ret = 0, j;
	int channels, slot_width;

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S16_LE:
		slot_width = 16;
		break;
	default:
		dev_err(rtd->dev, "%s: invalid param format 0x%x\n",
				__func__, params_format(params));
		return -EINVAL;
	}

	channels = params_channels(params);
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = snd_soc_dai_set_tdm_slot(cpu_dai, 0, 0x3,
				8, slot_width);
		if (ret < 0) {
			dev_err(rtd->dev, "%s: failed to set tdm slot, err:%d\n",
					__func__, ret);
			goto end;
		}

		ret = snd_soc_dai_set_channel_map(cpu_dai, 0, NULL,
				channels, tdm_slot_offset);
		if (ret < 0) {
			dev_err(rtd->dev, "%s: failed to set channel map, err:%d\n",
					__func__, ret);
			goto end;
		}
	} else {
		ret = snd_soc_dai_set_tdm_slot(cpu_dai, 0xf, 0,
				8, slot_width);
		if (ret < 0) {
			dev_err(rtd->dev, "%s: failed to set tdm slot, err:%d\n",
					__func__, ret);
			goto end;
		}

		ret = snd_soc_dai_set_channel_map(cpu_dai, channels,
				tdm_slot_offset, 0, NULL);
		if (ret < 0) {
			dev_err(rtd->dev, "%s: failed to set channel map, err:%d\n",
					__func__, ret);
			goto end;
		}
	}

	for_each_rtd_codec_dais(rtd, j, codec_dai) {

		if (!strcmp(codec_dai->component->name_prefix, "Left")) {
			ret = snd_soc_dai_set_tdm_slot(
					codec_dai, LEFT_SPK_TDM_TX_MASK,
					SPK_TDM_RX_MASK, NUM_TDM_SLOTS,
					slot_width);
			if (ret < 0) {
				dev_err(rtd->dev,
					"DEV0 TDM slot err:%d\n", ret);
				return ret;
			}
		}

		if (!strcmp(codec_dai->component->name_prefix, "Right")) {
			ret = snd_soc_dai_set_tdm_slot(
					codec_dai, RIGHT_SPK_TDM_TX_MASK,
					SPK_TDM_RX_MASK, NUM_TDM_SLOTS,
					slot_width);
			if (ret < 0) {
				dev_err(rtd->dev,
					"DEV1 TDM slot err:%d\n", ret);
				return ret;
			}
		}
	}

end:
	return ret;
}

static int sdm845_snd_hw_params(struct snd_pcm_substream *substream,
					struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	int ret = 0;

	switch (cpu_dai->id) {
	case PRIMARY_MI2S_RX:
	case PRIMARY_MI2S_TX:
		/*
		 * Use ASRC for internal clocks, as PLL rate isn't multiple
		 * of BCLK.
		 */
		rt5663_sel_asrc_clk_src(
			codec_dai->component,
			RT5663_DA_STEREO_FILTER | RT5663_AD_STEREO_FILTER,
			RT5663_CLK_SEL_I2S1_ASRC);
		ret = snd_soc_dai_set_sysclk(
			codec_dai, RT5663_SCLK_S_MCLK, DEFAULT_MCLK_RATE,
			SND_SOC_CLOCK_IN);
		if (ret < 0)
			dev_err(rtd->dev,
				"snd_soc_dai_set_sysclk err = %d\n", ret);
		break;
	case QUATERNARY_TDM_RX_0:
	case QUATERNARY_TDM_TX_0:
		ret = sdm845_tdm_snd_hw_params(substream, params);
		break;
	case SLIMBUS_0_RX...SLIMBUS_6_TX:
		ret = sdm845_slim_snd_hw_params(substream, params);
		break;
	case QUATERNARY_MI2S_RX:
	case QUATERNARY_MI2S_TX:
	case SECONDARY_MI2S_RX:
	case SLIMBUS_7_RX:
	case SLIMBUS_7_TX:
		break;
	default:
		pr_err("%s: invalid dai id 0x%x\n", __func__, cpu_dai->id);
		break;
	}
	return ret;
}

#define GUACAMOLE_JACK_BUTTONS (SND_JACK_BTN_0 | SND_JACK_BTN_1 | SND_JACK_BTN_2 | \
				SND_JACK_BTN_3 | SND_JACK_BTN_4 | SND_JACK_BTN_5)

static int guacamole_report_buttons(struct notifier_block *nb, unsigned long status, void *data)
{
	struct sdm845_snd_data *pdata = container_of(nb, struct sdm845_snd_data, button_nb);

	snd_jack_report(pdata->buttons.jack, status & GUACAMOLE_JACK_BUTTONS);
	return NOTIFY_OK;
}

static int guacamole_setup_jacks(struct snd_soc_card *card, struct sdm845_snd_data *pdata)
{
	struct snd_jack *buttons;
#ifdef CONFIG_SND_JACK_INPUT_DEV
	struct input_dev *input;
#endif
	int ret;

	ret = snd_soc_card_jack_new_pins(card, "Headset Jack",
					 SND_JACK_HEADSET | SND_JACK_LINEOUT | SND_JACK_MECHANICAL,
					 &pdata->jack, sdm845_jack_pins,
					 ARRAY_SIZE(sdm845_jack_pins));
	if (ret)
		return ret;

#ifdef CONFIG_SND_JACK_INPUT_DEV
	input = pdata->jack.jack->input_dev;

	input_set_capability(input, EV_SW, GUACAMOLE_SW_HPHL_OVERCURRENT);
	input_set_capability(input, EV_SW, GUACAMOLE_SW_HPHR_OVERCURRENT);
	input_set_capability(input, EV_SW, SW_MICROPHONE2_INSERT);
	input_set_capability(input, EV_SW, SW_UNSUPPORT_INSERT);
#endif

	ret = snd_soc_card_jack_new(card, "Button Jack", GUACAMOLE_JACK_BUTTONS, &pdata->buttons);
	if (ret)
		return ret;

	buttons = pdata->buttons.jack;
	ret = snd_jack_set_key(buttons, SND_JACK_BTN_0, KEY_MEDIA);
	if (ret)
		return ret;
	ret = snd_jack_set_key(buttons, SND_JACK_BTN_1, KEY_VOLUMEUP);
	if (ret)
		return ret;
	ret = snd_jack_set_key(buttons, SND_JACK_BTN_2, KEY_VOLUMEDOWN);
	if (ret)
		return ret;

	/* The codec delivers both insertion state and buttons on one jack. */
	pdata->button_nb.notifier_call = guacamole_report_buttons;
	snd_soc_jack_notifier_register(&pdata->jack, &pdata->button_nb);
	return 0;
}

static void sdm845_jack_free(struct snd_jack *jack)
{
	struct snd_soc_component *component = jack->private_data;

	snd_soc_component_set_jack(component, NULL, NULL);
}

static int sdm845_dai_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *component;
	struct snd_soc_card *card = rtd->card;
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sdm845_snd_data *pdata = snd_soc_card_get_drvdata(card);
	struct snd_soc_dai_link *link = rtd->dai_link;
	struct snd_jack *jack;
	/*
	 * Codec SLIMBUS configuration
	 * RX1, RX2, RX3, RX4, RX5, RX6, RX7, RX8, RX9, RX10, RX11, RX12, RX13
	 * TX1, TX2, TX3, TX4, TX5, TX6, TX7, TX8, TX9, TX10, TX11, TX12, TX13
	 * TX14, TX15, TX16
	 */
	unsigned int rx_ch[SLIM_MAX_RX_PORTS] = {144, 145, 146, 147, 148, 149,
					150, 151, 152, 153, 154, 155, 156};
	unsigned int tx_ch[SLIM_MAX_TX_PORTS] = {128, 129, 130, 131, 132, 133,
					    134, 135, 136, 137, 138, 139,
					    140, 141, 142, 143};
	int rval, i;

	if (sdm845_is_guacamole_bt_link(rtd))
		return guacamole_bt_init(rtd);

	if (sdm845_is_guacamole_card(card)) {
		switch (cpu_dai->id) {
		case AFE_PROXY_PLAYBACK:
			rtd->id = 6;
			return 0;
		case AFE_PROXY_CAPTURE:
			rtd->id = 7;
			return 0;
		case AFE_PCM_RX:
		case AFE_PCM_TX:
			return 0;
		}
	}

	if (guacamole_is_a2dp_abr(card, link)) {
		rtd->id = GUACAMOLE_A2DP_ABR_PCM;
		return 0;
	}

	if (guacamole_is_slim0_hostless(card, link)) {
		rtd->id = GUACAMOLE_SLIM0_HOSTLESS_PCM;
		return 0;
	}

	if (link->no_pcm && cpu_dai->id == DISPLAY_PORT_RX && sdm845_is_guacamole_card(card))
		return guacamole_dp_audio_init(rtd, &pdata->dp);

	if (guacamole_is_ultrasound_rx(card, link)) {
		rtd->id = GUACAMOLE_ULTRASOUND_RX_PCM;
		return 0;
	}
	if (guacamole_is_ultrasound_tx(card, link))
		rtd->id = GUACAMOLE_ULTRASOUND_TX_PCM;
	if (guacamole_is_vi_pcm(card, link))
		rtd->id = GUACAMOLE_VI_PCM_DEVICE;

	if (link->dynamic && sdm845_is_guacamole_card(card) &&
	    of_device_is_compatible(link->cpus[0].of_node, "qcom,q6asm-dais")) {
		switch (link->id) {
		case MSM_FRONTEND_DAI_MULTIMEDIA2:
			rtd->id = 1;
			break;
		case MSM_FRONTEND_DAI_MULTIMEDIA3:
			rtd->id = 4;
			break;
		case MSM_FRONTEND_DAI_MULTIMEDIA4:
			rtd->id = 8;
			break;
		case MSM_FRONTEND_DAI_MULTIMEDIA5:
			rtd->id = 13;
			break;
		case MSM_FRONTEND_DAI_MULTIMEDIA7:
			rtd->id = 15;
			break;
		case MSM_FRONTEND_DAI_MULTIMEDIA8:
			rtd->id = 17;
			break;
		case MSM_FRONTEND_DAI_MULTIMEDIA9:
			rtd->id = 27;
			break;
		case MSM_FRONTEND_DAI_MULTIMEDIA10:
			rtd->id = 16;
			break;
		case MSM_FRONTEND_DAI_MULTIMEDIA11 ... MSM_FRONTEND_DAI_MULTIMEDIA15:
			rtd->id = 28 + link->id - MSM_FRONTEND_DAI_MULTIMEDIA11;
			break;
		case MSM_FRONTEND_DAI_MULTIMEDIA16:
			rtd->id = 33;
			break;
		case MSM_FRONTEND_DAI_MULTIMEDIA17:
			rtd->id = 41;
			break;
		}
	}

	if (!pdata->jack_setup && of_machine_is_compatible("oneplus,guacamole")) {
		rval = guacamole_setup_jacks(card, pdata);
		if (rval)
			return rval;
		pdata->jack_setup = true;
	} else if (!pdata->jack_setup) {
		rval = snd_soc_card_jack_new_pins(card, "Headset Jack",
						  SND_JACK_HEADSET |
						  SND_JACK_HEADPHONE |
						  SND_JACK_BTN_0 | SND_JACK_BTN_1 |
						  SND_JACK_BTN_2 | SND_JACK_BTN_3,
						  &pdata->jack,
						  sdm845_jack_pins,
						  ARRAY_SIZE(sdm845_jack_pins));

		if (rval < 0) {
			dev_err(card->dev, "Unable to add Headphone Jack\n");
			return rval;
		}

		jack = pdata->jack.jack;

		snd_jack_set_key(jack, SND_JACK_BTN_0, KEY_PLAYPAUSE);
		snd_jack_set_key(jack, SND_JACK_BTN_1, KEY_VOICECOMMAND);
		snd_jack_set_key(jack, SND_JACK_BTN_2, KEY_VOLUMEUP);
		snd_jack_set_key(jack, SND_JACK_BTN_3, KEY_VOLUMEDOWN);
		pdata->jack_setup = true;
	}

	switch (cpu_dai->id) {
	case PRIMARY_MI2S_RX:
		jack  = pdata->jack.jack;
		component = codec_dai->component;

		jack->private_data = component;
		jack->private_free = sdm845_jack_free;
		rval = snd_soc_component_set_jack(component,
						  &pdata->jack, NULL);
		if (rval != 0 && rval != -ENOTSUPP) {
			dev_warn(card->dev, "Failed to set jack: %d\n", rval);
			return rval;
		}
		break;
	case SLIMBUS_0_RX...SLIMBUS_6_TX:
		/* setting up wcd multiple times for slim port is redundant */
		if (pdata->slim_port_setup || !link->no_pcm)
			return 0;

		for_each_rtd_codec_dais(rtd, i, codec_dai) {
			rval = snd_soc_dai_set_channel_map(codec_dai,
							  ARRAY_SIZE(tx_ch),
							  tx_ch,
							  ARRAY_SIZE(rx_ch),
							  rx_ch);
			if (rval != 0 && rval != -ENOTSUPP)
				return rval;

			snd_soc_dai_set_sysclk(codec_dai, 0,
					       WCD934X_DEFAULT_MCLK_RATE,
					       SNDRV_PCM_STREAM_PLAYBACK);

			rval = snd_soc_component_set_jack(codec_dai->component,
							  &pdata->jack, NULL);
			if (rval != 0 && rval != -ENOTSUPP) {
				dev_warn(card->dev, "Failed to set jack: %d\n", rval);
				return rval;
			}
		}

		pdata->slim_port_setup = true;

		break;
	default:
		break;
	}

	return 0;
}


static bool guacamole_is_quat_mi2s(struct snd_soc_card *card, int id)
{
	return sdm845_is_guacamole_card(card) &&
	       (id == QUATERNARY_MI2S_RX || id == QUATERNARY_MI2S_TX);
}

static void guacamole_quat_mi2s_stop(struct snd_soc_pcm_runtime *rtd)
{
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	int ret;

	ret = snd_soc_dai_set_sysclk(cpu, Q6AFE_LPASS_CLK_ID_QUAD_MI2S_IBIT,
				     0, SND_SOC_CLOCK_OUT);
	if (ret)
		dev_err(rtd->dev, "Failed to stop QUAT I2S bit clock: %d\n", ret);

	if (data->quat_mi2s_idle) {
		ret = pinctrl_select_state(data->quat_pinctrl, data->quat_mi2s_idle);
		if (ret)
			dev_err(rtd->dev, "Failed to idle QUAT I2S pins: %d\n", ret);
	}
}

static int guacamole_quat_mi2s_startup(struct snd_soc_pcm_runtime *rtd)
{
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	int ret;

	snd_soc_dpcm_mutex_assert_held(rtd);
	if (cpu->id == QUATERNARY_MI2S_TX && snd_soc_dai_stream_active(cpu, SNDRV_PCM_STREAM_CAPTURE))
		return -EBUSY;

	if (!data->quat_mi2s_clk_count) {
		ret = snd_soc_dai_set_sysclk(cpu, Q6AFE_LPASS_CLK_ID_QUAD_MI2S_IBIT,
					     GUACAMOLE_QUAT_MI2S_BCLK, SND_SOC_CLOCK_OUT);
		if (ret)
			return ret;

		if (data->quat_mi2s_active) {
			ret = pinctrl_select_state(data->quat_pinctrl, data->quat_mi2s_active);
			if (ret) {
				guacamole_quat_mi2s_stop(rtd);
				return ret;
			}
		}
	}

	data->quat_mi2s_clk_count++;
	return 0;
}

static const struct snd_pcm_hardware guacamole_vi_pcm_hardware = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.buffer_bytes_max = 4096,
	.period_bytes_min = 1024,
	.period_bytes_max = 1024,
	.periods_min = 4,
	.periods_max = 4,
};

static const struct snd_pcm_hardware guacamole_ultrasound_pcm_hardware = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = DEFAULT_SAMPLE_RATE_48K,
	.rate_max = DEFAULT_SAMPLE_RATE_48K,
	.channels_min = 1,
	.channels_max = 1,
	.buffer_bytes_max = 8192,
	.period_bytes_min = 2048,
	.period_bytes_max = 2048,
	.periods_min = 4,
	.periods_max = 4,
};

static int sdm845_snd_startup(struct snd_pcm_substream *substream)
{
	unsigned int fmt = SND_SOC_DAIFMT_BP_FP;
	unsigned int codec_dai_fmt = SND_SOC_DAIFMT_BC_FC;
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_card *card = rtd->card;
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	bool ultrasound_rx = guacamole_is_ultrasound_rx(card, rtd->dai_link);
	int j;
	int ret;

	if (ultrasound_rx || guacamole_is_ultrasound_tx(card, rtd->dai_link)) {
		/* The DSP owns the ultrasound samples in both directions. */
		substream->hw_no_buffer = 1;
		snd_soc_set_runtime_hwparams(substream, &guacamole_ultrasound_pcm_hardware);
		if (ultrasound_rx)
			return guacamole_ultrasound_power(card, true);
	}

	if (guacamole_is_quat_mi2s(card, cpu_dai->id)) {
		if (guacamole_is_vi_pcm(card, rtd->dai_link))
			snd_soc_set_runtime_hwparams(substream, &guacamole_vi_pcm_hardware);
		return guacamole_quat_mi2s_startup(rtd);
	}

	switch (cpu_dai->id) {
	case PRIMARY_MI2S_RX:
	case PRIMARY_MI2S_TX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF;
		if (++(data->pri_mi2s_clk_count) == 1) {
			snd_soc_dai_set_sysclk(cpu_dai,
				Q6AFE_LPASS_CLK_ID_MCLK_1,
				DEFAULT_MCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
			snd_soc_dai_set_sysclk(cpu_dai,
				Q6AFE_LPASS_CLK_ID_PRI_MI2S_IBIT,
				MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		}
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;

	case SECONDARY_MI2S_RX:
	case SECONDARY_MI2S_TX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		if (++(data->sec_mi2s_clk_count) == 1) {
			snd_soc_dai_set_sysclk(cpu_dai,
				Q6AFE_LPASS_CLK_ID_SEC_MI2S_IBIT,
				MI2S_BCLK_RATE,	SNDRV_PCM_STREAM_CAPTURE);
		}
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case QUATERNARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		if (++(data->quat_mi2s_clk_count) == 1) {
			snd_soc_dai_set_sysclk(cpu_dai,
				Q6AFE_LPASS_CLK_ID_QUAD_MI2S_IBIT,
				MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		}
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;

	case QUATERNARY_TDM_RX_0:
	case QUATERNARY_TDM_TX_0:
		if (++(data->quat_tdm_clk_count) == 1) {
			snd_soc_dai_set_sysclk(cpu_dai,
				Q6AFE_LPASS_CLK_ID_QUAD_TDM_IBIT,
				TDM_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		}

		codec_dai_fmt |= SND_SOC_DAIFMT_IB_NF | SND_SOC_DAIFMT_DSP_B;

		for_each_rtd_codec_dais(rtd, j, codec_dai) {

			if (!strcmp(codec_dai->component->name_prefix,
				    "Left")) {
				ret = snd_soc_dai_set_fmt(
						codec_dai, codec_dai_fmt);
				if (ret < 0) {
					dev_err(rtd->dev,
						"Left TDM fmt err:%d\n", ret);
					return ret;
				}
			}

			if (!strcmp(codec_dai->component->name_prefix,
				    "Right")) {
				ret = snd_soc_dai_set_fmt(
						codec_dai, codec_dai_fmt);
				if (ret < 0) {
					dev_err(rtd->dev,
						"Right TDM slot err:%d\n", ret);
					return ret;
				}
			}
		}
		break;
	case SLIMBUS_0_RX...SLIMBUS_6_TX:
	case SLIMBUS_7_RX:
	case SLIMBUS_7_TX:
		break;

	default:
		pr_err("%s: invalid dai id 0x%x\n", __func__, cpu_dai->id);
		break;
	}
	return qcom_snd_sdw_startup(substream);
}

static void  sdm845_snd_shutdown(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_card *card = rtd->card;
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	if (guacamole_is_ultrasound_rx(card, rtd->dai_link)) {
		int ret = guacamole_ultrasound_power(card, false);

		if (ret)
			dev_err(rtd->dev, "Failed to release ultrasound power: %d\n", ret);
		return;
	}

	if (guacamole_is_quat_mi2s(card, cpu_dai->id)) {
		snd_soc_dpcm_mutex_assert_held(rtd);
		if (--data->quat_mi2s_clk_count == 0)
			guacamole_quat_mi2s_stop(rtd);
		return;
	}

	switch (cpu_dai->id) {
	case PRIMARY_MI2S_RX:
	case PRIMARY_MI2S_TX:
		if (--(data->pri_mi2s_clk_count) == 0) {
			snd_soc_dai_set_sysclk(cpu_dai,
				Q6AFE_LPASS_CLK_ID_MCLK_1,
				0, SNDRV_PCM_STREAM_PLAYBACK);
			snd_soc_dai_set_sysclk(cpu_dai,
				Q6AFE_LPASS_CLK_ID_PRI_MI2S_IBIT,
				0, SNDRV_PCM_STREAM_PLAYBACK);
		}
		break;

	case SECONDARY_MI2S_RX:
	case SECONDARY_MI2S_TX:
		if (--(data->sec_mi2s_clk_count) == 0) {
			snd_soc_dai_set_sysclk(cpu_dai,
				Q6AFE_LPASS_CLK_ID_SEC_MI2S_IBIT,
				0, SNDRV_PCM_STREAM_CAPTURE);
		}
		break;

	case QUATERNARY_TDM_RX_0:
	case QUATERNARY_TDM_TX_0:
		if (--(data->quat_tdm_clk_count) == 0) {
			snd_soc_dai_set_sysclk(cpu_dai,
				Q6AFE_LPASS_CLK_ID_QUAD_TDM_IBIT,
				0, SNDRV_PCM_STREAM_PLAYBACK);
		}
		break;

	case QUATERNARY_MI2S_RX:
		if (--(data->quat_mi2s_clk_count) == 0) {
			snd_soc_dai_set_sysclk(cpu_dai,
				Q6AFE_LPASS_CLK_ID_QUAD_MI2S_IBIT,
				0, SNDRV_PCM_STREAM_PLAYBACK);
		}
		break;

	case SLIMBUS_0_RX...SLIMBUS_6_TX:
	case SLIMBUS_7_RX:
	case SLIMBUS_7_TX:
		break;

	default:
		pr_err("%s: invalid dai id 0x%x\n", __func__, cpu_dai->id);
		break;
	}

	qcom_snd_sdw_shutdown(substream);
}

static int sdm845_snd_prepare(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec;
	int i, ret;

	if (guacamole_is_quat_mi2s(rtd->card, cpu_dai->id)) {
		for_each_rtd_codec_dais(rtd, i, codec) {
			ret = snd_soc_dai_digital_mute(codec, 1, substream->stream);
			if (ret && ret != -ENOTSUPP)
				return ret;
		}
	}

	return qcom_snd_sdw_prepare(substream, &data->stream_prepared[cpu_dai->id]);
}

static int sdm845_snd_hw_free(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	return qcom_snd_sdw_hw_free(substream, &data->stream_prepared[cpu_dai->id]);
}

static const struct snd_soc_ops sdm845_be_ops = {
	.hw_params = sdm845_snd_hw_params,
	.hw_free = sdm845_snd_hw_free,
	.prepare = sdm845_snd_prepare,
	.startup = sdm845_snd_startup,
	.shutdown = sdm845_snd_shutdown,
};

static const struct snd_soc_ops sdm845_ultrasound_rx_ops = {
	.startup = sdm845_snd_startup,
	.shutdown = sdm845_snd_shutdown,
};

static int sdm845_dp_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct sdm845_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	guacamole_dp_audio_hw_params(&data->dp, snd_soc_rtd_to_cpu(rtd, 0));
	return 0;
}

static const struct snd_soc_ops sdm845_dp_ops = {
	.hw_params = sdm845_dp_hw_params,
};

static int sdm845_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);
	int port_id = snd_soc_rtd_to_cpu(rtd, 0)->id;
	snd_pcm_format_t format = SNDRV_PCM_FORMAT_S16_LE;

	if (port_id == DISPLAY_PORT_RX && sdm845_is_guacamole_card(rtd->card)) {
		struct sdm845_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

		return guacamole_dp_audio_fixup(&data->dp, params);
	}

	rate->min = rate->max = DEFAULT_SAMPLE_RATE_48K;
	channels->min = channels->max = 2;
	if (sdm845_is_guacamole_bt_link(rtd)) {
		struct sdm845_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
		int stream = port_id == SLIMBUS_7_RX ?
			     SNDRV_PCM_STREAM_PLAYBACK : SNDRV_PCM_STREAM_CAPTURE;

		guard(mutex)(&data->bt_rate_lock);
		rate->min = guacamole_bt_rates[data->bt_rate[stream]];
		rate->max = rate->min;
		channels->min = 1;
		channels->max = 1;
		snd_mask_none(fmt);
	} else if (sdm845_is_guacamole_card(rtd->card)) {
		struct sdm845_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

		switch (port_id) {
		case QUATERNARY_MI2S_RX: {
			struct guacamole_be_cfg cfg;

			/* Defaults to 2ch S24_LE for the shared 32-bit I2S slots. */
			scoped_guard(mutex, &data->be_cfg_lock)
				cfg = data->be_cfg[GUACAMOLE_BE_QUAT_MI2S_RX];
			channels->min = channels->max = cfg.channels;
			format = guacamole_be_formats[cfg.format];
			snd_mask_none(fmt);
			break;
		}
		case QUATERNARY_MI2S_TX: {
			struct guacamole_be_cfg cfg;

			scoped_guard(mutex, &data->be_cfg_lock)
				cfg = data->be_cfg[GUACAMOLE_BE_QUAT_MI2S_TX];
			rate->min = rate->max = guacamole_mi2s_rates[cfg.rate];
			channels->min = channels->max = cfg.channels;
			format = guacamole_be_formats[cfg.format];
			snd_mask_none(fmt);
			break;
		}
		case SLIMBUS_1_RX:
		case SLIMBUS_2_RX:
		case SLIMBUS_5_RX:
		case SLIMBUS_6_RX:
		case SLIMBUS_0_RX: {
			enum guacamole_be_id id;
			struct snd_soc_dai *codec = snd_soc_rtd_to_codec(rtd, 0);
			struct guacamole_be_cfg cfg;

			switch (port_id) {
			case SLIMBUS_1_RX:
				id = GUACAMOLE_BE_SLIM1_RX;
				break;
			case SLIMBUS_2_RX:
				id = GUACAMOLE_BE_SLIM2_RX;
				break;
			case SLIMBUS_5_RX:
				id = GUACAMOLE_BE_SLIM5_RX;
				break;
			case SLIMBUS_6_RX:
				id = GUACAMOLE_BE_SLIM6_RX;
				break;
			default:
				id = GUACAMOLE_BE_SLIM0_RX;
				break;
			}
			scoped_guard(mutex, &data->be_cfg_lock)
				cfg = data->be_cfg[id];
			if (cfg.channels > codec->driver->playback.channels_max)
				cfg.channels = codec->driver->playback.channels_max;
			rate->min = rate->max = guacamole_slim_rates[cfg.rate];
			channels->min = channels->max = cfg.channels;
			if (id == GUACAMOLE_BE_SLIM2_RX)
				format = cfg.format == GUACAMOLE_SLIM2_FMT_PACKED_16B ?
					 SNDRV_PCM_FORMAT_S16_LE : SNDRV_PCM_FORMAT_S24_LE;
			else
				format = guacamole_slim_format(guacamole_be_formats[cfg.format]);
			snd_mask_none(fmt);
			break;
		}
		case SLIMBUS_5_TX:
			channels->min = 1;
			channels->max = 1;
			snd_mask_none(fmt);
			break;
		case AFE_LOOPBACK_TX: {
			struct guacamole_be_cfg cfg;

			scoped_guard(mutex, &data->be_cfg_lock)
				cfg = data->be_cfg[GUACAMOLE_BE_AFE_LOOPBACK_TX];
			channels->min = channels->max = cfg.channels;
			snd_mask_none(fmt);
			break;
		}
		case SLIMBUS_0_TX:
		case SLIMBUS_1_TX: {
			enum guacamole_be_id id = port_id == SLIMBUS_1_TX ?
						  GUACAMOLE_BE_SLIM1_TX :
						  GUACAMOLE_BE_SLIM0_TX;
			struct snd_soc_dai *codec = snd_soc_rtd_to_codec(rtd, 0);
			struct guacamole_be_cfg cfg;
			unsigned int count;

			scoped_guard(mutex, &data->be_cfg_lock)
				cfg = data->be_cfg[id];
			count = cfg.channels;
			if (count > codec->driver->capture.channels_max)
				count = codec->driver->capture.channels_max;
			rate->min = rate->max = guacamole_slim_rates[cfg.rate];
			channels->min = count;
			channels->max = count;
			format = guacamole_slim_format(guacamole_be_formats[cfg.format]);
			snd_mask_none(fmt);
			if (q6voice_is_backend(rtd, SNDRV_PCM_STREAM_CAPTURE)) {
				unsigned int slots[SLIM_MAX_TX_PORTS];
				int ret;

				ret = snd_soc_dai_get_channel_map(codec, &count, slots, NULL, NULL);
				if (ret)
					return ret;
				if (!count || count > codec->driver->capture.channels_max)
					return -EINVAL;
				channels->min = count;
				channels->max = count;
			}
			break;
		}
		}
	}
	snd_mask_set_format(fmt, format);

	return q6lsm_be_params(rtd, params);
}

static const struct snd_soc_dapm_widget sdm845_snd_widgets[] = {
	SND_SOC_DAPM_HP("Headphone Jack", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
	SND_SOC_DAPM_SPK("Left Spk", NULL),
	SND_SOC_DAPM_SPK("Right Spk", NULL),
	SND_SOC_DAPM_MIC("Int Mic", NULL),
};

static const struct snd_kcontrol_new sdm845_snd_controls[] = {
	SOC_DAPM_PIN_SWITCH("Headphone Jack"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
};

static int guacamole_lsm_init(struct snd_soc_pcm_runtime *rtd)
{
	/* Map consecutive ADSP sessions to the Tavil card PCM numbers. */
	static const u8 devices[] = { 14, 20, 21, 22, 23, 24, 25, 26 };
	unsigned int slot = snd_soc_rtd_to_cpu(rtd, 0)->id - Q6LSM_PCM_FIRST;

	if (slot >= ARRAY_SIZE(devices))
		return -EINVAL;
	rtd->id = devices[slot];
	return 0;
}

static void sdm845_add_ops(struct snd_soc_card *card)
{
	struct snd_soc_dai_link *link;
	int i;

	for_each_card_prelinks(card, i, link) {
		bool vi_pcm = guacamole_is_vi_pcm(card, link);
		bool ultrasound_rx = guacamole_is_ultrasound_rx(card, link);
		bool ultrasound_tx = guacamole_is_ultrasound_tx(card, link);

		if (sdm845_is_guacamole_card(card)) {
			if (of_device_is_compatible(link->cpus[0].of_node, "qcom,q6lsm")) {
				link->init = guacamole_lsm_init;
				link->dpcm_late_be = 1;
				link->capture_only = 1;
				link->trigger[SNDRV_PCM_STREAM_CAPTURE] = SND_SOC_DPCM_TRIGGER_POST;
				continue;
			}
			switch (link->id) {
			case AFE_PROXY_PLAYBACK:
			case AFE_PROXY_CAPTURE:
				link->dynamic = 0;
				break;
			case VOICE_RECORD_RX:
			case VOICE_RECORD_TX:
				/* Preserve the frontend's PCM rate and channels. */
				link->dynamic = 0;
				link->no_pcm = 1;
				link->init = sdm845_dai_init;
				link->capture_only = 1;
				link->ignore_pmdown_time = 1;
				continue;
			case VOICE_PLAYBACK_TX:
			case VOICE2_PLAYBACK_TX:
				link->dynamic = 0;
				link->no_pcm = 1;
				link->init = sdm845_dai_init;
				link->playback_only = 1;
				link->ignore_pmdown_time = 1;
				continue;
			case AFE_LOOPBACK_TX:
				link->dynamic = 0;
				link->no_pcm = 1;
				link->init = sdm845_dai_init;
				link->capture_only = 1;
				link->ignore_pmdown_time = 1;
				link->be_hw_params_fixup = sdm845_be_hw_params_fixup;
				continue;
			case AFE_PCM_RX:
			case AFE_PCM_TX:
				link->dynamic = 0;
				link->no_pcm = 1;
				link->ignore_pmdown_time = 1;
				link->be_hw_params_fixup = q6afe_proxy_be_fixup;
				link->init = sdm845_dai_init;
				continue;
			}
		}

		if (link->no_pcm && sdm845_is_guacamole_card(card) &&
		    (link->id == USB_RX || link->id == USB_TX)) {
			link->be_hw_params_fixup = q6usb_be_hw_params_fixup;
		} else if (link->no_pcm && link->id == DISPLAY_PORT_RX &&
			   sdm845_is_guacamole_card(card)) {
			link->ops = &sdm845_dp_ops;
			link->be_hw_params_fixup = sdm845_be_hw_params_fixup;
		} else if (link->no_pcm) {
			link->ops = &sdm845_be_ops;
			link->be_hw_params_fixup = sdm845_be_hw_params_fixup;
		}
		if (vi_pcm || ultrasound_tx) {
			link->ops = &sdm845_be_ops;
			link->capture_only = 1;
			link->ignore_suspend = 1;
			link->nonatomic = 1;
		}
		if (ultrasound_rx) {
			link->ops = &sdm845_ultrasound_rx_ops;
			link->playback_only = 1;
		}
		if ((link->no_pcm || vi_pcm) && guacamole_is_quat_mi2s(card, link->id))
			link->dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
					SND_SOC_DAIFMT_BC_FC;
		link->init = sdm845_dai_init;
	}
}

static int guacamole_init_quat_pins(struct device *dev, struct sdm845_snd_data *data)
{
	if (of_property_match_string(dev->of_node, "pinctrl-names", "quat-mi2s") < 0)
		return 0;

	data->quat_pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(data->quat_pinctrl))
		return PTR_ERR(data->quat_pinctrl);

	data->quat_mi2s_active = pinctrl_lookup_state(data->quat_pinctrl, "quat-mi2s");
	if (IS_ERR(data->quat_mi2s_active))
		return PTR_ERR(data->quat_mi2s_active);

	data->quat_mi2s_idle = pinctrl_lookup_state(data->quat_pinctrl, PINCTRL_STATE_DEFAULT);
	return PTR_ERR_OR_ZERO(data->quat_mi2s_idle);
}

static int guacamole_init_receiver_power(struct snd_soc_card *card,
					 struct guacamole_receiver_power *power)
{
	struct device *dev = card->dev;
	int ret;

	if (!of_property_present(dev->of_node, "receiver-bob-supply") &&
	    !of_property_present(dev->of_node, "receiver-ldo-supply"))
		return 0;

	power->bob = devm_regulator_get_optional(dev, "receiver-bob");
	if (IS_ERR(power->bob))
		return dev_err_probe(dev, PTR_ERR(power->bob), "Failed to get receiver BOB\n");

	power->ldo = devm_regulator_get_optional(dev, "receiver-ldo");
	if (IS_ERR(power->ldo))
		return dev_err_probe(dev, PTR_ERR(power->ldo), "Failed to get receiver LDO\n");

	ret = devm_mutex_init(dev, &power->lock);
	if (ret)
		return ret;


	return 0;
}

static int sdm845_snd_platform_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card;
	struct sdm845_snd_data *data;
	struct device *dev = &pdev->dev;
	int ret;

	card = devm_kzalloc(dev, sizeof(*card), GFP_KERNEL);
	if (!card)
		return -ENOMEM;

	/* Allocate the private data */
	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &data->bt_rate_lock);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &data->be_cfg_lock);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &data->ll_qos_lock);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, guacamole_ll_qos_cleanup, data);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &data->ssr_lock);
	if (ret)
		return ret;
	data->be_cfg[GUACAMOLE_BE_SLIM0_RX] = (struct guacamole_be_cfg) {
		.channels = 1,
		.format = GUACAMOLE_FMT_S16_LE,
		.rate = GUACAMOLE_SLIM_RATE_48K,
	};
	data->be_cfg[GUACAMOLE_BE_SLIM6_RX] = (struct guacamole_be_cfg) {
		.channels = 2,
		.format = GUACAMOLE_FMT_S24_LE,
		.rate = GUACAMOLE_SLIM_RATE_48K,
	};
	data->be_cfg[GUACAMOLE_BE_SLIM0_TX] = (struct guacamole_be_cfg) {
		.channels = 1,
		.format = GUACAMOLE_FMT_S16_LE,
		.rate = GUACAMOLE_SLIM_RATE_48K,
	};
	data->be_cfg[GUACAMOLE_BE_SLIM1_TX] = (struct guacamole_be_cfg) {
		.channels = 1,
		.format = GUACAMOLE_FMT_S16_LE,
		.rate = GUACAMOLE_SLIM_RATE_48K,
	};
	data->be_cfg[GUACAMOLE_BE_QUAT_MI2S_TX] = (struct guacamole_be_cfg) {
		.channels = 2,
		.format = GUACAMOLE_FMT_S24_LE,
		.rate = GUACAMOLE_MI2S_RATE_48K,
	};
	data->be_cfg[GUACAMOLE_BE_AFE_LOOPBACK_TX] = (struct guacamole_be_cfg) {
		.channels = 1,
		.format = GUACAMOLE_FMT_S16_LE,
		.rate = GUACAMOLE_SLIM_RATE_48K,
	};
	data->be_cfg[GUACAMOLE_BE_SLIM1_RX] = (struct guacamole_be_cfg) {
		.channels = 1,
		.format = GUACAMOLE_FMT_S16_LE,
		.rate = GUACAMOLE_SLIM_RATE_48K,
	};
	data->be_cfg[GUACAMOLE_BE_SLIM2_RX] = (struct guacamole_be_cfg) {
		.channels = 1,
		.format = GUACAMOLE_SLIM2_FMT_UNPACKED,
		.rate = GUACAMOLE_SLIM_RATE_48K,
	};
	data->be_cfg[GUACAMOLE_BE_SLIM5_RX] = (struct guacamole_be_cfg) {
		.channels = 1,
		.format = GUACAMOLE_FMT_S16_LE,
		.rate = GUACAMOLE_SLIM_RATE_44P1K,
	};
	data->be_cfg[GUACAMOLE_BE_QUAT_MI2S_RX] = (struct guacamole_be_cfg) {
		.channels = 2,
		.format = GUACAMOLE_FMT_S24_LE,
		.rate = GUACAMOLE_MI2S_RATE_48K,
	};
	data->be_cfg[GUACAMOLE_BE_VI_FEED_TX] = (struct guacamole_be_cfg) {
		.channels = 2,
		.format = GUACAMOLE_FMT_S16_LE,
		.rate = GUACAMOLE_SLIM_RATE_48K,
	};

	card->driver_name = of_device_get_match_data(dev) ?: DRIVER_NAME;
	card->dapm_widgets = sdm845_snd_widgets;
	card->num_dapm_widgets = ARRAY_SIZE(sdm845_snd_widgets);
	card->controls = sdm845_snd_controls;
	card->num_controls = ARRAY_SIZE(sdm845_snd_controls);
	card->dev = dev;
	card->owner = THIS_MODULE;
	if (sdm845_is_guacamole_card(card)) {
		ret = guacamole_init_quat_pins(dev, data);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to get QUAT I2S pins\n");
		ret = guacamole_init_receiver_power(card, &data->receiver_power);
		if (ret)
			return ret;
		card->late_probe = guacamole_snd_late_probe;
		card->remove = guacamole_snd_card_remove;
	}
	dev_set_drvdata(dev, card);
	ret = qcom_snd_parse_of(card);
	if (ret)
		return ret;

	snd_soc_card_set_drvdata(card, data);

	sdm845_add_ops(card);
	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id sdm845_snd_device_id[5] = {
	{ .compatible = "qcom,sdm845-sndcard" },
	/* Do not grow the list for compatible devices */
	{ .compatible = "qcom,db845c-sndcard" },
	{ .compatible = "lenovo,yoga-c630-sndcard" },
	{ .compatible = "oneplus,guacamole-sndcard", .data = "sm8150-tavil-sn" },
};
MODULE_DEVICE_TABLE(of, sdm845_snd_device_id);

static struct platform_driver sdm845_snd_driver = {
	.probe = sdm845_snd_platform_probe,
	.driver = {
		.name = "msm-snd-sdm845",
		.of_match_table = sdm845_snd_device_id,
	},
};
module_platform_driver(sdm845_snd_driver);

MODULE_DESCRIPTION("sdm845 ASoC Machine Driver");
MODULE_LICENSE("GPL");
