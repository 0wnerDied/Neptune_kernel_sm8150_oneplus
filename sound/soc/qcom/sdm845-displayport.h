/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SDM845_DISPLAYPORT_H__
#define __SDM845_DISPLAYPORT_H__

#include <linux/mutex.h>
#include <sound/soc.h>

enum guacamole_dp_setting {
	GUAC_DP_CHANNELS,
	GUAC_DP_FORMAT,
	GUAC_DP_RATE,
	GUAC_DP_ENCODING,
	GUAC_DP_SETTINGS,
};

struct guacamole_dp_audio {
	struct snd_soc_component *codec;
	struct snd_soc_jack jack;
	struct mutex lock;
	u8 settings[GUAC_DP_SETTINGS];
	int allocation;
};

int guacamole_dp_audio_init(struct snd_soc_pcm_runtime *rtd,
			    struct guacamole_dp_audio *dp);
int guacamole_dp_audio_fixup(struct guacamole_dp_audio *dp,
			     struct snd_pcm_hw_params *params);
void guacamole_dp_audio_hw_params(struct guacamole_dp_audio *dp,
				  struct snd_soc_dai *dai);

#endif
