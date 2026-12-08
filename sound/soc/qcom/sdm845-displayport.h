/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SDM845_DISPLAYPORT_H__
#define __SDM845_DISPLAYPORT_H__

#include <linux/mutex.h>
#include <sound/soc.h>

enum oneplus_dp_setting {
	ONEPLUS_DP_CHANNELS,
	ONEPLUS_DP_FORMAT,
	ONEPLUS_DP_RATE,
	ONEPLUS_DP_ENCODING,
	ONEPLUS_DP_SETTINGS,
};

struct oneplus_dp_audio {
	struct snd_soc_component *codec;
	struct snd_soc_jack jack;
	struct mutex lock;
	u8 settings[ONEPLUS_DP_SETTINGS];
	int allocation;
};

int oneplus_dp_audio_init(struct snd_soc_pcm_runtime *rtd,
			    struct oneplus_dp_audio *dp);
int oneplus_dp_audio_fixup(struct oneplus_dp_audio *dp,
			     struct snd_pcm_hw_params *params);
void oneplus_dp_audio_hw_params(struct oneplus_dp_audio *dp,
				  struct snd_soc_dai *dai);

#endif
