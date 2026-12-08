/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __Q6VOICE_H__
#define __Q6VOICE_H__

#include <linux/types.h>

#define Q6VOICE_VERSION_SIZE	31
#define Q6VOICE_ALL_SESSIONS	U32_MAX
#define Q6VOICE_MAX_RAMP_MS	5000
#define Q6VOICE_MAX_CHANNELS	32

struct device;
struct snd_soc_pcm_runtime;

enum q6voice_mode {
	Q6VOICE_MMODE1,
	Q6VOICE_MMODE2,
	Q6VOICE_MODES,
};

enum q6voice_control {
	Q6VOICE_TX_MUTE,
	Q6VOICE_RX_DEVICE_MUTE,
	Q6VOICE_TX_DEVICE_MUTE,
	Q6VOICE_RX_GAIN,
	Q6VOICE_NUM_CONTROLS,
};

struct q6voice_endpoint {
	u16 port;
	u16 channels;
	u16 bits;
	u32 rate;
};

struct q6voice_route {
	struct q6voice_endpoint rx;
	struct q6voice_endpoint tx;
	bool external_ec;
};

struct q6voice_topology {
	u32 topology;
	u32 acdb_id;
	u32 channels;
	u8 map[Q6VOICE_MAX_CHANNELS];
};

int q6voice_pcm_register(struct device *dev);
int q6voice_start(enum q6voice_mode mode, const struct q6voice_route *route);
int q6voice_stop(enum q6voice_mode mode);
int q6voice_standby(enum q6voice_mode mode, bool standby);
int q6voice_get_version(char version[Q6VOICE_VERSION_SIZE]);
int q6voice_get_control(enum q6voice_control control, long value[3]);
int q6voice_set_control(enum q6voice_control control, u32 vsid, u32 value, u16 ramp);
int q6voice_set_tty(unsigned int mode);
unsigned int q6voice_get_tty(void);
void q6voice_set_topology(bool capture, const struct q6voice_topology *topology);

#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
bool q6voice_is_backend(struct snd_soc_pcm_runtime *be, int stream);
int q6voice_get_acdb_id(bool capture);
#else
static inline bool q6voice_is_backend(struct snd_soc_pcm_runtime *be, int stream)
{
	return false;
}

static inline int q6voice_get_acdb_id(bool capture)
{
	return -ENODEV;
}
#endif

#endif
