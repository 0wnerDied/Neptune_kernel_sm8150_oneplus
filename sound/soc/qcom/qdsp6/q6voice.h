/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __Q6VOICE_H__
#define __Q6VOICE_H__

#include <linux/bits.h>
#include <linux/types.h>

#define Q6VOICE_VERSION_SIZE	31
#define Q6VOICE_ALL_SESSIONS	U32_MAX
#define Q6VOICE_MAX_RAMP_MS	5000
#define Q6VOICE_MAX_CHANNELS	32
#define Q6VOICE_CAL_COLUMNS_MAX	324
#define Q6VOICE_MAX_PAYLOAD	(16 + Q6VOICE_CAL_COLUMNS_MAX)

struct device;
struct dma_buf;
struct q6dsp_dma_lease;
struct snd_soc_pcm_runtime;
struct q6voice_calibration;

enum q6voice_mode {
	Q6VOICE_MMODE1,
	Q6VOICE_MMODE2,
	Q6VOICE_MODES,
};

enum q6voice_service_id {
	Q6VOICE_MVM,
	Q6VOICE_CVS,
	Q6VOICE_CVP,
	Q6VOICE_SERVICES,
};

enum q6voice_cal_type {
	Q6VOICE_CAL_STREAM,
	Q6VOICE_CAL_DEVICE,
	Q6VOICE_CAL_STATIC,
	Q6VOICE_CAL_DYNAMIC,
	Q6VOICE_CAL_TYPES,
};

struct q6voice_cal_key {
	u32 rx_acdb;
	u32 tx_acdb;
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
int q6voice_command(enum q6voice_mode mode, enum q6voice_service_id id,
		    u32 opcode, const void *payload, size_t size);
int q6voice_shared_command(enum q6voice_mode mode, enum q6voice_service_id id,
			   u32 opcode, const void *payload, size_t size, u32 response,
			   u32 *value, struct q6dsp_dma_lease *lease);
struct q6voice_calibration *q6voice_cal_map(enum q6voice_mode mode, struct device *dev,
					   const struct q6voice_cal_key *key);
int q6voice_cal_register(enum q6voice_mode mode, struct q6voice_calibration *cal);
int q6voice_cal_deregister(enum q6voice_mode mode, struct q6voice_calibration *cal);
int q6voice_cal_release(enum q6voice_mode mode, struct q6voice_calibration *cal,
		       bool disconnected);
int q6voice_start(enum q6voice_mode mode, const struct q6voice_route *route);
int q6voice_stop(enum q6voice_mode mode);
int q6voice_standby(enum q6voice_mode mode, bool standby);
int q6voice_route_pause(enum q6voice_mode mode);
int q6voice_route_resume(enum q6voice_mode mode, const struct q6voice_route *route,
			bool standby);
int q6voice_get_version(char version[Q6VOICE_VERSION_SIZE]);
int q6voice_get_control(enum q6voice_control control, long value[3]);
int q6voice_set_control(enum q6voice_control control, u32 vsid, u32 value, u16 ramp);
enum q6voice_record_tap {
	Q6VOICE_RECORD_UPLINK = BIT(0),
	Q6VOICE_RECORD_DOWNLINK = BIT(1),
};

enum q6voice_record_control {
	Q6VOICE_RECORD_VSID,
	Q6VOICE_RECORD_CHANNELS,
};

long q6voice_record_get_control(enum q6voice_record_control control);
int q6voice_record_set_control(enum q6voice_record_control control, long value);
int q6voice_record_route(u8 taps);
void q6voice_record_close(void);

int q6voice_set_tty(unsigned int mode);
unsigned int q6voice_get_tty(void);

#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_VOICE)
int q6voice_cal_set_table(enum q6voice_cal_type type, const struct q6voice_cal_key *key,
			 struct dma_buf *buffer, u32 size, bool per_vocoder);
int q6voice_cal_set_columns(enum q6voice_cal_type type, const struct q6voice_cal_key *key,
			    const void *columns, size_t size);
void q6voice_set_topology(bool capture, const struct q6voice_topology *topology);
bool q6voice_is_backend(struct snd_soc_pcm_runtime *be, int stream);
int q6voice_get_acdb_id(bool capture);
int q6voice_playback_route(enum q6voice_mode mode, bool enable);
#else
static inline int q6voice_cal_set_table(enum q6voice_cal_type type,
				       const struct q6voice_cal_key *key,
				       struct dma_buf *buffer, u32 size, bool per_vocoder)
{
	return -EOPNOTSUPP;
}

static inline int q6voice_cal_set_columns(enum q6voice_cal_type type,
					 const struct q6voice_cal_key *key,
					 const void *columns, size_t size)
{
	return -EOPNOTSUPP;
}

static inline void q6voice_set_topology(bool capture, const struct q6voice_topology *topology)
{
}

static inline bool q6voice_is_backend(struct snd_soc_pcm_runtime *be, int stream)
{
	return false;
}

static inline int q6voice_get_acdb_id(bool capture)
{
	return -ENODEV;
}

static inline int q6voice_playback_route(enum q6voice_mode mode, bool enable)
{
	return -EOPNOTSUPP;
}
#endif

#endif
