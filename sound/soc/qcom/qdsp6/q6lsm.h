/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __Q6LSM_H
#define __Q6LSM_H

#include <dt-bindings/sound/qcom,q6lsm.h>
#include <linux/types.h>
#include <sound/memalloc.h>

struct apr_resp_pkt;
struct device;
struct dma_buf;
struct q6lsm_session;
struct q6lsm_pcm_data;
struct q6dsp_dma_lease;
struct q6afe_port;
struct snd_lsm_session_data_v2;
struct snd_pcm_hw_params;
struct snd_soc_pcm_runtime;

#define Q6LSM_MAX_SESSIONS	(Q6LSM_PCM_LAST - Q6LSM_PCM_FIRST + 1)
#define Q6LSM_ADM_PORT		0xadcb

#define Q6LSM_START		0x00012a86
#define Q6LSM_STOP		0x00012a87
#define Q6LSM_CLOSE_TX		0x00012a88
#define Q6LSM_END_BUFFER		0x00012a89

#define Q6LSM_EVENT_STATUS	0x00012b00
#define Q6LSM_EVENT_STATUS_V2	0x00012b01
#define Q6LSM_EVENT_READ_DONE	0x00012b02
#define Q6LSM_EVENT_STATUS_V3	0x00012b04
#define Q6LSM_EVENT_GENERIC	0x00012b06

#define Q6LSM_MOD_VOICE		0x00012c00
#define Q6LSM_PARAM_DETECTION	0x00012c02
#define Q6LSM_PARAM_PORT	0x00012c04
#define Q6LSM_PARAM_CONFIDENCE	0x00012c07
#define Q6LSM_MOD_LAB		0x00012c08
#define Q6LSM_PARAM_LAB_ENABLE	0x00012c09
#define Q6LSM_PARAM_LAB_CONFIG	0x00012c0a
#define Q6LSM_MOD_FRAMEWORK	0x00012c0e
#define Q6LSM_PARAM_EVENT_MODE	0x00012c27
#define Q6LSM_PARAM_MEDIA_FMT	0x00012c32

struct q6lsm_buffer {
	struct snd_dma_buffer dma;
	struct q6dsp_dma_lease *lease;
	phys_addr_t addr;
	u32 handle;
};

struct q6lsm_param {
	u32 module;
	u32 param;
	u16 instance;
};

struct q6lsm_session *q6lsm_alloc_session(struct device *dev, unsigned int id,
					void (*event)(void *priv, const struct apr_resp_pkt *pkt),
					void *priv);
void q6lsm_free_session(struct q6lsm_session *session);
void q6lsm_retire_session(struct q6lsm_session *session);
bool q6lsm_session_dead(const struct q6lsm_session *session);
bool q6lsm_uses_topology(const struct q6lsm_session *session);
u32 q6lsm_acdb_id(const struct q6lsm_session *session);
int q6lsm_open_session(struct q6lsm_session *session, const struct snd_lsm_session_data_v2 *config,
		      bool instance_id);
int q6lsm_command(struct q6lsm_session *session, u32 opcode);
int q6lsm_alloc_buffer(struct q6lsm_session *session, struct q6lsm_buffer *buffer, size_t size);
int q6lsm_map_buffer(struct q6lsm_session *session, struct q6lsm_buffer *buffer);
void q6lsm_release_buffer(struct q6lsm_session *session, struct q6lsm_buffer *buffer);
int q6lsm_set_param(struct q6lsm_session *session, const struct q6lsm_param *param,
		    const void *data, u32 size, bool legacy);
int q6lsm_set_custom_params(struct q6lsm_session *session, const void *data, u32 size);
int q6lsm_set_model(struct q6lsm_session *session, struct q6lsm_buffer *buffer,
		    const struct q6lsm_param *param, const void *data, u32 size, u32 app_type);
int q6lsm_read_buffer(struct q6lsm_session *session, struct q6lsm_buffer *buffer,
		      u32 offset, u32 size, u32 token);
int q6lsm_register_pcm(struct device *dev);
void q6lsm_set_pcm_data(struct device *dev, struct q6lsm_pcm_data *data);
struct q6lsm_pcm_data *q6lsm_pcm_data(struct device *dev);

#if IS_ENABLED(CONFIG_SND_SOC_QDSP6_LSM)
int q6lsm_set_calibration(int type, u32 slot, u32 app_type, u32 acdb_id, u32 topology,
			  struct dma_buf *buffer, u32 size);
void q6lsm_clear_calibration(void);
int q6lsm_be_params(struct snd_soc_pcm_runtime *be, struct snd_pcm_hw_params *params);
int q6lsm_prepare_afe(struct snd_soc_pcm_runtime *be, struct q6afe_port *port, unsigned int id,
		      unsigned int rate);
#else
static inline int q6lsm_set_calibration(int type, u32 slot, u32 app_type, u32 acdb_id, u32 topology,
					struct dma_buf *buffer, u32 size)
{
	return -EOPNOTSUPP;
}

static inline void q6lsm_clear_calibration(void) {}

static inline int q6lsm_be_params(struct snd_soc_pcm_runtime *be, struct snd_pcm_hw_params *params)
{
	return 0;
}

static inline int q6lsm_prepare_afe(struct snd_soc_pcm_runtime *be, struct q6afe_port *port,
				     unsigned int id, unsigned int rate)
{
	return 0;
}
#endif

#endif
