/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __Q6_ADM_V2_H__
#define __Q6_ADM_V2_H__

#define ADM_PATH_PLAYBACK	0x1
#define ADM_PATH_LIVE_REC	0x2
#define MAX_COPPS_PER_PORT	8
#define ADM_MAX_ROUTE_COPPS	5
#define NULL_COPP_TOPOLOGY	0x00010312
#define Q6ADM_CHMIXER_MAX_CHANNELS	8
#define Q6ADM_CHMIXER_WEIGHT_0_DB	0x4000

/* multiple copp per stream. */
struct route_payload {
	int num_copps;
	int session_id;
	int copp_idx[ADM_MAX_ROUTE_COPPS];
	int port_id[ADM_MAX_ROUTE_COPPS];
};

struct q6copp;
struct dma_buf;

enum q6adm_cal_path {
	Q6ADM_CAL_RX,
	Q6ADM_CAL_TX,
	Q6ADM_CAL_LSM_TX,
};

enum q6adm_cal_param_format {
	Q6ADM_CAL_PARAM_V2,
	Q6ADM_CAL_PARAM_V3,
};

enum q6adm_calibration_type {
	Q6ADM_CAL_AUDPROC,
	Q6ADM_CAL_AUDVOL,
	Q6ADM_CAL_RTAC_AUDVOL,
	Q6ADM_CAL_LSM_AUDPROC,
	Q6ADM_CAL_LSM_PERSISTENT,
};

struct q6adm_audproc_key {
	u32 acdb_id;
	enum q6adm_cal_path path;
	u32 app_type;
	u32 sample_rate;
};

struct q6copp *q6adm_open(struct device *dev, int port_id, int path, int rate,
			   int channel_mode, int topology, int perf_mode,
			   uint16_t bit_width, const u8 *device_map,
			   const struct q6adm_audproc_key *key,
			   int ec_ref_port);
int q6adm_close(struct device *dev, struct q6copp *copp);
int q6adm_get_copp_id(struct q6copp *copp);
int q6adm_matrix_map(struct device *dev, int path,
		     struct route_payload payload_map, bool listen);

struct q6adm_channel_mixer {
	bool enable;
	u32 rule;
	u16 output_channels;
	u16 input_channels[Q6ADM_CHMIXER_MAX_CHANNELS];
	u16 weights[Q6ADM_CHMIXER_MAX_CHANNELS][Q6ADM_CHMIXER_MAX_CHANNELS];
};

int q6adm_set_channel_mixer(struct device *dev, struct q6copp *copp,
			    int session_id, int path,
			    const struct q6adm_channel_mixer *mixer,
			    unsigned int input_idx);
int q6adm_map_custom_topology(struct device *dev, struct dma_buf *dmabuf);
int q6adm_set_custom_topology(struct device *dev, u32 size);
int q6adm_unmap_custom_topology(struct device *dev);
int q6adm_map_cal_slot(struct device *dev, enum q6adm_calibration_type type, u32 slot,
		     struct dma_buf *dmabuf);
int q6adm_unmap_cal_slot(struct device *dev, enum q6adm_calibration_type type, u32 slot);
int q6adm_set_audproc(struct device *dev, enum q6adm_calibration_type type, u32 slot,
		    const struct q6adm_audproc_key *key,
		    enum q6adm_cal_param_format format, u32 size);
int q6adm_set_legacy_topology(struct device *dev, const void *record, size_t size);
int q6adm_get_instance_id_support(struct device *dev);
int q6adm_set_instance_id_support(struct device *dev, bool supported);

#endif /* __Q6_ADM_V2_H__ */
