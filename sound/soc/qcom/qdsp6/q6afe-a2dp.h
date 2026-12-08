/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __Q6AFE_A2DP_H__
#define __Q6AFE_A2DP_H__

#include <linux/types.h>

/* The SM8150 APR media IDs and mixer payloads match the firmware ABI. */
enum q6afe_a2dp_format {
	Q6AFE_A2DP_PCM = 0,
	Q6AFE_A2DP_SBC = 0x00010bf2,
	Q6AFE_A2DP_AAC = 0x00010da6,
	Q6AFE_A2DP_APTX = 0x000131ff,
	Q6AFE_A2DP_APTX_HD = 0x00013200,
	Q6AFE_A2DP_APTX_ADAPTIVE = 0x00013204,
	Q6AFE_A2DP_CELT = 0x00013221,
	Q6AFE_A2DP_LDAC = 0x00013224,
	Q6AFE_A2DP_LDAC_FEEDBACK = 0x23000000,
};

struct q6afe_a2dp_imc {
	__le32 direction;
	__le32 enable;
	__le32 purpose;
	__le32 instance;
} __packed;

struct q6afe_a2dp_abr {
	__le32 levels;
	__le32 bitrate_map[5][2];
	struct q6afe_a2dp_imc imc;
	u8 enabled;
} __packed;

struct q6afe_a2dp_custom {
	__le32 rate;
	__le16 channels;
	__le16 reserved;
	u8 channel_map[8];
	__le32 size;
};

struct q6afe_a2dp_aac_frame_control {
	__le32 type;
	__le32 value;
};

struct q6afe_a2dp_aptx_init {
	__le32 sample_frequency;
	__le32 mtu;
	__le32 channel_mode;
	__le32 min_sink_a;
	__le32 max_sink_a;
	__le32 min_sink_b;
	__le32 max_sink_b;
	__le32 min_sink_c;
	__le32 max_sink_c;
	__le32 mode;
} __packed;

union q6afe_a2dp_encoder {
	__le32 sbc[6];
	struct {
		__le32 bitrate;
		__le32 mode;
		__le16 stream_format;
		__le16 channels;
		__le32 rate;
		struct q6afe_a2dp_aac_frame_control frame;
	} aac;
	struct q6afe_a2dp_custom aptx_hd;
	struct {
		struct q6afe_a2dp_custom custom;
		__le32 sync_mode;
	} aptx;
	struct {
		struct q6afe_a2dp_custom custom;
		struct q6afe_a2dp_aptx_init init;
		struct q6afe_a2dp_abr abr;
	} __packed aptx_adaptive;
	struct {
		struct q6afe_a2dp_custom custom;
		__le32 bitrate;
		__le16 channel_mode;
		__le16 mtu;
		struct q6afe_a2dp_abr abr;
	} __packed ldac;
	struct {
		struct q6afe_a2dp_custom custom;
		__le32 bitrate;
		__le16 frame_size;
		__le16 complexity;
		__le16 prediction_mode;
		__le16 vbr;
	} celt;
};

struct q6afe_a2dp_config {
	enum q6afe_a2dp_format format;
	u8 channels;
	u8 bit_width;
	u8 channel_mode;
	bool scrambler;
	union {
		union q6afe_a2dp_encoder encoder;
		struct q6afe_a2dp_imc feedback;
	};
};

struct q6afe_port;

int q6afe_a2dp_set_tws_mode(struct q6afe_port *port, u32 mode);

#endif
