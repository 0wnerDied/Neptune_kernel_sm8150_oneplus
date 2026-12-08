/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOUND_CORE_COMPRESS_QCOM_H
#define __SOUND_CORE_COMPRESS_QCOM_H

#define SND_COMPR_QCOM_VERSION	SNDRV_PROTOCOL_VERSION(0, 1, 2)

#define SND_COMPR_QCOM_WMA_PRO	0x17
#define SND_COMPR_QCOM_ALAC	0x20
#define SND_COMPR_QCOM_APE	0x21

#define SND_COMPR_QCOM_TIMESTAMP	BIT(0)

union snd_compr_qcom_options {
	u32 reserved[37];
	struct {
		u32 super_block_align;
		u32 bits_per_sample;
		u32 channel_mask;
		u32 encode_opt;
		u32 adv_encode_opt;
		u32 adv_encode_opt2;
		u32 avg_bit_rate;
	} wma;
	struct snd_dec_flac flac;
	u32 vorbis_bit_stream_fmt;
	struct {
		u32 frame_length;
		u8 compatible_version;
		u8 bit_depth;
		u8 pb;
		u8 mb;
		u8 kb;
		u8 num_channels;
		u16 max_run;
		u32 max_frame_bytes;
		u32 avg_bit_rate;
		u32 sample_rate;
		u32 channel_layout_tag;
	} alac;
	struct {
		u16 compatible_version;
		u16 compression_level;
		u32 format_flags;
		u32 blocks_per_frame;
		u32 final_frame_blocks;
		u32 total_frames;
		u16 bits_per_sample;
		u16 num_channels;
		u32 sample_rate;
		u32 seek_table_present;
	} ape;
};

struct snd_compr_qcom_codec {
	u32 id;
	u32 ch_in;
	u32 ch_out;
	u32 sample_rate;
	u32 bit_rate;
	u32 rate_control;
	u32 profile;
	u32 level;
	u32 ch_mode;
	u32 format;
	u32 align;
	union snd_compr_qcom_options options;
	u32 passthrough;
	u32 flags;
	u32 reserved;
};

struct snd_compr_qcom_params {
	struct snd_compressed_buffer buffer;
	struct snd_compr_qcom_codec codec;
	u8 no_wake_mode;
} __packed __aligned(4);

struct snd_compr_qcom_tstamp {
	u32 byte_offset;
	u64 copied_total;
	u32 pcm_frames;
	u32 pcm_io_frames;
	u32 sampling_rate;
	u64 timestamp;
} __packed __aligned(4);

struct snd_compr_qcom_avail {
	u64 avail;
	struct snd_compr_qcom_tstamp tstamp;
} __packed __aligned(4);

#define SND_COMPR_QCOM_SET_PARAMS	_IOW('C', 0x12, struct snd_compr_qcom_params)
#define SND_COMPR_QCOM_GET_PARAMS	_IOR('C', 0x13, struct snd_compr_qcom_codec)
#define SND_COMPR_QCOM_TSTAMP		_IOR('C', 0x20, struct snd_compr_qcom_tstamp)
#define SND_COMPR_QCOM_AVAIL		_IOR('C', 0x21, struct snd_compr_qcom_avail)
#define SND_COMPR_QCOM_SET_NEXT_TRACK_PARAMS \
	_IOW('C', 0x80, union snd_compr_qcom_options)

static_assert(sizeof(struct snd_compr_qcom_codec) == 204);
static_assert(sizeof(struct snd_compr_qcom_params) == 216);
static_assert(sizeof(struct snd_compr_qcom_tstamp) == 32);
static_assert(sizeof(struct snd_compr_qcom_avail) == 40);
static_assert(sizeof(union snd_compr_qcom_options) == 148);
static_assert(sizeof(struct snd_compr_caps) == 196);
static_assert(sizeof(struct snd_codec_desc) == 348);
static_assert(offsetof(struct snd_compr_qcom_codec, options) ==
	      offsetof(struct snd_codec, options));
static_assert(offsetof(struct snd_compr_qcom_params, no_wake_mode) == 212);
static_assert(offsetof(struct snd_compr_qcom_tstamp, copied_total) == 4);
static_assert(offsetof(struct snd_compr_qcom_tstamp, pcm_io_frames) == 16);
static_assert(offsetof(struct snd_compr_qcom_tstamp, sampling_rate) == 20);

#endif
